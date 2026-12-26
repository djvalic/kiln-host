//! klipper/extras/ifs.py (Kiln v1.0.1-next c783e3df; v1.1.0's 9a478f67
//! and 16775571 since stage 8 S0), stage 7 package I3a: the pre-feed of new spools (from the status poll and at startup:
//! `_prefeed_inserted`, `_prefeed_channels`, `_prefeed_channel` and its MCU
//! branch, IFS_PREFEED's function), the toolhead runout switched off
//! around MCU mode's feeds (`_runout_off`) and the auto-refill
//! (`_check_refill`, armed at the IFS; `cmd_IFS_RUNOUT` and `_refill_swap`
//! at the toolhead runout, Kiln c1329db0). Kiln's bugs kept (D7).

use kiln_serial::log;

use super::mcu::{self, Stop};
use super::model::{LOADED_GONE_TIME, RUNOUT_SETTLE_TIME, STATE_FAULT, STATE_READY};
use super::prim::{self, OpError};
use super::run;
use super::serial::{self, fcode};
use super::state::ifs;
use super::{backend, exit_in_callback, skip_not_ported, stock};
use crate::gcode::{cerr, CResult};
use crate::printer::Host;
use kiln_motion::gcode::GCodeCommand;
use crate::pyval::PyVal;

// IFS._printing: idle_timeout says "Printing"
#[optimize(size)]
fn printing(h: &mut Host, eventtime: f64) -> bool {
    match h.get_status("idle_timeout", eventtime) {
        Some(Ok(st)) => matches!(super::state::status_get(&st, "state"), Some(PyVal::Str(s)) if s == "Printing"),
        _ => false,
    }
}

// IFS._loaded_gone: the toolhead is empty for certain although a slot is
// recorded as loaded, and nothing needs that record
#[optimize(size)]
fn loaded_gone(h: &mut Host, eventtime: f64) -> bool {
    let s = ifs(h);
    if !s.is_ready
        || !s.channels().contains(&s.channel)
        || s.busy
        || s.tube_blocked
        || s.find_open
        || s.resume_needs != 0
        || s.refill_pending.is_some()
        || h.printer.in_shutdown_state
        || printing(h, eventtime)
        || h.ifs_print_holds_printer()
    {
        return false;
    }
    match prim::head_state(h) {
        Ok(Some(false)) => {}
        Err(e) if e.not_ported => {
            skip_not_ported(h, &e.msg);
            return false;
        }
        _ => return false,
    }
    !h.pause.as_ref().is_some_and(|p| p.is_paused) && !h.pkg_r.resume.as_ref().is_some_and(|r| r.available())
}

// IFS._check_loaded_gone: from the status poll, the loaded slot's filament
// was pulled out by hand, of the toolhead and of the IFS
#[optimize(size)]
pub fn check_loaded_gone(h: &mut Host, eventtime: f64) {
    let chan = ifs(h).channel;
    let gone = loaded_gone(h, eventtime) && {
        // MCU mode: a slot without its sensor reads empty too
        let sensor = !ifs(h).is_mcu_mode || h.printer.has_object(&format!("temperature_sensor ifs_spool{chan}_inlet"));
        let s = ifs(h);
        sensor && s.st("FFS_state") == Some(STATE_READY as i128) && s.st("silk_state").is_some() && !s.present().contains(&chan)
    };
    let s = ifs(h);
    let (since, over) = gone_count(s.gone_since, chan, gone, eventtime);
    s.gone_since = since;
    if over && !h.gcode_mutex.test() {
        h.gcode_mutex_lock();
        clear_loaded(h, chan, &format!("slot {chan}'s filament is out of the toolhead and the IFS"));
        h.gcode_mutex_unlock();
    }
}

// _check_loaded_gone's count: gone_since after this poll, and if the hold
// time is over
#[optimize(size)]
fn gone_count(since: Option<(i64, f64)>, chan: i64, gone: bool, eventtime: f64) -> (Option<(i64, f64)>, bool) {
    match since {
        _ if !gone => (None, false),
        Some((c, t)) if c == chan => (since, eventtime - t >= LOADED_GONE_TIME),
        _ => (Some((chan, eventtime)), false),
    }
}

// IFS._clear_loaded: nothing loaded, as IFS_SET_CHANNEL CHANNEL=0 records
// it (the caller holds the G-code mutex)
#[optimize(size)]
fn clear_loaded(h: &mut Host, chan: i64, why: &str) {
    let msg = format!("{why}: slot {chan} is no longer marked as loaded");
    let cleared = super::with_mutex(h, |h| {
        let s = ifs(h);
        if s.busy || s.channel != chan {
            return false;
        }
        s.gone_since = None;
        s.adopt_pending = false; // the toolhead is empty
        log::info(&format!("ifs: {msg}"));
        match h.ifs_set_channel(0, "kiln") {
            Err(e) if crate::gcode::is_internal(&e) => exit_in_callback("_clear_loaded", &e.0),
            // A failed save, from a timer: it must not stop Klipper
            Err(e) => log::warning(&format!("ifs: nothing loaded, not saved: {}", e.0)),
            Ok(()) => {}
        }
        true
    });
    if cleared {
        h.respond_info(&format!("IFS: {msg}"), true);
    }
}

// IFS._prefeed_inserted: pre-feed every channel flagged as newly
// inserted; MCU mode only after klippy:ready, no print running or
// paused, and only while no G-code command runs (under its mutex)
#[optimize(size)]
pub fn prefeed_inserted(h: &mut Host, eventtime: f64) {
    let s = ifs(h);
    if !s.cfg.prefeed || s.busy || h.printer.in_shutdown_state || printing(h, eventtime) || ifs(h).tube_blocked {
        return;
    }
    let s = ifs(h);
    if !s.is_mcu_mode && !s.connected {
        return;
    }
    let inserted = s.st("ffs_channels_insert").unwrap_or(0);
    let chans: Vec<i64> = s.mask(Some(inserted as i64));
    if chans.is_empty() {
        return;
    }
    // New filament in the loaded slot with the toolhead empty: the old was
    // pulled out by hand, so this one is fed like any other
    let loaded = s.channel;
    let gone = chans.contains(&loaded) && loaded_gone(h, eventtime);
    let why = format!("new filament in slot {loaded}, the toolhead is empty");
    if !ifs(h).is_mcu_mode {
        if gone {
            if h.gcode_mutex.test() {
                // a command runs: the next poll tries
                return;
            }
            h.gcode_mutex_lock();
            clear_loaded(h, loaded, &why);
            h.gcode_mutex_unlock();
        }
        prefeed_channels(h, &chans);
        return;
    }
    let state = h.ifs_print_state(eventtime);
    if !ifs(h).is_ready || matches!(state.as_deref(), Some("printing" | "paused")) {
        return;
    }
    if h.gcode_mutex.test() {
        // a command runs: the flags stay, the next poll tries
        return;
    }
    h.gcode_mutex_lock();
    if gone {
        clear_loaded(h, loaded, &why);
    }
    prefeed_channels(h, &chans);
    h.gcode_mutex_unlock();
}

/// The toolhead runout helper's index (filament_switch_sensor toolhead)
#[optimize(size)]
fn toolhead_runout(h: &Host) -> Option<usize> {
    h.pkg_e.filament_sensors.iter().position(|s| s.alias == "filament_switch_sensor toolhead")
}

// IFS._runout_off: MCU mode (always: both modes) switches the toolhead
// runout off; Some(index) when it did (restore() puts it back). One that
// starts while an earlier one's switch-on still waits takes it over (Kiln
// 16775571: back-to-back tuning or find had the runout on in the middle
// of the second)
#[optimize(size)]
pub fn runout_off(h: &mut Host, always: bool) -> Option<usize> {
    if !ifs(h).is_mcu_mode && !always {
        return None;
    }
    let i = toolhead_runout(h)?;
    if let Some(t) = ifs(h).runout_timer.take() {
        // off since an earlier one: its switch-on is this one's now
        h.reactor.unregister_timer(&t);
    } else if ifs(h).runout_holds == 0 && h.pkg_e.filament_sensors[i].runout_helper.sensor_enabled == 0 {
        return None;
    }
    ifs(h).runout_holds += 1;
    h.pkg_e.filament_sensors[i].runout_helper.sensor_enabled = 0;
    Some(i)
}

// _runout_off's restore(): after the last hold, back on
// RUNOUT_SETTLE_TIME later, once the sensor has polled the empty toolhead
// and idle_timeout has seen the moves end
#[optimize(size)]
pub fn runout_restore(h: &mut Host, i: usize) {
    let s = ifs(h);
    s.runout_holds -= 1;
    if s.runout_holds != 0 {
        return;
    }
    let w = h.monotonic() + RUNOUT_SETTLE_TIME;
    let t = h.reactor.register_timer(
        "runout_on",
        std::rc::Rc::new(move |h: &mut Host, _e| {
            if let Some(t) = ifs(h).runout_timer.take() {
                h.reactor.unregister_timer(&t);
            }
            h.pkg_e.filament_sensors[i].runout_helper.sensor_enabled = 1;
            kiln_reactor::NEVER
        }),
        w,
    );
    ifs(h).runout_timer = Some(t);
}

/// A step's error as the pre-feed loop sees it: Some(text) for
/// `except (IfsError, self.gcode.error)`, None for anything else
#[optimize(size)]
fn caught(e: &OpError) -> Option<String> {
    match e {
        OpError::Gcode(g) if crate::gcode::is_internal(g) => None,
        _ if e.not_ported() => None,
        OpError::Ifs(x) if x.msg.starts_with(crate::gcode::INTERNAL) => None,
        _ => Some(super::ops::op_text(e)),
    }
}

/// An error escaping the pre-feed (out of the timer or callback)
#[optimize(size)]
fn escaped(h: &mut Host, e: &OpError) {
    if e.not_ported() {
        skip_not_ported(h, &super::ops::op_text(e));
        return;
    }
    exit_in_callback("_prefeed_channels", &super::ops::op_text(e));
}

// IFS._prefeed_channels
#[optimize(size)]
fn prefeed_channels(h: &mut Host, chans: &[i64]) {
    let s = ifs(h);
    s.busy = true;
    s.stop_requested = false;
    s.operation = "prefeed".into();
    let restore = runout_off(h, false);
    let r = super::with_mutex(h, |h| -> Result<(), OpError> {
        for &chan in chans {
            ifs(h).target_channel = chan;
            let r = (|| -> Result<(), OpError> {
                if chan == ifs(h).channel {
                    // Loaded in the toolhead: acknowledge only
                    prim::clear_inserted(h, chan)
                } else {
                    prefeed_channel(h, chan)?;
                    let s = ifs(h);
                    if let Some(err) = s.error.clone().filter(|e| !e.is_empty())
                        && (s.error_channel == 0 || s.error_channel == chan)
                    {
                        // The slot an operation failed on feeds again
                        log::info(&format!("ifs: pre-feed channel {chan} worked: error cleared ({err})"));
                        run::clear_error(h);
                    }
                    Ok(())
                }
            })();
            if let Err(e) = r {
                let Some(text) = caught(&e) else { return Err(e) };
                log::info(&format!("ifs: pre-feed channel {chan} failed: {text}"));
                h.respond_info(&format!("IFS: pre-feed channel {chan} failed: {text}"), true);
                if ifs(h).is_mcu_mode {
                    // Motors off; the flag cleared, so the next poll
                    // doesn't try again
                    prim::clear_inserted(h, chan)?;
                    run::reset_after_error(h)?;
                } else {
                    match serial::request(h, fcode::RESET) {
                        Err(x) if x.msg.starts_with(crate::gcode::INTERNAL) => return Err(x.into()),
                        _ => {}
                    }
                    // As in MCU mode: the inserted flag cleared (F15 leaves
                    // it), so the next poll doesn't pre-feed it again (Kiln
                    // 9a478f67)
                    match prim::clear_inserted(h, chan) {
                        Err(e2) if e2.ifs().is_some() && !e2.not_ported() => {
                            log::info(&format!("ifs: pre-feed channel {chan}: flag not cleared: {}", super::ops::op_text(&e2)));
                        }
                        r => r?,
                    }
                }
                break;
            }
        }
        if let Err(e) = backend(h).query_status(h) {
            if e.not_ported || e.msg.starts_with(crate::gcode::INTERNAL) {
                return Err(e.into());
            }
            // The link gone (a hang-up during the feed): from the status
            // timer this must not stop Klipper (Kiln 9a478f67)
            log::info(&format!("ifs: status after the pre-feed failed: {}", e.msg));
        }
        Ok(())
    });
    // finally
    if let Some(i) = restore {
        runout_restore(h, i);
    }
    run::end_operation(h);
    ifs(h).busy = false;
    if let Err(e) = r {
        escaped(h, &e);
    }
}

// IFS._prefeed_channel: F24, F10 prefeed_length, F112 when the IFS is
// done or the toolhead sensor sees filament (then F11 back off), F23, F39
#[optimize(size)]
pub fn prefeed_channel(h: &mut Host, chan: i64) -> Result<(), OpError> {
    let what = format!("pre-feed channel {chan}");
    log::info(&format!("ifs: {what}"));
    // With another strand in the toolhead the sensor can't tell
    let use_head = prim::head_has_filament(h)? == Some(false);
    if ifs(h).is_mcu_mode {
        return prefeed_channel_mcu(h, chan, use_head, &what);
    }
    prim::select(h, chan)?;
    prim::track(h, Some("feeding"), Some("loading"), Some(chan));
    let (pl, ps, lt, pi, st, pb, ut) = {
        let c = &ifs(h).cfg;
        (c.prefeed_length, c.prefeed_speed, c.load_timeout, c.poll_interval, c.select_timeout, c.prefeed_backoff, c.unload_timeout)
    };
    let cmd = ifs(h).feed_cmd(chan, pl, ps);
    serial::command(h, &cmd)?;
    let mut reached = false;
    let end = h.monotonic() + lt;
    loop {
        prim::check_stop(h, &what)?;
        backend(h).query_status(h)?;
        let (state, stall) = {
            let s = ifs(h);
            (s.st("FFS_state").unwrap_or(0), s.st("stall_state").unwrap_or(0))
        };
        if use_head && prim::head_has_filament(h)? == Some(true) {
            reached = true;
            break;
        }
        if state == STATE_FAULT as i128 {
            return Err(super::model::IfsError::new(format!("{what} faulted (stall {stall})"), true).into());
        }
        if state == STATE_READY as i128 {
            break;
        }
        let now = h.monotonic();
        if now >= end {
            return Err(stock::timeout_error(h, &what).into());
        }
        h.pause(now + pi);
    }
    serial::request(h, fcode::STOP)?;
    prim::wait_ready(h, st, &what)?;
    if reached && pb != 0. {
        prim::track(h, Some("unloading"), Some("unloading"), Some(chan));
        let cmd = ifs(h).retract_cmd(chan, pb, ps);
        serial::command(h, &cmd)?;
        prim::wait_ready(h, ut, &what)?;
    }
    prim::clear_inserted(h, chan)?;
    prim::release(h, chan)
}

// IFS._prefeed_channel_mcu: up to prefeed_length in short moves until the
// toolhead sensor sees it, back off, release
#[optimize(size)]
fn prefeed_channel_mcu(h: &mut Host, chan: i64, use_head: bool, what: &str) -> Result<(), OpError> {
    if !use_head {
        // On Klipper firmware only the toolhead sensor can end this feed
        prim::clear_inserted(h, chan)?;
        h.respond_info(&format!("IFS: channel {chan} not pre-fed: the toolhead sensor can't see it (filament in the toolhead, or no head_sensor)"), true);
        return Ok(());
    }
    prim::select(h, chan)?;
    prim::track(h, Some("feeding"), Some("loading"), Some(chan));
    let (pl, ps, lt, pb) = {
        let c = &ifs(h).cfg;
        (c.prefeed_length, c.prefeed_speed, c.load_timeout, c.prefeed_backoff)
    };
    let (fed, reached) = mcu::mcu_feed(h, pl, ps, Stop::HeadPresent, what, lt, false)?;
    log::info(&format!(
        "ifs: {what}: fed {} mm, {}",
        kiln_py::fmt_f(fed, 0),
        if reached { "at the toolhead sensor" } else { "the toolhead sensor didn't see it" }
    ));
    if reached && pb != 0. {
        prim::unload_start(h, chan, pb, ps, None, false)?;
    }
    prim::clear_inserted(h, chan)?;
    prim::release(h, chan)
}

// IFS._check_refill: from the status poll, the loaded slot ran empty at
// the IFS in a print. Only arms the refill (refill_arm): the strand still
// in the tube is printed, and IFS_RUNOUT swaps once its end has passed
// the toolhead sensor
#[optimize(size)]
pub fn check_refill(h: &mut Host, eventtime: f64) {
    let s = ifs(h);
    let chan = s.channel;
    if !s.auto_refill || chan == 0 || s.refill_busy || s.busy || s.changing || s.st("silk_state").is_none() {
        return;
    }
    let present = s.present();
    if present.contains(&chan) {
        s.refill_warned = 0;
        // A spool put back into the slot: it feeds on, nothing to do
        refill_disarm(h, &format!("slot {chan} has filament again"));
        return;
    }
    if s.refill_pending.is_some() {
        return;
    }
    if h.pstats.is_none() || h.ifs_print_state(eventtime).as_deref() != Some("printing") {
        return;
    }
    let s = ifs(h);
    let Some(new) = s.refill_candidates(chan, &present).first().copied() else {
        if s.refill_warned != chan {
            s.refill_warned = chan;
            s.refill_note = format!("slot {chan} ran out, no other slot has the same filament");
            h.respond_info(
                &format!("IFS: slot {chan} ran out and no other slot has the same material and colour: the print pauses when the filament end reaches the toolhead"),
                true,
            );
        }
        return;
    };
    refill_arm(h, chan, new);
}

// IFS._refill_arm: slot old ran out at the IFS, new takes over at the
// toolhead runout (printer.ifs.refill_pending); the print goes on
#[optimize(size)]
fn refill_arm(h: &mut Host, old: i64, new: i64) {
    ifs(h).refill_pending = Some((old, new));
    log::info(&format!("ifs: auto-refill armed: slot {old} ran out, slot {new} takes over at the toolhead runout"));
    h.respond_info(&format!("IFS: slot {old} ran out: slot {new} takes over when the filament end reaches the toolhead"), true);
}

// IFS._refill_disarm
#[optimize(size)]
pub fn refill_disarm(h: &mut Host, why: &str) {
    let Some((old, new)) = ifs(h).refill_pending.take() else { return };
    log::info(&format!("ifs: auto-refill {old} -> {new} no longer armed: {why}"));
}

// IFS._refill_map_tools: the tools on slot old (the print's tool map) to
// slot new
#[optimize(size)]
pub fn refill_map_tools(h: &mut Host, old: i64, new: i64) -> Vec<usize> {
    let s = ifs(h);
    let moved: Vec<usize> = s.tools().filter(|&t| s.tool_map[t] == old).collect();
    for &t in &moved {
        s.tool_map[t] = new;
    }
    moved
}

// IFS._refill_swap: swap old -> new in a paused print, point the tools at
// new and resume. The toolhead is empty: the swap only loads new. A
// failure leaves the print paused with the reason in printer.ifs.refill
#[optimize(size)]
fn refill_swap(h: &mut Host, old: i64, new: i64) {
    ifs(h).refill_busy = true;
    let note = format!("slot {old} ran out: refilling from slot {new}");
    ifs(h).refill_note = note.clone();
    h.respond_info(&format!("IFS: {note}"), true);
    let mut script = Vec::new();
    // A spool put in during the print wasn't pre-fed: now, paused
    if ifs(h).st("ffs_channels_insert").unwrap_or(0) >> (new - 1) & 1 != 0 {
        script.push(format!("IFS_PREFEED CHANNEL={new}"));
    }
    script.push(format!("IFS_SWAP CHANNEL={new}"));
    for t in ifs(h).tools() {
        if ifs(h).tool_map[t] == old {
            script.push(format!("IFS_MAP_TOOL TOOL={t} SLOT={new}"));
        }
    }
    script.push("RESUME".into());
    match h.run_script_from_command(&script.join("\n")) {
        Ok(()) => ifs(h).refill_note = format!("slot {old} ran out: continued with slot {new}"),
        Err(e) => {
            let msg = e.0.strip_prefix(crate::gcode::INTERNAL).unwrap_or(&e.0).to_string();
            crate::extras::pkg_j::log_exception(&format!("ifs: auto-refill {old} -> {new}"), &msg);
            let note = format!("slot {old} ran out: refill from slot {new} failed: {msg}");
            ifs(h).refill_note = note.clone();
            h.respond_info(&format!("IFS: {note} (print paused)"), true);
        }
    }
    // finally
    ifs(h).refill_busy = false;
}

// IFS.cmd_IFS_RUNOUT: the toolhead sensor's runout (its runout_gcode,
// after the pause): an armed auto-refill swaps to its backup and resumes;
// else the print stays paused
#[optimize(size)]
pub fn cmd_runout(h: &mut Host, _gcmd: &mut GCodeCommand) -> CResult {
    let Some((old, mut new)) = ifs(h).refill_pending.take() else { return Ok(()) };
    let s = ifs(h);
    let present = s.present();
    let mut why: Option<String> = if !s.auto_refill {
        Some("auto-refill is off".into())
    } else if s.channel != old {
        Some(format!("slot {old} is no longer loaded"))
    } else if present.contains(&old) {
        Some(format!("slot {old} has filament again"))
    } else if s.busy || s.refill_busy {
        Some("the IFS is busy".into())
    } else {
        None
    };
    if why.is_none() {
        // The backup chosen at the IFS runout, or the nearest one now if
        // it was taken out or changed since
        let found = s.refill_candidates(old, &present);
        if !found.contains(&new) {
            match found.first() {
                Some(&f) => new = f,
                None => why = Some("no other slot has the same filament now".into()),
            }
        }
    }
    // _head_has_filament: an IfsError out of a command is klippy's
    // internal error
    if why.is_none()
        && prim::head_has_filament(h).map_err(|e| if e.not_ported { cerr(e.msg) } else { crate::gcode::internal(format!("IfsError: {}", e.msg)) })?
            == Some(true)
    {
        // The runout came from this sensor; filament there again is not
        // what it ran out on: no swap that would have to cut
        why = Some("the toolhead sensor sees filament".into());
    }
    if let Some(why) = why {
        let note = format!("slot {old} ran out: no refill ({why})");
        ifs(h).refill_note = note.clone();
        h.respond_info(&format!("IFS: {note}, the print stays paused"), true);
        return Ok(());
    }
    if h.pause.as_ref().is_some_and(|p| !p.is_paused) {
        // Typed by hand while printing: pause the file first
        h.send_pause_command();
        h.run_script_from_command("PAUSE")?;
    }
    refill_swap(h, old, new);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    // test_ifs.py loaded_gone: cleared after the hold time, not before;
    // any other reading and another slot count from the start
    #[test]
    #[optimize(size)]
    fn gone_count_as_python() {
        assert_eq!(gone_count(None, 1, false, 100.), (None, false));
        let first = gone_count(None, 1, true, 100.);
        assert_eq!(first, (Some((1, 100.)), false));
        assert_eq!(gone_count(first.0, 1, true, 105.), first);
        assert_eq!(gone_count(first.0, 1, true, 111.9), first);
        assert_eq!(gone_count(first.0, 1, true, 112.), (first.0, true));
        // a running G-code command only delays it: still over
        assert_eq!(gone_count(first.0, 1, true, 115.), (first.0, true));
        assert_eq!(gone_count(first.0, 1, false, 115.), (None, false));
        assert_eq!(gone_count(first.0, 2, true, 115.), (Some((2, 115.)), false));
    }
}
