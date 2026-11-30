//! klipper/extras/ifs.py (Kiln v1.0.1-next c783e3df), stage 7 package
//! I3b: IFS_FIND_HEAD_SLOT, the slot of a strand in the toolhead that
//! Kiln doesn't know (`_find_candidates`, `_lane_move`,
//! `_extruder_clears`, `_find_head_slot`, `_strand_left_in_tube`,
//! `_tube_unload`). printer.ifs find_result is one of FIND_RESULTS
//! (found, pick, tube, none, error) or "". Kiln's bugs kept (D7).

use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::CommandError;
use kiln_serial::log;

use super::model::{IfsError, CHANNELS, FIND_STEP, STATE_FAULT, STATE_READY};
use super::ops::{self, T_AFTER, T_BEFORE, T_CUT};
use super::prim::{self, fmt, OpError};
use super::run::{self, Fail, Opts};
use super::serial::fcode;
use super::state::ifs;
use super::{mcu, stock};
use crate::gcode::{cerr, is_internal, CResult};
use crate::printer::Host;
use crate::pyval::PyVal;

/// The commands package I3b ports here
pub const PORTED: [&str; 1] = ["IFS_FIND_HEAD_SLOT"];

#[optimize(size)]
fn int_check(min: i128, max: i128) -> Check {
    Check { minval: Some(Num::I(min)), maxval: Some(Num::I(max)), ..Check::NONE }
}

/// An IfsError raised from a command itself (not through _run): klippy's
/// internal error; a path kiln-host doesn't run stops the command
#[optimize(size)]
pub(super) fn raised(e: IfsError) -> CommandError {
    if e.not_ported {
        return cerr(e.msg);
    }
    crate::gcode::internal(format!("IfsError: {}", e.msg))
}

// IFS._find_candidates: the slots with filament at the IFS (a fresh
// status), the one the IFS has selected first
#[optimize(size)]
pub(super) fn find_candidates(h: &mut Host) -> Result<Vec<i64>, CommandError> {
    run::run(h, Opts { wait: false, ..Opts::default() }, |h| super::backend(h).query_status(h).map_err(Fail::Ifs))?;
    let s = ifs(h);
    let present = s.present();
    let first = s.st("chan").unwrap_or(0) as i64;
    if present.contains(&first) {
        let mut v = vec![first];
        v.extend(present.iter().copied().filter(|c| *c != first));
        return Ok(v);
    }
    Ok(present)
}

// IFS._lane_move: the selected lane LENGTH mm (negative: back), lane
// only, no sensor stop; done when it returns. Serial: a stall raises
#[optimize(size)]
pub(super) fn lane_move(h: &mut Host, chan: i64, length: f64, speed: f64, what: &str) -> Result<(), OpError> {
    if ifs(h).is_mcu_mode {
        let lt = ifs(h).cfg.load_timeout;
        mcu::mcu_move(h, length, speed, what, lt, false)?;
        let feeder = ifs(h).cfg.feeder_name.clone();
        return prim::run(h, &format!("MANUAL_STEPPER STEPPER={feeder} ENABLE=0"));
    }
    let cmd = if length > 0. { fcode::feed(chan, length.abs(), speed) } else { fcode::retract(chan, length.abs(), speed) };
    stock::command(h, &cmd)?;
    let (lt, pi) = {
        let c = &ifs(h).cfg;
        (c.load_timeout, c.poll_interval)
    };
    let end = h.monotonic() + lt;
    loop {
        prim::check_stop(h, what)?;
        let state = stock::query(h)?;
        if state == STATE_FAULT as i128 {
            let stall = stock::state_stall(h).1;
            return Err(IfsError::new(format!("{what} faulted (stall {stall}): the strand did not move"), true).into());
        }
        if state == STATE_READY as i128 {
            return Ok(());
        }
        let now = h.monotonic();
        if now >= end {
            return Err(stock::timeout_error(h, what).into());
        }
        h.pause(now + pi);
    }
}

// IFS._extruder_clears: find, phase 1: the extruder alone retracts in
// FIND_STEP steps up to LENGTH mm, the toolhead sensor read after each.
// The mm retracted when the sensor cleared, else None
#[optimize(size)]
fn extruder_clears(h: &mut Host, length: f64) -> Result<Option<f64>, OpError> {
    let mut done = 0.;
    while done < length - 1e-6 {
        prim::check_stop(h, "find the slot in the toolhead")?;
        let step = kiln_motion::py::min2(FIND_STEP, length - done);
        let us = ifs(h).cfg.unload_speed;
        prim::run(h, &format!("M83\nG1 E-{} F{}", fmt(kiln_py::round_ndigits(step, 3)), fmt(us)))?;
        done += step;
        if ops::head_settled(h)? == Some(false) {
            return Ok(Some(done));
        }
    }
    Ok(None)
}

// IFS._find_head_slot: with the nozzle hot and the strand cut, phase 1
// (the extruder alone) then phase 2 (each slot of chans pulled back the
// unload length, lane only); the slot found gets the normal unload.
// Returns the slot; raises otherwise (find_result says why)
#[optimize(size)]
fn find_head_slot(h: &mut Host, chans: &[i64]) -> Result<i64, OpError> {
    let length = ifs(h).unload_len();
    prim::track(h, Some("cutting"), Some("unloading"), Some(0));
    ops::template(h, T_BEFORE, ops::old_new(0, 0))?;
    // A failure puts the fan, sensor and G-code state back (abort_gcode)
    ifs(h).swap_open = Some((0, 0));
    ifs(h).find_strand = None;
    let mut tried = 0;
    let r = (|| -> Result<i64, OpError> {
        let mut what = "find the slot in the toolhead".to_string();
        ops::ensure_hot(h)?;
        // An abort during the heat wait (heater held off) ends it here
        prim::check_stop(h, &what)?;
        // From the cut on the strand moves (_strand_left_in_tube)
        ifs(h).find_strand = Some(0);
        ops::template(h, T_CUT, ops::old_new(0, 0))?;
        ops::wait_moves(h);
        // No lane may hold the strand while the extruder pulls it
        let s = ifs(h);
        let mcu = s.is_mcu_mode;
        let held = if mcu { s.mcu_selected } else { s.st("chan").unwrap_or(0) as i64 };
        if held != 0 || mcu {
            prim::release(h, if held != 0 { held } else { CHANNELS[0] })?;
        }
        prim::track(h, Some("unloading"), Some("unloading"), Some(0));
        let us = ifs(h).cfg.unload_speed;
        if let Some(back) = extruder_clears(h, length)? {
            prim::run(h, &format!("M83\nG1 E{} F{}", fmt(kiln_py::round_ndigits(back, 3)), fmt(us)))?;
            if ops::head_settled(h)? == Some(true) {
                ifs(h).find_result = "pick".into();
                return Err(IfsError::new(
                    "the extruder alone clears the toolhead sensor on this printer, so pulling the slots can't tell which one is in the toolhead: name the slot (IFS_SET_CHANNEL CHANNEL=n), or pull the filament out by hand",
                    false,
                )
                .into());
            }
            let s = ifs(h);
            s.find_result = "tube".into();
            s.tube_blocked = true;
            h.ifs_save_variable("ifs_tube_blocked", &PyVal::Bool(true)).map_err(OpError::Gcode)?;
            return Err(IfsError::new(
                "the extruder alone moved the filament past the toolhead sensor and it did not come back: it sits in the tube above the sensor, slot unknown. IFS_FIND_HEAD_SLOT SLOT=n (the slot it is from) pulls it back; pulled out by hand: IFS_SET_CHANNEL CHANNEL=0",
                false,
            )
            .into());
        }
        let mut found = 0;
        for &chan in chans {
            what = format!("find the slot in the toolhead: slot {chan}");
            prim::check_stop(h, &what)?;
            tried = chan;
            ifs(h).target_channel = chan;
            prim::select(h, chan)?;
            let cleared = prim::retract_until_clear(h, chan, length, us, &what, false, false)?;
            ops::wait_moves(h);
            let ut = ifs(h).cfg.unload_timeout;
            prim::wait_ready(h, ut, &what)?;
            if cleared.is_none() && ops::head_settled(h)? == Some(true) {
                log::info(&format!("ifs: find: slot {chan} pulled back {} mm, the toolhead sensor still sees filament", fmt(length)));
                // Back where it was (a stall here: it isn't)
                prim::track(h, Some("feeding"), Some("loading"), Some(chan));
                lane_move(h, chan, length, us, &format!("feed slot {chan} back"))?;
                continue;
            }
            // This slot's strand left the sensor: a failure from here on
            // leaves it in the tube above it
            ifs(h).find_strand = Some(chan);
            prim::track(h, Some("feeding"), Some("loading"), Some(chan));
            if !prim::feed_until_head(h, chan, length + 10., us, &what)? {
                ifs(h).find_result = "error".into();
                return Err(IfsError::new(
                    format!(
                        "the toolhead sensor cleared while slot {chan} was pulled back, but slot {chan} does not bring filament back to it; nothing is recorded: check the toolhead and the tube"
                    ),
                    false,
                )
                .into());
            }
            found = chan;
            break;
        }
        if found == 0 {
            ifs(h).find_result = "none".into();
            let tried: Vec<String> = chans.iter().map(|c| c.to_string()).collect();
            return Err(IfsError::new(
                format!(
                    "no slot cleared the toolhead sensor (tried {}, {} mm each): pull the filament out of the toolhead by hand (cut the tip first if it is not cut), then try again",
                    tried.join(", "),
                    fmt(length)
                ),
                false,
            )
            .into());
        }
        log::info(&format!("ifs: find: slot {found} is the one in the toolhead"));
        ops::unload(h, found)?;
        Ok(found)
    })();
    let found = match r {
        Ok(f) => f,
        Err(e) => {
            // except Exception
            let s = ifs(h);
            if s.find_result.is_empty() || s.find_result == "found" {
                s.find_result = "error".into();
            }
            if tried != 0
                && !ifs(h).stop_requested
                && let Err(x) = prim::release_after_error(h, tried)
            {
                log::warning(&format!("ifs: release channel {tried} after a failed find: {}", ops::op_text(&x)));
            }
            return Err(e);
        }
    };
    let s = ifs(h);
    s.find_result = "found".into();
    s.find_strand = None;
    ops::set_channel(h, 0)?;
    prim::release(h, found)?;
    ops::template(h, T_AFTER, ops::old_new(found, 0))?;
    ifs(h).swap_open = None;
    Ok(found)
}

// IFS._strand_left_in_tube: after a failed or stopped find, a strand
// that had moved with the toolhead sensor now empty sits in the tube
// above it: the tube is blocked. The note for the error ("" none)
#[optimize(size)]
fn strand_left_in_tube(h: &mut Host) -> Result<String, CommandError> {
    let s = ifs(h);
    let slot = s.find_strand.take();
    let Some(slot) = slot else { return Ok(String::new()) };
    if s.tube_blocked {
        return Ok(String::new());
    }
    let settle = s.cfg.find_settle;
    if settle != 0. {
        // A fresh reading, after the moves the reset ended
        let t = h.monotonic() + settle;
        h.pause(t);
    }
    match prim::head_state(h) {
        Ok(Some(false)) => {}
        Ok(_) => return Ok(String::new()),
        Err(e) => return Err(raised(e)),
    }
    let s = ifs(h);
    s.find_result = "tube".into();
    s.tube_blocked = true;
    s.tube_slot = slot;
    h.ifs_save_variable("ifs_tube_blocked", &PyVal::Bool(true))?;
    let which = if slot != 0 { slot.to_string() } else { "unknown".into() };
    log::info(&format!("ifs: find failed with the strand (slot {which}) above the toolhead sensor: tube blocked"));
    if slot != 0 {
        return Ok(format!(
            "the toolhead sensor is clear now: slot {slot}'s strand sits in the tube above it. IFS_FIND_HEAD_SLOT SLOT={slot} pulls it back; pulled out by hand: IFS_SET_CHANNEL CHANNEL=0"
        ));
    }
    Ok("the toolhead sensor is clear now: the strand sits in the tube above it, slot unknown. IFS_FIND_HEAD_SLOT SLOT=n (the slot it is from) pulls it back; pulled out by hand: IFS_SET_CHANNEL CHANNEL=0".into())
}

// IFS._tube_unload: IFS_FIND_HEAD_SLOT SLOT=n with the tube blocked:
// lane n pulled back the unload length plus the tube pull-back, released
#[optimize(size)]
fn tube_unload(h: &mut Host, chan: i64) -> Result<(), OpError> {
    let what = format!("pull slot {chan} back from the tube");
    prim::select(h, chan)?;
    let s = ifs(h);
    let length = -(s.unload_len() + s.tube_len());
    let us = s.cfg.unload_speed;
    lane_move(h, chan, length, us, &what)?;
    ops::set_channel(h, 0)?;
    prim::release(h, chan)?;
    ifs(h).find_result = "found".into();
    Ok(())
}

/// Package I3b's IFS_FIND_HEAD_SLOT (pkg_i.rs's I3b block)
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    h.pkg_i.ifs.as_ref()?;
    Some(match name {
        "IFS_FIND_HEAD_SLOT" => cmd_find_head_slot(h, gcmd),
        _ => return None,
    })
}

// IFS.cmd_IFS_FIND_HEAD_SLOT
#[optimize(size)]
fn cmd_find_head_slot(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    // Nothing of an earlier find is read as this one's result
    let s = ifs(h);
    s.head_found = 0;
    s.find_result.clear();
    let slot = gcmd.get_int("SLOT", Some(Some(0)), int_check(0, CHANNELS[3] as i128))?.unwrap() as i64;
    let s = ifs(h);
    if !s.is_mcu_mode && !s.connected {
        return Err(cerr("IFS: not connected"));
    }
    if h.ifs_print_holds_printer() {
        return Err(cerr("IFS_FIND_HEAD_SLOT: not during a print"));
    }
    if slot != 0 && ifs(h).tube_blocked {
        if let Err(e) = run::run(h, Opts { op: "unload", target: slot, ..Opts::default() }, |h| tube_unload(h, slot).map_err(Fail::from)) {
            // except self.gcode.error
            if !is_internal(&e) {
                ifs(h).find_result = "error".into();
            }
            return Err(e);
        }
        ifs(h).head_found = slot;
        h.respond_info(&format!("IFS: slot {slot} pulled back from the tube"), true);
        return Ok(());
    }
    if slot != 0 {
        // Filament in the toolhead (or not): the user names its slot
        h.ifs_set_channel(slot, "user")?;
        let s = ifs(h);
        s.head_found = slot;
        s.find_result = "found".into();
        h.respond_info(&format!("IFS: slot {slot} recorded as in the toolhead"), true);
        return Ok(());
    }
    let s = ifs(h);
    if s.cfg.head_sensor.is_none() {
        return Err(cerr("IFS_FIND_HEAD_SLOT needs the toolhead sensor (head_sensor in [ifs])"));
    }
    if s.tube_blocked {
        s.find_result = "tube".into();
        if s.tube_slot != 0 {
            let t = s.tube_slot;
            return Err(cerr(format!("IFS_FIND_HEAD_SLOT: the tube above the toolhead sensor holds slot {t}'s filament: give SLOT={t}")));
        }
        return Err(cerr("IFS_FIND_HEAD_SLOT: the tube above the toolhead sensor holds filament from an unknown slot: give SLOT=n (the slot it is from)"));
    }
    let head = prim::head_state(h).map_err(raised)?;
    let Some(head) = head else {
        return Err(cerr("IFS_FIND_HEAD_SLOT: the toolhead sensor has no reading yet; try again"));
    };
    if !head {
        // Pulled out by hand after a find that didn't end: nothing whose
        // slot is unknown is left. A slot only adopted at startup isn't
        // in it either
        h.ifs_close_find(false)?;
        let s = ifs(h);
        if s.channel != 0 && s.channel_source == "adopted" {
            h.ifs_set_channel(0, "kiln")?;
        }
        h.respond_info("IFS: the toolhead is empty", true);
        return Ok(());
    }
    // A slot only adopted at startup is a guess: found like an unknown
    // one (tried first)
    let s = ifs(h);
    let guess = if s.channel_source == "adopted" { s.channel } else { 0 };
    if s.channel != 0 && guess == 0 {
        s.head_found = s.channel;
        let msg = format!("IFS: slot {} is in the toolhead (known)", s.channel);
        h.respond_info(&msg, true);
        return Ok(());
    }
    let home = ops::require_homed(h, gcmd)?;
    let mut chans = find_candidates(h)?;
    if chans.contains(&guess) {
        let mut v = vec![guess];
        v.extend(chans.iter().copied().filter(|c| *c != guess));
        chans = v;
    }
    if chans.is_empty() {
        return Err(cerr(
            "IFS_FIND_HEAD_SLOT: no slot has filament at the IFS: pull the filament out of the toolhead by hand (cut the tip first), then try again",
        ));
    }
    if guess != 0 {
        // The find records what it finds; failing, nothing is loaded
        log::info(&format!("ifs: find: adopted channel {guess} dropped, tried first"));
        h.ifs_set_channel(0, "kiln")?;
    }
    if !ifs(h).find_open {
        ifs(h).find_open = true;
        h.ifs_save_variable("ifs_find_open", &PyVal::Bool(true))?;
    }
    let fallback = ifs(h).cfg.find_temp;
    let restore = ops::heat(h, gcmd, &chans, Some(fallback))?;
    let runout_on = super::refill::runout_off(h, true);
    // keep_stop: an abort during the slot query above counts
    let opts = Opts { op: "unload", target: 0, keep_stop: true, home, ..Opts::default() };
    let r = match run::run(h, opts, |h| find_head_slot(h, &chans).map_err(Fail::from)) {
        Err(e) if !is_internal(&e) => {
            if ifs(h).find_result.is_empty() {
                ifs(h).find_result = "error".into();
            }
            match strand_left_in_tube(h) {
                Ok(note) if !note.is_empty() => Err(cerr(format!("{}; {note}", e.0))),
                Ok(_) => Err(e),
                Err(x) => Err(x),
            }
        }
        r => r,
    };
    // finally
    if let Some(i) = runout_on {
        super::refill::runout_restore(h, i);
    }
    ifs(h).find_strand = None;
    // an error in the finally replaces the command's
    ops::restore_heat(h, restore)?;
    let found = r?;
    ifs(h).head_found = found;
    h.respond_info(&format!("IFS: slot {found} was in the toolhead; unloaded"), true);
    Ok(())
}
