//! klipper/extras/ifs.py (Kiln v1.0.1-next c783e3df), stage 7 package
//! I3b: swap tuning (QuickSwap-like): IFS_TUNE, IFS_TUNE_SPEED,
//! IFS_TUNE_LOAD and IFS_TUNE_UNLOAD (`_tune_note` to `_tune_cmd`). The
//! stock firmware measures from the head sensor's timing (time x speed),
//! MCU mode from the feeder moves (no speed sweep, no tube test there).
//! The results go to variables.cfg (TUNE_VARS, `_save_tuned` in mod.rs);
//! IFS_TUNE_RESET and IFS_SET_FLUSH are I0's. Kiln's bugs kept (D7).

use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::py::{max2, min2};
use kiln_motion::CommandError;
use kiln_serial::log;

use super::find::raised;
use super::model::{mask_channels, IfsError, CHANNELS, TUNE_SPEEDS, TUNE_TUBE_STEPS};
use super::ops::{self, T_AFTER, T_BEFORE, T_CUT};
use super::prim::{self, OpError};
use super::run::{self, Fail, Opts};
use super::serial::fcode;
use super::state::ifs;
use super::{save_tuned, stock};
use crate::gcode::{cerr, CResult};
use crate::printer::Host;

/// The commands package I3b ports here (IFS_TUNE_RESET is I0's)
pub const PORTED: [&str; 4] = ["IFS_TUNE", "IFS_TUNE_SPEED", "IFS_TUNE_LOAD", "IFS_TUNE_UNLOAD"];

#[optimize(size)]
fn int_check(min: i128, max: i128) -> Check {
    Check { minval: Some(Num::I(min)), maxval: Some(Num::I(max)), ..Check::NONE }
}

/// `except IfsError` (SlotEmpty and HeadNotClear too): not a G-code
/// error, not an internal one, not a path kiln-host doesn't run
#[optimize(size)]
fn is_ifs(e: &OpError) -> bool {
    match e {
        OpError::Gcode(_) => false,
        _ => !e.not_ported() && !e.ifs().is_some_and(|x| x.msg.starts_with(crate::gcode::INTERNAL)),
    }
}

/// "%g" % v
#[optimize(size)]
fn g(v: f64) -> String {
    prim::fmt(v)
}

// IFS._tune_note
#[optimize(size)]
fn tune_note(h: &mut Host, progress: f64, msg: &str) {
    let s = ifs(h);
    s.tune_progress = Some(max2(0., min2(1., progress)));
    s.tune_message = msg.to_string();
    log::info(&format!("ifs: tune: {msg}"));
}

/// self._save_tuned(key, var, value) inside an operation
#[optimize(size)]
fn save(h: &mut Host, key: &str, var: &str, value: f64) -> Result<(), OpError> {
    save_tuned(h, key, var, Some(value)).map_err(OpError::Gcode)
}

// IFS._tune_park: a lane pulled back from the toolhead sensor to where a
// swap's unload leaves it: until the sensor clears, then the tube
// pull-back
#[optimize(size)]
fn tune_park(h: &mut Host, chan: i64, speed: f64) -> Result<(), OpError> {
    let what = format!("park channel {chan}");
    let mut speed = speed;
    let mut tube_speed = speed;
    let s = ifs(h);
    if s.is_mcu_mode {
        // The stop at the sensor runs on up to two feeder moves, longer
        // the faster: park at a swap's own speeds
        speed = s.cfg.unload_speed;
        tube_speed = s.tuned.speed.filter(|v| *v != 0.).unwrap_or(s.cfg.retract_speed);
    }
    let ll = ifs(h).cfg.load_length;
    prim::retract_until_clear(h, chan, ll, speed, &what, false, true)?;
    let tube = ifs(h).tube_len();
    if tube != 0. {
        prim::unload_start(h, chan, tube, tube_speed, None, false)?;
        let ut = ifs(h).cfg.unload_timeout;
        prim::wait_ready(h, ut, &what)?;
    }
    Ok(())
}

// IFS._tune_run: a lane fed from where it rests up to the head sensor,
// then parked again. The distance fed (mm)
#[optimize(size)]
fn tune_run(h: &mut Host, chan: i64, speed: f64) -> Result<f64, OpError> {
    let what = format!("channel {chan} at {} mm/min", g(speed));
    let ll = ifs(h).cfg.load_length;
    let reached = match prim::feed_until_head(h, chan, ll, speed, &what) {
        Ok(r) => r,
        Err(e) if is_ifs(&e) => {
            if !ifs(h).stop_requested {
                tune_check_present(h, chan)?;
            }
            return Err(e);
        }
        Err(e) => return Err(e),
    };
    if !reached {
        tune_check_present(h, chan)?;
        return Err(IfsError::new(format!("{what}: filament did not reach the toolhead"), true).into());
    }
    let dist = ifs(h).last_feed;
    tune_park(h, chan, speed)?;
    Ok(dist)
}

// IFS._tune_check_present: after a failed tuning feed, SlotEmpty if the
// slot has no filament at the IFS any more (a fresh status); the feed's
// own error when the status can't be read
#[optimize(size)]
fn tune_check_present(h: &mut Host, chan: i64) -> Result<(), OpError> {
    match super::backend(h).query_status(h) {
        Ok(()) => {}
        Err(e) if !e.not_ported && !e.msg.starts_with(crate::gcode::INTERNAL) => {
            log::info(&format!("ifs: tune: status after a failed feed: {}", e.msg));
            return Ok(());
        }
        Err(e) => return Err(e.into()),
    }
    let silk = ifs(h).st("silk_state").map(|v| v as i64);
    if !mask_channels(silk).contains(&chan) {
        log::info(&format!("ifs: tune: slot {chan} has no filament at the IFS"));
        return Err(OpError::SlotEmpty(IfsError::new(format!("slot {chan}: no filament at the IFS (did it come out?): put it back, then Retry"), false)));
    }
    Ok(())
}

// IFS._tune_recover: after a failed tuning feed, the fault cleared and
// what was fed pulled back (best effort)
#[optimize(size)]
fn tune_recover(h: &mut Host, chan: i64) -> Result<(), OpError> {
    let fed = ifs(h).last_feed;
    let r = (|| -> Result<(), OpError> {
        if !ifs(h).is_mcu_mode {
            // MCU mode has no board fault to clear (and no serial link)
            stock::request(h, fcode::RESET)?;
            let st = ifs(h).cfg.select_timeout;
            prim::wait_ready(h, st, &format!("recover channel {chan}"))?;
        }
        if prim::head_has_filament(h)? == Some(true) {
            let ls = ifs(h).cfg.load_speed;
            tune_park(h, chan, ls)?;
        } else if fed > 0. {
            let us = ifs(h).cfg.unload_speed;
            prim::unload_start(h, chan, fed, us, None, false)?;
            let ut = ifs(h).cfg.unload_timeout;
            prim::wait_ready(h, ut, &format!("recover channel {chan}"))?;
        }
        Ok(())
    })();
    match r {
        Err(e) if is_ifs(&e) => {
            log::info(&format!("ifs: tune: recovery of channel {chan}: {}", ops::op_text(&e)));
            Ok(())
        }
        r => r,
    }
}

/// repr() of a list of floats ("[1.0, 2.5]")
#[optimize(size)]
fn float_list(v: &[f64]) -> String {
    let items: Vec<String> = v.iter().map(|x| kiln_py::repr(*x)).collect();
    format!("[{}]", items.join(", "))
}

// IFS._tune_speed: one lane fed at rising speeds from load_speed up, 2
// runs each, up to the first failure or slip (20 % longer than at
// load_speed); one step below the fastest that worked
#[optimize(size)]
fn tune_speed(h: &mut Host, chan: i64, prog: (f64, f64)) -> Result<f64, OpError> {
    let (ls, max) = {
        let c = &ifs(h).cfg;
        (c.load_speed, c.tune_max_speed)
    };
    let mut speeds: Vec<f64> = TUNE_SPEEDS.iter().copied().filter(|v| ls < *v && *v <= max).collect();
    speeds.insert(0, ls);
    let mut reference: Option<f64> = None;
    let mut best: Option<usize> = None;
    let n = speeds.len();
    for (i, &speed) in speeds.iter().enumerate() {
        tune_note(h, prog.0 + (prog.1 - prog.0) * i as f64 / n as f64, &format!("slot {chan}: feeding at {} mm/min", g(speed)));
        let r = (|| -> Result<Vec<f64>, OpError> { Ok(vec![tune_run(h, chan, speed)?, tune_run(h, chan, speed)?]) })();
        let dists = match r {
            Ok(d) => d,
            Err(e) if is_ifs(&e) => {
                if ifs(h).stop_requested {
                    return Err(e);
                }
                log::info(&format!("ifs: tune: {} mm/min failed: {}", g(speed), ops::op_text(&e)));
                tune_recover(h, chan)?;
                if matches!(e, OpError::SlotEmpty(_)) {
                    // Not a speed limit: nothing is saved
                    return Err(e);
                }
                break;
            }
            Err(e) => return Err(e),
        };
        match reference {
            None => reference = Some(min2(dists[0], dists[1])),
            Some(r) => {
                if max2(dists[0], dists[1]) > r * 1.2 + 10. {
                    log::info(&format!("ifs: tune: {} mm/min slips ({} mm, {} at {})", g(speed), float_list(&dists), kiln_py::fmt_f(r, 1), g(speeds[0])));
                    break;
                }
            }
        }
        best = Some(i);
    }
    let Some(best) = best else {
        return Err(IfsError::new(format!("slot {chan} does not feed reliably at {} mm/min", g(speeds[0])), true).into());
    };
    Ok(speeds[best.saturating_sub(1)])
}

// IFS._tune_load: the distance from a lane's parked position to the head
// sensor, the shorter of 2 runs (settle: one run first)
#[optimize(size)]
fn tune_load(h: &mut Host, chan: i64, speed: f64, settle: bool) -> Result<f64, OpError> {
    prim::select(h, chan)?;
    if settle {
        tune_run(h, chan, speed)?;
    }
    let a = tune_run(h, chan, speed)?;
    let b = tune_run(h, chan, speed)?;
    Ok(min2(a, b))
}

// IFS._tune_unload: a real unload of the loaded lane, measured. The mm
// it took to clear the sensor
#[optimize(size)]
fn tune_unload(h: &mut Host, chan: i64) -> Result<Option<f64>, OpError> {
    ops::template(h, T_BEFORE, ops::old_new(chan, 0))?;
    // A failure runs abort_gcode and, with the toolhead clear, blocks the
    // tube, as IFS_UNLOAD's (Kiln 8cb74744)
    ifs(h).swap_open = Some((chan, 0));
    ops::ensure_hot(h)?;
    // The strand moves from the cut on (_unload_left_in_tube)
    ifs(h).unload_strand = chan;
    ops::template(h, T_CUT, ops::old_new(chan, 0))?;
    ops::wait_moves(h);
    // Longer than needed: the sensor ends it
    let s = ifs(h);
    let length = 1.5 * max2(s.cfg.unload_length, s.unload_len());
    let cleared = ops::unload_len(h, chan, Some(length))?;
    ifs(h).unload_strand = 0;
    ops::set_channel(h, 0)?;
    prim::release(h, chan)?;
    ops::template(h, T_AFTER, ops::old_new(chan, 0))?;
    ifs(h).swap_open = None;
    Ok(cleared)
}

// IFS._tune_tube: the shortest pull-back after the head sensor clears
// that still lets another lane past the merge (TUNE_TUBE_STEPS from the
// current one down); the shortest that worked plus 10 mm, at most the
// current one
#[optimize(size)]
fn tune_tube(h: &mut Host, chan: i64, other: i64, speed: f64) -> Result<f64, OpError> {
    let base = ifs(h).tube_len();
    let mut steps = vec![base];
    steps.extend(TUNE_TUBE_STEPS.iter().copied().filter(|t| *t < base));
    let mut expect: Option<f64> = None;
    let mut best: Option<f64> = None;
    let mut last = base;
    let (ll, ut) = {
        let c = &ifs(h).cfg;
        (c.load_length, c.unload_timeout)
    };
    for &t in &steps {
        let what = format!("tube test, slot {chan} pulled back {} mm", g(t));
        let p = ifs(h).tune_progress.unwrap_or(0.);
        tune_note(h, p, &what);
        prim::select(h, chan)?;
        if !prim::feed_until_head(h, chan, ll, speed, &what)? {
            tune_check_present(h, chan)?;
            return Err(IfsError::new(format!("{what}: filament did not reach the toolhead"), true).into());
        }
        prim::retract_until_clear(h, chan, ll, speed, &what, false, true)?;
        prim::unload_start(h, chan, t, speed, None, false)?;
        prim::wait_ready(h, ut, &what)?;
        last = t;
        prim::select(h, other)?;
        let r = (|| -> Result<(), OpError> {
            let reached = match prim::feed_until_head(h, other, ll, speed, &what) {
                Ok(r) => r,
                Err(e) if is_ifs(&e) => {
                    if !ifs(h).stop_requested {
                        tune_check_present(h, other)?;
                    }
                    return Err(e);
                }
                Err(e) => return Err(e),
            };
            if !reached {
                tune_check_present(h, other)?;
                return Err(IfsError::new(format!("slot {other} did not reach the toolhead"), true).into());
            }
            let lf = ifs(h).last_feed;
            match expect {
                None => expect = Some(lf),
                Some(x) => {
                    if lf > x * 1.2 + 10. {
                        return Err(IfsError::new(format!("slot {other} fed slowly (blocked?)"), true).into());
                    }
                }
            }
            Ok(())
        })();
        match r {
            Ok(()) => {}
            Err(e) if is_ifs(&e) => {
                if ifs(h).stop_requested {
                    return Err(e);
                }
                log::info(&format!("ifs: tune: {what}: {}", ops::op_text(&e)));
                tune_recover(h, other)?;
                if matches!(e, OpError::SlotEmpty(_)) {
                    // Not a blocked merge: nothing is saved
                    return Err(e);
                }
                break;
            }
            Err(e) => return Err(e),
        }
        tune_park(h, other, speed)?;
        best = Some(t);
    }
    // Back to a pull-back that works for the lane tested
    if let Some(b) = best
        && last < b
    {
        prim::select(h, chan)?;
        prim::unload_start(h, chan, b - last, speed, None, false)?;
        prim::wait_ready(h, ut, &format!("park channel {chan}"))?;
    }
    let Some(b) = best else {
        return Err(IfsError::new(format!("slot {chan} blocks slot {other} even pulled back {} mm", g(base)), true).into());
    };
    Ok(min2(b + 10., base))
}

/// What `_tune_all` does (its do_* arguments)
#[derive(Clone, Copy)]
struct Parts {
    speed: bool,
    load: bool,
    unload: bool,
    tube: bool,
}

// IFS._tune_all: the measured unload of the loaded lane, then with the
// toolhead empty the speed on the first lane, each lane's load distance,
// the tube test with the first two; the lanes released at the end
#[optimize(size)]
fn tune_all(h: &mut Host, chans: &[i64], d: Parts) -> Result<(), OpError> {
    let r = (|| -> Result<(), OpError> {
        tune_note(h, 0., "starting");
        let chan = ifs(h).channel;
        if d.unload && chan != 0 && prim::head_has_filament(h)? != Some(false) {
            tune_note(h, 0.02, &format!("measuring the unload of slot {chan}"));
            ifs(h).target_channel = chan;
            if let Some(cleared) = tune_unload(h, chan)? {
                save(h, "unload_dist", "ifs_unload_dist", (cleared + 10.).ceil())?;
            }
        }
        if prim::head_has_filament(h)? == Some(true) {
            return Err(IfsError::new("the toolhead holds filament; unload it first (IFS_UNLOAD)", false).into());
        }
        let s = ifs(h);
        let mut speed = s.tuned.speed.filter(|v| *v != 0.).unwrap_or(s.cfg.load_speed);
        let first = chans[0];
        if d.speed {
            ifs(h).target_channel = first;
            tune_note(h, 0.1, &format!("slot {first}: settling"));
            prim::select(h, first)?;
            let ls = ifs(h).cfg.load_speed;
            tune_run(h, first, ls)?;
            speed = tune_speed(h, first, (0.1, 0.5))?;
            save(h, "speed", "ifs_speed", speed)?;
        }
        if d.load {
            let n = chans.len();
            for (i, &chan) in chans.iter().enumerate() {
                ifs(h).target_channel = chan;
                tune_note(h, 0.5 + 0.35 * i as f64 / n as f64, &format!("slot {chan}: measuring the load distance"));
                let dist = tune_load(h, chan, speed, !(d.speed && chan == first))?;
                save(h, "load_dist", &format!("ifs_load_dist_{chan}"), kiln_py::round_ndigits(dist, 1))?;
            }
        }
        if d.tube && chans.len() >= 2 {
            ifs(h).target_channel = chans[0];
            tune_note(h, 0.85, &format!("tube test with slots {} and {}", chans[0], chans[1]));
            let t = tune_tube(h, chans[0], chans[1], speed)?;
            save(h, "tube_unload", "ifs_tube_unload", t)?;
        }
        for &chan in chans {
            prim::release(h, chan)?;
        }
        let msg = format!("done: {}", tune_summary(h));
        tune_note(h, 1., &msg);
        Ok(())
    })();
    // finally
    ifs(h).tune_progress = None;
    r
}

// IFS._tune_summary
#[optimize(size)]
pub fn tune_summary(h: &mut Host) -> String {
    let t = &ifs(h).tuned;
    let set = |v: Option<f64>| v.filter(|x| *x != 0.);
    let dists: Vec<String> = CHANNELS
        .iter()
        .filter_map(|&c| set(t.load_dist[(c - 1) as usize]).map(|d| format!("{c}: {} mm", kiln_py::fmt_f(d, 0))))
        .collect();
    let mm = |v: Option<f64>| set(v).map_or("default".to_string(), |x| format!("{} mm", kiln_py::fmt_f(x, 0)));
    format!(
        "speed {}; load {}; unload {}; tube pull-back {}; flush {}",
        set(t.speed).map_or("default".to_string(), |x| format!("{} mm/min", kiln_py::fmt_f(x, 0))),
        if dists.is_empty() { "default".to_string() } else { dists.join(", ") },
        mm(t.unload_dist),
        mm(t.tube_unload),
        mm(t.flush)
    )
}

// IFS._tune_channels: CHANNEL=, else every slot with filament in the IFS
// (a fresh status)
#[optimize(size)]
fn tune_channels(h: &mut Host, gcmd: &GCodeCommand) -> Result<Vec<i64>, CommandError> {
    let s = ifs(h);
    if !s.is_mcu_mode && !s.connected {
        return Err(cerr("IFS: not connected"));
    }
    h.ifs_refuse_blocked()?;
    if ifs(h).cfg.head_sensor.is_none() {
        return Err(cerr("IFS tuning needs the toolhead sensor (head_sensor in [ifs])"));
    }
    if h.ifs_print_holds_printer() {
        return Err(cerr("IFS tuning: not during a print"));
    }
    run::run(h, Opts { wait: false, ..Opts::default() }, |h| super::backend(h).query_status(h).map_err(Fail::Ifs))?;
    let loaded = ifs(h).present();
    let chan = gcmd.get_int("CHANNEL", Some(Some(0)), int_check(0, CHANNELS[3] as i128))?.unwrap() as i64;
    if chan != 0 {
        if !loaded.contains(&chan) {
            return Err(cerr(format!("IFS tuning: slot {chan} has no filament")));
        }
        return Ok(vec![chan]);
    }
    if loaded.is_empty() {
        return Err(cerr("IFS tuning: no filament in any slot"));
    }
    Ok(loaded)
}

/// self._head_has_filament() read in a command (an IfsError there is
/// klippy's internal error)
#[optimize(size)]
fn head_in_cmd(h: &mut Host) -> Result<Option<bool>, CommandError> {
    prim::head_has_filament(h).map_err(raised)
}

// IFS._tune_cmd
#[optimize(size)]
fn tune_cmd(h: &mut Host, gcmd: &GCodeCommand, mut d: Parts) -> CResult {
    let chans = tune_channels(h, gcmd)?;
    if ifs(h).is_mcu_mode && (d.speed || d.tube) {
        // See tune.rs's head: no speed sweep, no tube test
        let s = ifs(h);
        let msg = format!(
            "IFS: on Klipper firmware the feed speed stays {} mm/min and the tube pull-back {} mm (no stall detection on the feeder to find their limits)",
            kiln_py::fmt_f(s.tuned.speed.filter(|v| *v != 0.).unwrap_or(s.cfg.load_speed), 0),
            kiln_py::fmt_f(s.tube_len(), 0)
        );
        h.respond_info(&msg, true);
        d.speed = false;
        d.tube = false;
        if !(d.load || d.unload) {
            return Ok(());
        }
    }
    if d.tube && chans.len() < 2 {
        if gcmd.get_int("TUBE", Some(Some(0)), Check::NONE)?.unwrap() != 0 {
            return Err(cerr("IFS tuning: the tube test needs two slots with filament"));
        }
        d.tube = false;
    }
    let chan = ifs(h).channel;
    let unload = d.unload && chan != 0 && head_in_cmd(h)? != Some(false);
    let restore = super::refill::runout_off(h, true);
    let r = (|| -> CResult {
        if unload {
            // A real unload: cut and extruder move, so homed and hot
            let home = ops::require_homed(h, gcmd)?;
            ifs(h).tune_unloaded = chan;
            let opts = Opts { op: "tune", target: chan, home, ..Opts::default() };
            let c = chans.clone();
            ops::with_heat(h, gcmd, &[chan], opts, move |h| tune_all(h, &c, Parts { speed: false, load: false, unload: true, tube: false }))?;
        }
        let opts = Opts { op: "tune", target: chans[0], ..Opts::default() };
        let p = Parts { unload: false, ..d };
        run::run(h, opts, |h| tune_all(h, &chans, p).map_err(Fail::from))
    })();
    // finally
    if let Some(i) = restore {
        super::refill::runout_restore(h, i);
    }
    r?;
    let msg = format!("IFS tuning saved: {}", tune_summary(h));
    h.respond_info(&msg, true);
    Ok(())
}

/// Package I3b's tuning commands (pkg_i.rs's I3b block)
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    h.pkg_i.ifs.as_ref()?;
    let none = Parts { speed: false, load: false, unload: false, tube: false };
    Some(match name {
        "IFS_TUNE" => cmd_tune(h, gcmd),
        "IFS_TUNE_SPEED" => tune_cmd(h, gcmd, Parts { speed: true, ..none }),
        "IFS_TUNE_LOAD" => tune_cmd(h, gcmd, Parts { load: true, ..none }),
        "IFS_TUNE_UNLOAD" => cmd_tune_unload(h, gcmd),
        _ => return None,
    })
}

// IFS.cmd_IFS_TUNE
#[optimize(size)]
fn cmd_tune(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let get = |name: &str| -> Result<bool, CommandError> { Ok(gcmd.get_int(name, Some(Some(1)), Check::NONE)?.unwrap() != 0) };
    let speed = get("SPEED")?;
    let load = get("LOAD")?;
    let unload = get("UNLOAD")?;
    let tube = gcmd.get_int("TUBE", Some(Some(0)), Check::NONE)?.unwrap() != 0;
    tune_cmd(h, gcmd, Parts { speed, load, unload, tube })
}

// IFS.cmd_IFS_TUNE_UNLOAD: with CHANNEL= and nothing loaded, the slot is
// loaded first (a normal load, purged)
#[optimize(size)]
fn cmd_tune_unload(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let chan = gcmd.get_int("CHANNEL", Some(Some(0)), int_check(0, CHANNELS[3] as i128))?.unwrap() as i64;
    let tube = gcmd.get_int("TUBE", Some(Some(0)), Check::NONE)?.unwrap() != 0;
    if ifs(h).channel == 0 || head_in_cmd(h)? == Some(false) {
        if chan == 0 {
            return Err(cerr("IFS_TUNE_UNLOAD: nothing loaded; give CHANNEL= to load a slot first"));
        }
        // Load it the normal way (purges), then measure its unload
        ops::tool_change(h, gcmd, chan)?;
    }
    tune_cmd(h, gcmd, Parts { speed: false, load: false, unload: true, tube })
}
