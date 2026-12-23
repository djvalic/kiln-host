//! klipper/extras/ifs.py (Kiln v1.0.1-next c783e3df), stage 7 package
//! I3a: the operations. The swap (`_swap`: before_gcode, the cut, the
//! unload, the load, the purge rounds or the prime), the unload of the
//! toolhead, the eject, the heating around them (`_heat`, `_ensure_hot`,
//! `_restore_heat`, `_with_heat`, `_unload_left_in_tube`), the printer's
//! homing inside an operation (`_require_homed`, `_home_printer`), the
//! templates (`_run_template`) and the commands IFS_SWAP, IFS_LOAD,
//! IFS_UNLOAD, IFS_EJECT and IFS_PREFEED. The pre-feeds and the auto-refill
//! are refill.rs's. Kiln's bugs kept (D7).

use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::CommandError;
use kiln_serial::log;
use kiln_template::value::Value;

use super::model::{self, IfsError, PRIME_AT_PRINT_MARGIN, PURGE_OUT_MARGIN};
use super::prim::{self, fmt, OpError};
use super::run::{self, Fail, Opts};
use super::state::{self, ifs};
use crate::gcode::{cerr, is_internal, CResult};
use crate::printer::Host;
use crate::pyval::PyVal;

/// The commands package I3a ports
pub const PORTED: [&str; 5] = ["IFS_SWAP", "IFS_LOAD", "IFS_UNLOAD", "IFS_EJECT", "IFS_PREFEED"];

/// The [ifs] templates (state::Cfg.templates' order)
pub const T_BEFORE: usize = 0;
pub const T_CUT: usize = 1;
pub const T_UNLOAD: usize = 2;
pub const T_PURGE_START: usize = 3;
pub const T_PURGE: usize = 4;
pub const T_PRIME: usize = 5;
pub const T_PRIME_AT_PRINT: usize = 6;
pub const T_AFTER: usize = 7;
pub const T_ABORT: usize = 8;

/// A template's keyword argument (a Python int or float)
#[derive(Clone, Copy)]
pub enum Param {
    I(i64),
    F(f64),
}

#[optimize(size)]
fn int_check(min: i128, max: i128) -> Check {
    Check { minval: Some(Num::I(min)), maxval: Some(Num::I(max)), ..Check::NONE }
}

// IFS._run_template(template, **params)
#[optimize(size)]
pub fn run_template(h: &mut Host, which: usize, params: Vec<(&str, Param)>) -> CResult {
    let t = ifs(h).cfg.templates[which].clone();
    let kw = params
        .into_iter()
        .map(|(k, v)| {
            (
                k.to_string(),
                match v {
                    Param::I(i) => Value::Int(i),
                    Param::F(f) => Value::Float(f),
                },
            )
        })
        .collect();
    let script = crate::extras::pkg_j::render(h, &t.name, &t.script, crate::extras::pkg_j::Ctx::Params(kw))?;
    h.run_script_from_command(&script)
}

/// _run_template as a step of an operation
#[optimize(size)]
pub(super) fn template(h: &mut Host, which: usize, params: Vec<(&str, Param)>) -> Result<(), OpError> {
    run_template(h, which, params).map_err(OpError::Gcode)
}

/// OLD= and NEW=
#[optimize(size)]
pub(super) fn old_new(old: i64, new: i64) -> Vec<(&'static str, Param)> {
    vec![("OLD", Param::I(old)), ("NEW", Param::I(new))]
}

/// self._set_channel(chan) inside an operation
#[optimize(size)]
pub(super) fn set_channel(h: &mut Host, chan: i64) -> Result<(), OpError> {
    h.ifs_set_channel(chan, "kiln").map_err(OpError::Gcode)
}

#[optimize(size)]
pub(super) fn wait_moves(h: &mut Host) {
    kiln_motion::toolhead::wait_moves(h);
}

// IFS._homed: toolhead homed_axes has x, y and z
#[optimize(size)]
fn homed(h: &mut Host) -> bool {
    let t = h.monotonic();
    let st = h.toolhead_status(t);
    let axes = match state::status_get(&st, "homed_axes") {
        Some(PyVal::Str(s)) => s.clone(),
        _ => String::new(),
    };
    "xyz".chars().all(|a| axes.contains(a))
}

// IFS._require_homed: whether the operation homes first (home=)
#[optimize(size)]
pub(super) fn require_homed(h: &mut Host, gcmd: &GCodeCommand) -> Result<bool, CommandError> {
    if homed(h) {
        return Ok(false);
    }
    if gcmd.get_int("HOME", Some(Some(0)), int_check(0, 1))?.unwrap() == 0 {
        return Err(cerr("IFS: home the printer first (G28)"));
    }
    if h.ifs_print_holds_printer() {
        return Err(cerr("IFS: home the printer first (G28); it is not homed by itself during a print or a pause"));
    }
    if h.pkg_r.resume.as_ref().is_some_and(|r| r.available()) {
        // Homing sends the bed down: the interrupted print's place is lost
        return Err(cerr(
            "IFS: this would home the printer, and the interrupted print could not be continued any more. Continue it first (RESUME_INTERRUPTED CONFIRM=1) or give it up (CLEAR_INTERRUPTED)",
        ));
    }
    Ok(true)
}

// IFS._home_printer: G28 at the start of an operation (home=True)
#[optimize(size)]
pub fn home_printer(h: &mut Host) -> CResult {
    h.respond_info("IFS: homing first (G28)", true);
    prim::track(h, Some("homing_printer"), None, None);
    h.run_script_from_command("G28")?;
    prim::track(h, Some(""), None, None);
    if !homed(h) {
        return Err(cerr("IFS: homing did not home x, y and z"));
    }
    Ok(())
}

/// The extruder's heater (lookup_object('extruder').get_heater())
#[optimize(size)]
fn extruder_heater(h: &Host) -> Option<usize> {
    h.pkg_h.heaters.iter().position(|ht| ht.name == "extruder")
}

/// heater.get_status(now)[key]
#[optimize(size)]
fn heater_value(h: &Host, i: usize, key: &str) -> f64 {
    match state::status_get(&h.pkg_h.heaters[i].get_status(), key) {
        Some(PyVal::Float(f)) => *f,
        _ => 0.,
    }
}

// IFS._heat: the nozzle hot enough to move filament (only the target,
// M104; the operation waits in _ensure_hot). The target to put back, or
// None
#[optimize(size)]
pub(super) fn heat(h: &mut Host, gcmd: &GCodeCommand, chans: &[i64], fallback: Option<f64>) -> Result<Option<f64>, CommandError> {
    let Some(i) = extruder_heater(h) else { return Ok(None) };
    let target = heater_value(h, i, "target");
    let check = Check { minval: Some(Num::F(0.)), maxval: Some(Num::F(350.)), ..Check::NONE };
    let temp = match gcmd.get_float("TEMP", Some(None), check)? {
        Some(t) => t,
        None => {
            let min_extrude = h.pkg_h.heaters[i].min_extrude_temp;
            if target >= min_extrude {
                // Set, so no new target; still below min_extrude_temp: the
                // first extruder move waits for it (Kiln 18bfc150)
                if heater_value(h, i, "temperature") < min_extrude {
                    h.respond_info(&format!("IFS: waiting for the nozzle to reach {}", kiln_py::fmt_f(target, 0)), true);
                    ifs(h).heat_wait = Some(target);
                }
                return Ok(None);
            }
            let s = ifs(h);
            let temps: Vec<Option<f64>> = chans.iter().filter(|c| **c != 0).map(|c| s.slot_temp(*c)).collect();
            let mut known: Vec<f64> = temps.iter().flatten().copied().filter(|t| *t != 0.).collect();
            if let Some(f) = fallback
                && known.len() < temps.len()
            {
                known.push(f);
            }
            // max(known): the first of the largest
            match known.split_first() {
                Some((first, rest)) => rest.iter().fold(*first, |m, t| if *t > m { *t } else { m }),
                None => s.cfg.default_temp,
            }
        }
    };
    h.respond_info(&format!("IFS: heating the nozzle to {}", kiln_py::fmt_f(temp, 0)), true);
    h.run_script_from_command(&format!("M104 S{}", fmt(temp)))?;
    ifs(h).heat_wait = Some(temp);
    Ok(if target != temp { Some(target) } else { None })
}

// IFS._ensure_hot: wait for the target _heat set, once, before an
// extruder move
#[optimize(size)]
pub fn ensure_hot(h: &mut Host) -> Result<(), OpError> {
    let Some(temp) = ifs(h).heat_wait.take() else { return Ok(()) };
    let phase = std::mem::replace(&mut ifs(h).phase, "heating".into());
    prim::run(h, &format!("M109 S{}", fmt(temp)))?;
    ifs(h).phase = phase;
    Ok(())
}

// IFS._restore_heat
#[optimize(size)]
pub(super) fn restore_heat(h: &mut Host, target: Option<f64>) -> CResult {
    ifs(h).heat_wait = None;
    if let Some(t) = target {
        h.run_script_from_command(&format!("M104 S{}", fmt(t)))?;
    }
    Ok(())
}

// IFS._with_heat: _heat, _run(func), the target put back; a failed
// unload that left the toolhead empty blocks the tube (its note joins the
// error)
#[optimize(size)]
pub(super) fn with_heat(h: &mut Host, gcmd: &GCodeCommand, chans: &[i64], opts: Opts, func: impl FnOnce(&mut Host) -> Result<(), OpError>) -> CResult {
    let restore = heat(h, gcmd, chans, None)?;
    ifs(h).unload_strand = 0;
    let r = match run::run(h, opts, |h| func(h).map_err(Fail::from)) {
        Err(e) if !is_internal(&e) => match unload_left_in_tube(h) {
            Ok(note) if !note.is_empty() => Err(cerr(format!("{}; {note}", e.0))),
            Ok(_) => Err(e),
            Err(x) => Err(x),
        },
        r => r,
    };
    // finally
    ifs(h).unload_strand = 0;
    // an error in the finally replaces the operation's
    restore_heat(h, restore)?;
    r
}

// IFS._unload_left_in_tube: after a failed or stopped unload with the
// toolhead sensor now clear, the slot's strand may sit in the tube: the
// tube is blocked. The note for the error ("" none)
#[optimize(size)]
fn unload_left_in_tube(h: &mut Host) -> Result<String, CommandError> {
    let chan = std::mem::take(&mut ifs(h).unload_strand);
    let s = ifs(h);
    if chan == 0 || s.tube_blocked || s.channel != chan {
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
        Err(e) => return Err(cerr(e.msg)),
    }
    h.ifs_set_channel(0, "kiln")?;
    let s = ifs(h);
    s.tube_blocked = true;
    s.tube_slot = chan;
    h.ifs_save_variable("ifs_tube_blocked", &PyVal::Bool(true))?;
    log::info(&format!("ifs: unload of slot {chan} failed with the toolhead empty: tube blocked"));
    Ok(format!(
        "the toolhead sensor is clear now: slot {chan}'s strand may still sit in the tube above it. IFS_FIND_HEAD_SLOT SLOT={chan} pulls it back; pulled out by hand: IFS_SET_CHANNEL CHANNEL=0"
    ))
}

// IFS._adopted_disproved: an unload of a slot only adopted at startup
// left the toolhead full: nothing is recorded as loaded, the error says
// why
#[optimize(size)]
fn adopted_disproved(h: &mut Host, chan: i64, err: &mut IfsError) -> Result<(), OpError> {
    let s = ifs(h);
    if s.channel != chan || s.channel_source != "adopted" {
        return Ok(());
    }
    log::info(&format!("ifs: adopted channel {chan} is not in the toolhead (its unload left the sensor full): dropped"));
    h.ifs_set_channel(0, "kiln").map_err(OpError::Gcode)?;
    err.msg = format!(
        "{}; slot {chan} was only a guess from startup (the IFS pointed at it), and pulling it back did not clear the toolhead: the filament there is from another slot. Nothing is recorded as loaded now: IFS_FIND_HEAD_SLOT finds the slot, or IFS_SET_CHANNEL CHANNEL=n names it",
        err.msg
    );
    Ok(())
}

// IFS._unload: select the slot, pull it back (the extruder retracting
// with it: unload_gcode on the serial link, the feeder's steps in MCU
// mode) until the toolhead sensor clears, then into the tube. The mm
// pulled until the sensor cleared, None without a head sensor
#[optimize(size)]
pub(super) fn unload(h: &mut Host, chan: i64) -> Result<Option<f64>, OpError> {
    unload_len(h, chan, None)
}

// IFS._unload(chan, length=): length or self._unload_len() (IFS_TUNE's
// measured unload passes a longer one)
#[optimize(size)]
pub(super) fn unload_len(h: &mut Host, chan: i64, length: Option<f64>) -> Result<Option<f64>, OpError> {
    let what = format!("unload channel {chan}");
    let s = ifs(h);
    let length = length.filter(|l| *l != 0.).unwrap_or_else(|| s.unload_len());
    let mcu = s.is_mcu_mode;
    let speed = s.cfg.unload_speed;
    prim::select(h, chan)?;
    prim::track(h, Some("unloading"), Some("unloading"), Some(chan));
    let mut p = old_new(chan, 0);
    p.extend([("LENGTH", Param::F(length)), ("SPEED", Param::F(speed)), ("RETRACT", Param::I(if mcu { 0 } else { 1 }))]);
    template(h, T_UNLOAD, p)?;
    let mut cleared = None;
    if ifs(h).cfg.head_sensor.is_some() {
        match prim::retract_until_clear(h, chan, length, speed, &what, mcu, true) {
            Ok(c) => cleared = c,
            Err(OpError::HeadNotClear(mut e)) => {
                adopted_disproved(h, chan, &mut e)?;
                return Err(OpError::HeadNotClear(e));
            }
            Err(e) => return Err(e),
        }
    } else {
        prim::unload_start(h, chan, length, speed, None, mcu)?;
    }
    wait_moves(h);
    let ut = ifs(h).cfg.unload_timeout;
    prim::wait_ready(h, ut, &what)?;
    let s = ifs(h);
    let tube = s.tube_len();
    // self._tube_speed(): self.tuned['speed'] or self.retract_speed
    let tube_speed = s.tuned.speed.filter(|v| *v != 0.).unwrap_or(s.cfg.retract_speed);
    if tube != 0. {
        prim::unload_start(h, chan, tube, tube_speed, None, false)?;
        prim::wait_ready(h, ut, &what)?;
    }
    Ok(cleared)
}

// IFS._nozzle_scale: nozzle diameter / 0.4 (1 if unknown)
#[optimize(size)]
fn nozzle_scale(h: &mut Host) -> f64 {
    let nd = h.printer.configfile().borrow().setting_json("extruder", "nozzle_diameter");
    let nd = nd.as_ref();
    // float(...): a number, or a str float() reads
    let v = match nd {
        Some(serde_json::Value::Number(n)) => n.as_f64(),
        Some(serde_json::Value::String(s)) => kiln_py::parse_float(s).ok(),
        Some(serde_json::Value::Bool(b)) => Some(*b as i64 as f64),
        _ => None,
    };
    v.map_or(1., |d| d / 0.4)
}

// IFS._sensor_purge: the extruder feeds purge_confirm mm in purge_step
// steps, the head sensor checked before each and at the end. The finish
// length for purge_gcode
#[optimize(size)]
fn sensor_purge(h: &mut Host, chan: i64) -> Result<f64, OpError> {
    let what = format!("purge channel {chan}");
    let scale = nozzle_scale(h);
    let (confirm, pstep, ps, finish) = {
        let c = &ifs(h).cfg;
        (c.purge_confirm, c.purge_step, c.push_speed, c.purge_finish)
    };
    let total = confirm * scale;
    let mut done = 0.;
    loop {
        prim::check_stop(h, &what)?;
        if prim::head_has_filament(h)? == Some(false) {
            return Err(IfsError::new(format!("{what}: no filament at the toolhead sensor"), true).into());
        }
        if done >= total - 1e-6 {
            break;
        }
        let step = kiln_motion::py::min2(pstep, total - done);
        prim::run(h, &format!("M83\nG1 E{} F{}", fmt(kiln_py::round_ndigits(step, 3)), fmt(ps)))?;
        wait_moves(h);
        done += step;
    }
    Ok(kiln_py::round_ndigits(finish * scale, 3))
}

// IFS._flush_volume: None if either colour is unknown
#[optimize(size)]
fn flush_volume(h: &mut Host, old: i64, new: i64) -> Option<i64> {
    let s = ifs(h);
    let colors = s.colors();
    let a = if old != 0 { colors[(old - 1) as usize].as_deref().and_then(model::parse_color) } else { None };
    let b = colors[(new - 1) as usize].as_deref().and_then(model::parse_color);
    let (mut a, mut b) = (a?, b?);
    if s.cfg.stock_color_quirk {
        a = model::stock_color_quirk(a);
        b = model::stock_color_quirk(b);
    }
    Some(model::flush_volume(a, b))
}

// IFS._purge_rounds: (rounds, flush volume)
#[optimize(size)]
fn purge_rounds(h: &mut Host, old: i64, new: i64) -> (i64, Option<i64>) {
    let vol = flush_volume(h, old, new);
    let c = &ifs(h).cfg;
    if c.purge_rounds != 0 {
        return (c.purge_rounds, vol);
    }
    if old == 0 {
        // Nothing in the toolhead to flush out: 1 round
        return (1, vol);
    }
    match vol {
        None => (2, vol),
        Some(v) => (if v > c.purge_threshold { 2 } else { 1 }, vol),
    }
}

// IFS._purge_mode: purge_mode_variable's save variable as a number
#[optimize(size)]
pub(super) fn purge_mode(h: &mut Host) -> Option<i64> {
    let var = ifs(h).cfg.purge_mode_variable.clone()?;
    // int(mode): an int, a bool, a float (truncated), a str int() reads
    match state::saved(h, &var)? {
        PyVal::Int(i) => Some(i as i64),
        PyVal::Bool(b) => Some(b as i64),
        PyVal::Float(f) if f.is_finite() => Some(f.trunc() as i64),
        PyVal::Str(s) => kiln_py::parse_int(&s).ok().map(|i| i as i64),
        _ => None,
    }
}

// IFS._purge_mode_says_slicer: 0 or 2
#[optimize(size)]
fn purge_mode_says_slicer(h: &mut Host) -> bool {
    matches!(purge_mode(h), Some(0 | 2))
}

// IFS._swap_purges: whether a swap purges at the box
#[optimize(size)]
fn swap_purges(h: &mut Host, gcmd: &GCodeCommand) -> Result<bool, CommandError> {
    let purge = gcmd.get_int("PURGE", Some(None), int_check(0, 1))?;
    // Any swap ends the wait for the first load, one in a pause too; a swap
    // from layer 1 on is never the first load
    let first = std::mem::take(&mut ifs(h).first_swap_pending);
    if first && h.ifs_in_print() && current_layer(h) < 1 {
        if purge.is_none() && purge_mode(h) == Some(0) {
            // Mode 0: the slicer's prime tower does the purge. Mode 2's
            // files have no prime tower and the slicer doesn't flush before
            // the first tool: a full purge at the box
            return Ok(false);
        }
        log::info("ifs: first tool load of the print: purging");
        return Ok(true);
    }
    if let Some(p) = purge {
        return Ok(p != 0);
    }
    if ifs(h).cfg.purge_mode_variable.is_none() || !h.ifs_in_print() {
        return Ok(true);
    }
    Ok(!purge_mode_says_slicer(h))
}

// IFS.cmd_FIRST_LOADED (_IFS_FIRST_LOADED, PRINT_START's): the print's
// first colour is in the nozzle already, the next swap is not its first
// load. Moves, heats and says nothing
#[optimize(size)]
pub(super) fn cmd_first_loaded(h: &mut Host, gcmd: &GCodeCommand) -> CResult {
    let chan = gcmd.get_int("CHANNEL", Some(Some(0)), Check::NONE)?.unwrap() as i64;
    let s = ifs(h);
    if chan != 0 && chan == s.channel && s.channel_source != "adopted" {
        s.first_swap_pending = false;
    }
    Ok(())
}

// IFS._current_layer: the layer the slicer last reported
// (SET_PRINT_STATS_INFO), 0 without one
#[optimize(size)]
fn current_layer(h: &mut Host) -> i64 {
    let now = h.monotonic();
    let ps = h.get_status("print_stats", now).and_then(|r| r.ok()).unwrap_or(PyVal::None);
    let info = state::status_get(&ps, "info").cloned().unwrap_or(PyVal::None);
    // int(info.get('current_layer')), 0 when it can't be read
    match state::status_get(&info, "current_layer") {
        Some(PyVal::Int(i)) => *i as i64,
        Some(PyVal::Bool(b)) => *b as i64,
        Some(PyVal::Float(f)) if f.is_finite() => f.trunc() as i64,
        Some(PyVal::Str(s)) => kiln_py::parse_int(s).map(|i| i as i64).unwrap_or(0),
        _ => 0,
    }
}

/// A float in a status value (int or float)
#[optimize(size)]
fn num(v: Option<&PyVal>) -> Option<f64> {
    match v? {
        PyVal::Float(f) => Some(*f),
        PyVal::Int(i) => Some(*i as f64),
        PyVal::Bool(b) => Some(*b as i64 as f64),
        _ => None,
    }
}

/// Python's truth of a status value
#[optimize(size)]
fn truthy(v: Option<&PyVal>) -> bool {
    match v {
        None | Some(PyVal::None) => false,
        Some(PyVal::Bool(b)) => *b,
        Some(PyVal::Int(i)) => *i != 0,
        Some(PyVal::Float(f)) => *f != 0.,
        Some(PyVal::Str(s)) => !s.is_empty(),
        Some(PyVal::List(l) | PyVal::Tuple(l)) => !l.is_empty(),
        Some(PyVal::Dict(d)) => !d.is_empty(),
        Some(_) => true,
    }
}

/// str() of a status value (a name)
#[optimize(size)]
fn pystr(v: Option<&PyVal>) -> String {
    match v {
        None | Some(PyVal::None) => "None".into(),
        Some(PyVal::Str(s)) => s.clone(),
        Some(v) => crate::pyval::repr(v),
    }
}

/// min and max of a list of floats as Python's (the first of equals)
#[optimize(size)]
fn min_max(v: &[f64]) -> (f64, f64) {
    let mut lo = v[0];
    let mut hi = v[0];
    for x in &v[1..] {
        if *x < lo {
            lo = *x;
        }
        if *x > hi {
            hi = *x;
        }
    }
    (lo, hi)
}

// IFS._at_print_ok: a swap without purge may prime at the print position
#[optimize(size)]
fn at_print_ok(h: &mut Host) -> bool {
    if !ifs(h).cfg.prime_at_print || !h.ifs_in_print() {
        return false;
    }
    if purge_mode(h) != Some(0) {
        return false;
    }
    if current_layer(h) < 2 {
        return false;
    }
    let now = h.monotonic();
    let mut why: Option<String> = None;
    if h.excl.is_none() {
        why = Some("no object labels".into());
    } else {
        let gm = h.gcode_move_status();
        let pos: Vec<f64> = match state::status_get(&gm, "gcode_position") {
            Some(PyVal::List(l) | PyVal::Tuple(l)) => l.iter().map(|v| num(Some(v)).unwrap_or(0.)).collect(),
            _ => vec![0.; 4],
        };
        let st = h.get_status("exclude_object", now).and_then(|r| r.ok()).unwrap_or(PyVal::None);
        let objs: Vec<PyVal> = match state::status_get(&st, "objects") {
            Some(PyVal::List(l) | PyVal::Tuple(l)) => l.clone(),
            _ => Vec::new(),
        };
        let m = PRIME_AT_PRINT_MARGIN;
        let cur = state::status_get(&st, "current_object");
        if truthy(cur) {
            why = Some(format!("inside object {}", pystr(cur)));
        } else if objs.is_empty() {
            why = Some("no object labels".into());
        }
        if why.is_none() {
            for o in &objs {
                let poly: Vec<PyVal> = match state::status_get(o, "polygon") {
                    Some(PyVal::List(l) | PyVal::Tuple(l)) => l.clone(),
                    _ => Vec::new(),
                };
                if poly.is_empty() {
                    why = Some(format!("object {} has no outline", pystr(state::status_get(o, "name"))));
                    break;
                }
                let pt = |p: &PyVal, i: usize| match p {
                    PyVal::List(l) | PyVal::Tuple(l) => num(l.get(i)).unwrap_or(0.),
                    _ => 0.,
                };
                let xs: Vec<f64> = poly.iter().map(|p| pt(p, 0)).collect();
                let ys: Vec<f64> = poly.iter().map(|p| pt(p, 1)).collect();
                let (x0, x1) = min_max(&xs);
                let (y0, y1) = min_max(&ys);
                if x0 - m <= pos[0] && pos[0] <= x1 + m && y0 - m <= pos[1] && pos[1] <= y1 + m {
                    why = Some(format!(
                        "{},{} is at object {}",
                        kiln_py::fmt_f(pos[0], 1),
                        kiln_py::fmt_f(pos[1], 1),
                        pystr(state::status_get(o, "name"))
                    ));
                    break;
                }
            }
        }
    }
    if let Some(w) = why {
        log::info(&format!("ifs: prime at the box, not at the print: {w}"));
        return false;
    }
    true
}

// IFS._head_settled: the toolhead sensor after the moves have ended and
// it has reported again
#[optimize(size)]
pub(super) fn head_settled(h: &mut Host) -> Result<Option<bool>, OpError> {
    wait_moves(h);
    let settle = ifs(h).cfg.find_settle;
    if settle != 0. {
        let t = h.monotonic() + settle;
        h.pause(t);
    }
    Ok(prim::head_has_filament(h)?)
}

// IFS._pre_cut_retract: before the cut of OLD (every swap of a print, any
// purge mode, purging or not), release the lane and retract the extruder
// alone. The mm retracted (a prime adds it, a purge covers it), 0 when it
// doesn't apply
#[optimize(size)]
fn pre_cut_retract(h: &mut Host, old: i64, new: i64) -> Result<f64, OpError> {
    let length = ifs(h).cfg.pre_cut_retract_length;
    if length == 0. {
        return Ok(0.);
    }
    let heater = extruder_heater(h);
    let gm = h.gcode_move_status();
    let factor = |k: &str| num(state::status_get(&gm, k)).unwrap_or(1.);
    let s = ifs(h);
    // Any record of OLD in the nozzle (Kiln's load, the user's word, a
    // startup guess), as zMod: the toolhead sensor below says filament is
    // there
    let reason: Option<String> = if s.channel != old {
        Some(format!("slot {old} not loaded"))
    } else if s.refill_busy {
        Some("auto-refill".into())
    } else if !h.ifs_in_print() {
        Some("not printing".into())
    } else if [old, new].iter().any(|c| ifs(h).materials[(c - 1) as usize].mtype.as_deref() != Some("PLA")) {
        Some("not PLA to PLA".into())
    } else if heater.is_none_or(|i| heater_value(h, i, "temperature") < h.pkg_h.heaters[i].min_extrude_temp) {
        Some("nozzle below min_extrude_temp".into())
    } else if ["extrude_factor", "speed_factor"].iter().any(|k| (factor(k) - 1.).abs() > 1e-6) {
        // The retract (G1, scaled) and the prime would differ
        Some("flow or speed override not 100 %".into())
    } else if prim::head_has_filament(h)? != Some(true) {
        Some("toolhead sensor doesn't see filament".into())
    } else {
        // all(c in mask_channels(self._query_status().get('silk_state'))
        // for c in (old, new)): a fresh F13 per slot, until one is missing
        let mut all = true;
        for c in [old, new] {
            super::backend(h).query_status(h)?;
            if !ifs(h).present().contains(&c) {
                all = false;
                break;
            }
        }
        if !all { Some(format!("no filament at the IFS for slot {old} or {new}")) } else { None }
    };
    if let Some(r) = reason {
        log::info(&format!("ifs: pre-cut retract skipped: {r}"));
        return Ok(0.);
    }
    prim::check_stop(h, "pre-cut retract")?;
    prim::release(h, old)?;
    prim::check_stop(h, "pre-cut retract")?;
    // The strand moves from here on (_unload_left_in_tube)
    ifs(h).unload_strand = old;
    prim::track(h, Some("cutting"), Some("unloading"), Some(old));
    let sp = ifs(h).cfg.pre_cut_retract_speed;
    prim::run(h, &format!("M83\nG1 E-{} F{}", fmt(length), fmt(sp)))?;
    if head_settled(h)? != Some(true) {
        return Err(IfsError::new(
            "pre-cut retract: the toolhead sensor cleared, the strand may have left the extruder; check the filament path (or lower pre_cut_retract_length)",
            false,
        )
        .into());
    }
    prim::check_stop(h, "pre-cut retract")?;
    log::info(&format!("ifs: pre-cut retract of slot {old}: {} mm", fmt(length)));
    Ok(length)
}

/// _swap's keyword arguments
struct SwapArgs {
    flush: Option<f64>,
    rounds: Option<i64>,
    purge: bool,
    at_print: bool,
    allow_pre_cut: bool,
}

// IFS._swap: before_gcode, the cut and unload of OLD (if it is in the
// toolhead), the load of NEW, then the purge rounds or the prime
#[optimize(size)]
fn swap(h: &mut Host, old: i64, new: i64, a: SwapArgs) -> Result<(), OpError> {
    if old != 0 {
        prim::track(h, Some("cutting"), Some("unloading"), Some(old));
    } else {
        prim::track(h, Some("selecting"), Some("selecting"), Some(new));
    }
    template(h, T_BEFORE, old_new(old, new))?;
    ifs(h).swap_open = Some((old, new));
    // Stock cuts only when the toolhead sensor shows filament
    let head = prim::head_has_filament(h)?;
    // The old slot ran empty at the IFS and its strand is still in the
    // toolhead: a cut and unload can't pull it back (Kiln c1329db0)
    let purge_out = old != 0 && head == Some(true) && strand_left_free(h, old);
    // Priming at the print needs the cut (cut_gcode takes the head back)
    let at_print = a.at_print && !a.purge && old != 0 && head != Some(false) && !purge_out;
    let mut compensation = 0.;
    if old != 0 && head == Some(false) {
        log::info(&format!("ifs: toolhead empty, skipping cut of channel {old}"));
        set_channel(h, 0)?;
    } else if purge_out {
        // Pushed out at the purge box instead: then the new slot loads
        // into the empty toolhead (no cut)
        purge_out_strand(h, old, new)?;
        set_channel(h, 0)?;
    } else if old != 0 {
        prim::track(h, Some("cutting"), Some("unloading"), Some(old));
        ensure_hot(h)?;
        // An abort during the heat wait ends it here
        prim::check_stop(h, "swap")?;
        // pre_cut_retract_length: the prime puts back what it took, a purge
        // covers it. Not when priming at the print (prime_at_print)
        if a.allow_pre_cut && !at_print && old != new {
            compensation = pre_cut_retract(h, old, new)?;
        }
        let mut p = old_new(old, new);
        if at_print {
            p.push(("AT_PRINT", Param::I(1)));
        }
        // The strand moves from the cut on (_unload_left_in_tube)
        ifs(h).unload_strand = old;
        template(h, T_CUT, p)?;
        wait_moves(h);
        unload(h, old)?;
        ifs(h).unload_strand = 0;
        set_channel(h, 0)?;
    }
    prim::select(h, new)?;
    let (ll, ls) = {
        let c = &ifs(h).cfg;
        (c.load_length, c.load_speed)
    };
    prim::load(h, new, ll, ls)?;
    if !a.purge {
        prime(h, old, new, at_print, compensation)?;
        ifs(h).swap_open = None;
        return Ok(());
    }
    // Stock purge, in rounds
    let (auto_rounds, vol) = purge_rounds(h, old, new);
    let mut flush = a.flush;
    let mut rounds = a.rounds;
    let s = ifs(h);
    if flush.is_none()
        && let Some(f) = s.tuned.flush
    {
        flush = Some(f);
        if rounds.is_none() && s.cfg.purge_rounds == 0 {
            rounds = Some(1);
        }
    }
    let flush = flush.unwrap_or(s.cfg.flush_length);
    let mut rounds = rounds.unwrap_or(auto_rounds);
    if s.cfg.sensor_purge {
        rounds = 1;
    }
    let vol_s = vol.map_or("None".to_string(), |v| v.to_string());
    log::info(&format!("ifs: swap {old} -> {new}, flush volume {vol_s}, {rounds} rounds of {} mm", kiln_py::fmt_f(flush, 0)));
    for rnd in 1..=rounds {
        prim::track(h, Some("purging"), Some("loading"), Some(new));
        let mut p = old_new(old, new);
        p.extend([("ROUND", Param::I(rnd)), ("ROUNDS", Param::I(rounds))]);
        template(h, T_PURGE_START, p)?;
        wait_moves(h);
        ensure_hot(h)?;
        if ifs(h).cfg.push_length != 0. {
            prim::push(h, new, None)?;
        }
        prim::release(h, new)?;
        set_channel(h, new)?;
        // The extruder purges (the IFS has let go)
        prim::track(h, Some("purging"), Some("loading"), Some(new));
        let fs = ifs(h).cfg.flush_speed;
        let fl = if ifs(h).cfg.sensor_purge { sensor_purge(h, new)? } else { flush };
        let mut p = old_new(old, new);
        p.extend([("ROUND", Param::I(rnd)), ("ROUNDS", Param::I(rounds)), ("FLUSH", Param::F(fl)), ("FLUSH_SPEED", Param::F(fs))]);
        template(h, T_PURGE, p)?;
        wait_moves(h);
        prim::clear_inserted(h, new)?;
    }
    template(h, T_AFTER, old_new(old, new))?;
    ifs(h).swap_open = None;
    Ok(())
}

// IFS._strand_left_free: a print's swap away from OLD while its slot
// reads empty at the IFS (the caller checks the toolhead sensor sees
// filament): the strand's end is past the IFS feeder
#[optimize(size)]
fn strand_left_free(h: &mut Host, old: i64) -> bool {
    h.ifs_in_print() && ifs(h).st("silk_state").is_some() && !ifs(h).present().contains(&old)
}

// IFS._purge_out: the rest of OLD's strand out through the nozzle at the
// purge box, in purge_gcode rounds of flush_length, until the toolhead
// sensor clears; at most the slot's tube plus PURGE_OUT_MARGIN
#[optimize(size)]
fn purge_out_strand(h: &mut Host, old: i64, new: i64) -> Result<f64, OpError> {
    let what = format!("purge out channel {old}");
    let s = ifs(h);
    let tube = s.tuned.load_dist[(old - 1) as usize].filter(|v| *v != 0.).unwrap_or(s.cfg.load_length);
    let limit = tube + PURGE_OUT_MARGIN;
    let chunk = if s.cfg.flush_length != 0. { s.cfg.flush_length } else { 90. };
    log::info(&format!(
        "ifs: slot {old} ran empty at the IFS with its strand in the toolhead: purging it out at the box (at most {} mm)",
        fmt(limit)
    ));
    h.respond_info(&format!("IFS: slot {old} ran out at the IFS: purging the rest of its filament at the purge box before loading slot {new}"), true);
    prim::track(h, Some("purging"), Some("unloading"), Some(old));
    let mut p = old_new(old, new);
    p.extend([("ROUND", Param::I(1)), ("ROUNDS", Param::I(2))]);
    template(h, T_PURGE_START, p)?;
    wait_moves(h);
    ensure_hot(h)?;
    let mut done = 0.;
    let mut rnd = 0;
    loop {
        prim::check_stop(h, &what)?;
        if done >= limit - 1e-6 {
            // The old slot stays loaded: no refill left armed on it
            super::refill::refill_disarm(h, &format!("purge-out of slot {old} failed"));
            return Err(IfsError::new(
                format!(
                    "{what}: {} mm pushed out at the purge box and the toolhead sensor still sees filament (the tube holds less): the strand is stuck or slot {old} is not empty. The swap to slot {new} is not done; pull the filament out at the toolhead",
                    fmt(done)
                ),
                false,
            )
            .into());
        }
        let step = kiln_motion::py::min2(chunk, limit - done);
        rnd += 1;
        prim::track(h, Some("purging"), Some("unloading"), Some(old));
        // NEW=old: the wipe follows the old filament; ROUNDS past this
        // round: no brush (the swap's own purge ends with it)
        let fs = ifs(h).cfg.flush_speed;
        let mut p = old_new(old, old);
        p.extend([
            ("ROUND", Param::I(rnd)),
            ("ROUNDS", Param::I(rnd + 1)),
            ("FLUSH", Param::F(kiln_py::round_ndigits(step, 3))),
            ("FLUSH_SPEED", Param::F(fs)),
        ]);
        template(h, T_PURGE, p)?;
        done += step;
        if head_settled(h)? == Some(false) {
            log::info(&format!("ifs: {what}: toolhead clear after {} mm", fmt(done)));
            return Ok(done);
        }
    }
}

// IFS._prime: a swap without purge: feed prime_length (plus the pre-cut
// retract) into the nozzle, release, prime_gcode (or prime_at_print_gcode
// at the print position), F23, after_gcode
#[optimize(size)]
fn prime(h: &mut Host, old: i64, new: i64, at_print: bool, compensation: f64) -> Result<(), OpError> {
    let insert_length = ifs(h).cfg.prime_length + compensation;
    log::info(&format!(
        "ifs: swap {old} -> {new} without purge, prime {} mm{}",
        fmt(insert_length),
        if at_print { " at the print position" } else { "" }
    ));
    prim::track(h, Some("priming"), Some("loading"), Some(new));
    if !at_print {
        let mut p = old_new(old, new);
        p.extend([("ROUND", Param::I(1)), ("ROUNDS", Param::I(1))]);
        template(h, T_PURGE_START, p)?;
    }
    wait_moves(h);
    ensure_hot(h)?;
    if insert_length != 0. {
        prim::push(h, new, Some(insert_length))?;
    }
    prim::release(h, new)?;
    set_channel(h, new)?;
    prim::track(h, Some("priming"), Some("loading"), Some(new));
    template(h, if at_print { T_PRIME_AT_PRINT } else { T_PRIME }, old_new(old, new))?;
    wait_moves(h);
    prim::clear_inserted(h, new)?;
    template(h, T_AFTER, old_new(old, new))
}

// IFS._unload_toolhead: the first half of a swap (cut, unload, pull back),
// then the lane released; a failed unload releases it too (not after
// IFS_STOP)
#[optimize(size)]
fn unload_toolhead(h: &mut Host, chan: i64) -> Result<(), OpError> {
    prim::track(h, Some("cutting"), Some("unloading"), Some(chan));
    template(h, T_BEFORE, old_new(chan, 0))?;
    // A failure puts the fan, sensor and G-code state back (abort_gcode)
    ifs(h).swap_open = Some((chan, 0));
    let r = (|| -> Result<(), OpError> {
        if prim::head_has_filament(h)? == Some(false) {
            log::info(&format!("ifs: toolhead empty, skipping cut of channel {chan}"));
        } else {
            prim::track(h, Some("cutting"), Some("unloading"), Some(chan));
            ensure_hot(h)?;
            prim::check_stop(h, &format!("unload channel {chan}"))?;
            // The strand moves from the cut on (_unload_left_in_tube)
            ifs(h).unload_strand = chan;
            template(h, T_CUT, old_new(chan, 0))?;
            wait_moves(h);
            unload(h, chan)?;
            ifs(h).unload_strand = 0;
        }
        Ok(())
    })();
    if let Err(err) = r {
        // except Exception (an internal error too)
        if !ifs(h).stop_requested
            && let Err(e) = prim::release_after_error(h, chan)
        {
            // The unload error is the one the user needs to see
            log::warning(&format!("ifs: release channel {chan} after a failed unload: {}", op_text(&e)));
            if let Some(ie) = err.ifs() {
                return Err(OpError::Ifs(IfsError::new(
                    format!("{}; the lane may still be clamped, IFS_RELEASE CHANNEL={chan} frees it", ie.msg),
                    ie.fault,
                )));
            }
        }
        return Err(err);
    }
    set_channel(h, 0)?;
    prim::release(h, chan)?;
    template(h, T_AFTER, old_new(chan, 0))?;
    ifs(h).swap_open = None;
    Ok(())
}

/// str(e) of what a step raised
#[optimize(size)]
pub fn op_text(e: &OpError) -> String {
    match e {
        OpError::Ifs(e) | OpError::HeadNotClear(e) | OpError::SlotEmpty(e) | OpError::Fault(e) => e.msg.clone(),
        OpError::Gcode(e) => e.0.clone(),
    }
}

// IFS._eject: pull an idle lane out of the IFS (spool change), release
#[optimize(size)]
fn eject(h: &mut Host, chan: i64) -> Result<(), OpError> {
    prim::select(h, chan)?;
    let (el, es, et) = {
        let c = &ifs(h).cfg;
        (c.eject_length, c.eject_speed, c.eject_timeout)
    };
    prim::unload_start(h, chan, el, es, Some(et), false)?;
    prim::wait_ready(h, et, &format!("eject channel {chan}"))?;
    prim::release(h, chan)
}

// IFS._tool_change: IFS_SWAP and IFS_LOAD. changing is set for the whole
// change (the queued-moves wait in _run included): no refill arms in it
#[optimize(size)]
pub(super) fn tool_change(h: &mut Host, gcmd: &GCodeCommand, new: i64) -> CResult {
    ifs(h).changing = true;
    let r = tool_change_run(h, gcmd, new);
    // finally
    ifs(h).changing = false;
    r
}

// IFS._tool_change_run
#[optimize(size)]
fn tool_change_run(h: &mut Host, gcmd: &GCodeCommand, new: i64) -> CResult {
    let old = ifs(h).channel;
    h.ifs_refuse_blocked()?;
    prim::refuse_no_head_mcu(h)?;
    // A slot only adopted at startup is loaded again
    if new == old && gcmd.get_int("FORCE", Some(Some(0)), Check::NONE)?.unwrap() == 0 && ifs(h).channel_source != "adopted" {
        if h.ifs_in_print() {
            // The print's first tool is already in the nozzle
            ifs(h).first_swap_pending = false;
        }
        h.respond_info(&format!("IFS: channel {new} already loaded"), true);
        return Ok(());
    }
    // Refuse an empty slot before anything moves
    let s = ifs(h);
    if s.st("silk_state").is_some() && !s.present().contains(&new) {
        return Err(cerr(format!("IFS: slot {new} has no filament, the swap is not done (nothing was cut)")));
    }
    if let Some((pold, backup)) = ifs(h).refill_pending
        && pold == old
    {
        // A tool change away from a slot that ran out at the IFS before
        // its end reached the toolhead: its tools go to the backup now and
        // the refill is off; the swap purges the rest out first
        super::refill::refill_disarm(h, &format!("tool change to slot {new}"));
        let moved = super::refill::refill_map_tools(h, old, backup);
        if !moved.is_empty() {
            let tools: Vec<String> = moved.iter().map(|t| format!("T{t}")).collect();
            h.respond_info(&format!("IFS: slot {old} ran out: {} now on slot {backup}", tools.join(", ")), true);
        }
    }
    let flush = gcmd.get_float("FLUSH", Some(None), Check::minval(0.))?;
    let rounds = gcmd.get_int("ROUNDS", Some(None), int_check(1, 5))?.map(|r| r as i64);
    // The pre-cut retract only for the print's own tool changes
    let allow_pre_cut = !ifs(h).refill_busy && h.ifs_in_print();
    let purge = swap_purges(h, gcmd)?;
    // Read here, before anything moves: the position is the print's
    let at_print = !purge && at_print_ok(h);
    let home = require_homed(h, gcmd)?;
    let opts = Opts { op: if old != 0 { "swap" } else { "load" }, target: new, home, ..Opts::default() };
    let a = SwapArgs { flush, rounds, purge, at_print, allow_pre_cut };
    with_heat(h, gcmd, &[old, new], opts, move |h| swap(h, old, new, a))
}

// ---- G-code commands ----

/// Package I3a's commands (pkg_i.rs's I3a block)
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    h.pkg_i.ifs.as_ref()?;
    Some(match name {
        "IFS_SWAP" => cmd_swap(h, gcmd, "CHANNEL"),
        "IFS_LOAD" => cmd_swap(h, gcmd, "SLOT"),
        "IFS_UNLOAD" => cmd_unload(h, gcmd),
        "IFS_EJECT" => cmd_eject(h, gcmd),
        "IFS_PREFEED" => cmd_prefeed(h, gcmd),
        _ => return None,
    })
}

// IFS._get_channel (mod.rs)
use super::get_channel;

// IFS.cmd_IFS_SWAP (CHANNEL=), cmd_IFS_LOAD (SLOT=)
#[optimize(size)]
fn cmd_swap(h: &mut Host, gcmd: &mut GCodeCommand, name: &str) -> CResult {
    let chan = get_channel(h, gcmd, name)?;
    tool_change(h, gcmd, chan)
}

// IFS.cmd_IFS_UNLOAD: a strand in the tube is refused first (the slot
// may be a guess)
#[optimize(size)]
fn cmd_unload(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    h.ifs_refuse_blocked()?;
    let loaded = ifs(h).channel;
    let slot = super::get_slot_or_0(h, gcmd, "SLOT", Some(loaded as i128))?;
    if slot == 0 {
        return Err(cerr("IFS_UNLOAD: nothing loaded; give SLOT="));
    }
    if loaded != 0 && slot != loaded {
        return Err(cerr(format!("IFS_UNLOAD: slot {slot} is not loaded (slot {loaded} is)")));
    }
    let home = require_homed(h, gcmd)?;
    let opts = Opts { op: "unload", target: slot, home, ..Opts::default() };
    with_heat(h, gcmd, &[slot], opts, move |h| unload_toolhead(h, slot))
}

// IFS.cmd_IFS_EJECT: the loaded slot is unloaded first
#[optimize(size)]
fn cmd_eject(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let slot = get_channel(h, gcmd, "SLOT")?;
    if slot == ifs(h).channel {
        let home = require_homed(h, gcmd)?;
        let opts = Opts { op: "eject", target: slot, home, ..Opts::default() };
        return with_heat(h, gcmd, &[slot], opts, move |h| {
            unload_toolhead(h, slot)?;
            eject(h, slot)
        });
    }
    // an IfsError raised from the command itself: klippy's internal error
    if ifs(h).channel == 0
        && prim::head_has_filament(h).map_err(|e| if e.not_ported { cerr(e.msg) } else { crate::gcode::internal(format!("IfsError: {}", e.msg)) })?
            == Some(true)
    {
        return Err(cerr("IFS_EJECT: the toolhead holds filament from an unknown slot; IFS_UNLOAD SLOT=n first"));
    }
    run::run(h, Opts { op: "eject", target: slot, ..Opts::default() }, |h| eject(h, slot).map_err(Fail::from))
}

// IFS.cmd_IFS_PREFEED
#[optimize(size)]
fn cmd_prefeed(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let chan = get_channel(h, gcmd, "CHANNEL")?;
    h.ifs_refuse_blocked()?;
    if chan == ifs(h).channel {
        return Err(cerr(format!("IFS_PREFEED: channel {chan} is loaded in the toolhead")));
    }
    prim::run_runout_off(h, "prefeed", chan, |h| super::refill::prefeed_channel(h, chan))
}
