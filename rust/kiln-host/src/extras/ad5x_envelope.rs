//! Kiln's klipper/extras/ad5x_envelope.py (v1.2.2-fixes a7ab4577;
//! xy_allowed per axis from Kiln afa17869, issue #132): the manual-move
//! safe area. A G0/G1/G2/G3/TESTZ line sent by itself in a
//! gcode/script request must stay in the box (0..220 by default,
//! intersected with the config range) and not go down below the Z floor
//! (the lowest known probe trigger minus z_floor_margin) to lower than
//! where the line started. Moves from macros, extras, print files, homing
//! and probing are not limited.
//!
//! The Python replaces three things at klippy:connect; here they are:
//! - kin.check_move: the toolhead's `ThHost::check_move_extra` (Host's
//!   calls `check_move`), after kin.check_move in move() and drip_move();
//! - kin.get_status: pkg_m1's toolhead status calls `kin_axes`;
//! - webhooks' gcode/script endpoint: pkg_w's Wait::Script with `hand`
//!   calls `run_script`.
//! The hook points always exist in kiln-host; only an empty box (the
//! config range outside x_min..x_max or y_min..y_max) fails the install,
//! as the Python's RuntimeError does. Config values: kiln-config
//! (modules/kiln.rs). Stage 7 package W2.

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::kiln::Plain;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::lookahead::Move;
use kiln_motion::py;
use kiln_motion::CommandError;
use kiln_serial::log;

use crate::gcode::CResult;
use crate::load;
use crate::printer::Host;
use crate::pyval::{PyExc, PyVal};
use crate::webhooks::request::{dict_get_str, py_float};

/// CONFINED: the commands whose moves are limited when sent by hand
const CONFINED: [&str; 5] = ["G0", "G1", "G2", "G3", "TESTZ"];
const EPS: f64 = 1e-6;
/// BOX_COLUMN_SLACK: mm behind y_max where the purge box column starts for
/// xy_allowed (more than homing's overshoot, well short of the box)
const BOX_COLUMN_SLACK: f64 = 1.0;

/// AD5XEnvelope's state (Host.pkg_w2.envelope)
pub struct Envelope {
    /// x_min, x_max, y_min, y_max as configured
    want: [f64; 4],
    margin: f64,
    /// `enable` in the config
    configured: bool,
    pub enabled: bool,
    /// why the hooks aren't in ("" when they are)
    problem: String,
    /// self.kin is not None: installed (machine and bx valid)
    installed: bool,
    /// machine_min, machine_max (the kinematics' range)
    machine: ([f64; 3], [f64; 3]),
    /// self.box: ((x_lo, x_hi), (y_lo, y_hi))
    bx: [[f64; 2]; 2],
    /// hand_lines: greenlet -> (command name, toolhead Z when the line
    /// started) while a hand-sent line runs
    hand: Vec<(kiln_reactor::Gid, String, f64)>,
    /// probe_start_pos: the probe's PROBE count at connect (a PROBE
    /// replaces last_probe_position; the Python compares identities)
    probe_start: Option<u64>,
    /// mesh_relative: [bed_mesh] zero_reference_position set (the mesh's
    /// points don't count)
    mesh_relative: bool,
}

#[optimize(size)]
fn value<'a>(o: &'a Plain, key: &str) -> &'a kiln_config::PyVal {
    &o.values.iter().find(|(k, _)| k == key).expect("ad5x_envelope: kiln-config's value").1
}

#[optimize(size)]
fn fv(v: &kiln_config::PyVal) -> f64 {
    match v {
        kiln_config::PyVal::Float(v) => *v,
        v => panic!("ad5x_envelope: {v:?} is not a float"),
    }
}

// ad5x_envelope.load_config (AD5XEnvelope.__init__)
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("ad5x_envelope").load_config.unwrap())(p, config)?;
    let e = {
        let pl = o.downcast_ref::<Plain>().expect("ad5x_envelope: kiln-config's Plain");
        let f = |k: &str| fv(value(pl, k));
        Envelope {
            want: [f("x_min"), f("x_max"), f("y_min"), f("y_max")],
            margin: f("z_floor_margin"),
            configured: matches!(value(pl, "enable"), kiln_config::PyVal::Bool(true)),
            enabled: false,
            problem: String::new(),
            installed: false,
            machine: ([0.; 3], [0.; 3]),
            bx: [[0.; 2]; 2],
            hand: Vec::new(),
            probe_start: None,
            mesh_relative: false,
        }
    };
    super::modules(p).borrow_mut().x.pkg_w2.envelope = Some(e);
    load::ported(p, &["SAFE_AREA"])?;
    load::on(p, "klippy:connect", |h, _| {
        handle_connect(h);
        Ok(())
    });
    load::on(p, "klippy:ready", |h, _| {
        handle_ready(h);
        Ok(())
    });
    Ok(o)
}

#[optimize(size)]
fn env(h: &mut Host) -> &mut Envelope {
    h.pkg_w2.envelope.as_mut().expect("[ad5x_envelope]")
}

/// Python `str(list)` of floats
#[optimize(size)]
fn list_str(v: &[f64; 3]) -> String {
    format!("[{}]", v.iter().map(|x| py::repr(*x)).collect::<Vec<_>>().join(", "))
}

// AD5XEnvelope._handle_connect (with _install and _note_probe_start)
#[optimize(size)]
fn handle_connect(h: &mut Host) {
    if !env(h).configured {
        env(h).problem = "turned off ([ad5x_envelope] enable: False)".into();
        return;
    }
    let lo = h.mh.th.kin.axes_min();
    let hi = h.mh.th.kin.axes_max();
    let e = env(h);
    let w = e.want;
    let bx = [[py::max2(w[0], lo[0]), py::min2(w[1], hi[0])], [py::max2(w[2], lo[1]), py::min2(w[3], hi[1])]];
    if bx[0][0] >= bx[0][1] || bx[1][0] >= bx[1][1] {
        // _install's RuntimeError, then _uninstall (nothing was hooked)
        let msg = "the safe area is outside the config range";
        log::exception("ad5x_envelope: hooks", "RuntimeError", msg);
        e.problem = format!("can't hook into Klipper ({msg})");
        return;
    }
    // configfile's settings.bed_mesh.zero_reference_position
    let mesh_relative = {
        let st = h.printer.configfile().borrow().get_status();
        st.get("settings")
            .and_then(|s| s.get("bed_mesh"))
            .and_then(|m| m.get("zero_reference_position"))
            .is_some_and(|v| !v.is_null())
    };
    let e = env(h);
    e.mesh_relative = mesh_relative;
    e.machine = (lo, hi);
    e.bx = bx;
    e.installed = true;
    e.enabled = true;
    // _note_probe_start
    let start = h.pkg_m2.probe.as_ref().map(|p| p.probes);
    let e = env(h);
    e.probe_start = start;
    log::info(&format!(
        "ad5x_envelope: safe area X {}..{} Y {}..{}, machine {}..{}",
        py::fmt_f(bx[0][0], 3),
        py::fmt_f(bx[0][1], 3),
        py::fmt_f(bx[1][0], 3),
        py::fmt_f(bx[1][1], 3),
        list_str(&lo),
        list_str(&hi)
    ));
}

// AD5XEnvelope._handle_ready
#[optimize(size)]
fn handle_ready(h: &mut Host) {
    let e = env(h);
    if !e.configured || e.problem.is_empty() {
        return;
    }
    let msg = format!(
        "Manual-move safe area is off: {}. Jogs and console moves can reach the whole config range (the frame, the bed).",
        e.problem
    );
    log::warning(&format!("ad5x_envelope: {msg}"));
    if h.printer.has_object("configfile") {
        h.printer_runtime_warning(&msg);
    }
    let text = format!("!! {msg}");
    h.reactor.register_callback("<lambda>", move |h: &mut Host, _| h.respond_raw(&text), kiln_reactor::NOW);
}

// ---- the Z floor ----

/// Python truthiness of the status values `or` picks from
#[optimize(size)]
fn truthy(v: &PyVal) -> bool {
    match v {
        PyVal::None => false,
        PyVal::Bool(b) => *b,
        PyVal::Int(i) => *i != 0,
        PyVal::Float(f) => *f != 0.,
        PyVal::Str(s) => !s.is_empty(),
        PyVal::List(l) | PyVal::Tuple(l) => !l.is_empty(),
        PyVal::Dict(d) => !d.is_empty(),
        _ => true,
    }
}

/// `d.get(key)` of a dict status value (None for anything else)
#[optimize(size)]
fn get<'a>(d: &'a PyVal, key: &str) -> Option<&'a PyVal> {
    match d {
        PyVal::Dict(d) => dict_get_str(d, key),
        _ => None,
    }
}

/// float(v), with TypeError and ValueError as None (caught by the
/// Python); any other exception (OverflowError) is raised
#[optimize(size)]
fn float_or_none(v: &PyVal) -> Result<Option<f64>, PyExc> {
    match py_float(v) {
        Ok(f) => Ok(Some(f)),
        Err(e) if e.ty == "TypeError" || e.ty == "ValueError" => Ok(None),
        Err(e) => Err(e),
    }
}

// ad5x_envelope.usable_z: v as a float when it is a finite Z inside the
// config range
#[optimize(size)]
fn usable_z(v: Option<f64>, zmin: f64, zmax: f64) -> Option<f64> {
    let v = v?;
    if !v.is_finite() || v < zmin || v > zmax {
        return None;
    }
    Some(v)
}

// AD5XEnvelope.triggers: [(toolhead Z where the probe fired, source)]
#[optimize(size)]
fn triggers(h: &mut Host, eventtime: f64) -> Result<Vec<(f64, &'static str)>, PyExc> {
    let (zmin, zmax) = {
        let e = env(h);
        (e.machine.0[2], e.machine.1[2])
    };
    let mut out = Vec::new();
    if let Some(sv) = h.savevars.as_ref() {
        let v = sv.all.iter().find(|(k, _)| k == "ad5x_center_z").map(|(_, v)| v.clone()).unwrap_or(PyVal::None);
        if let Some(z) = usable_z(float_or_none(&v)?, zmin, zmax) {
            out.push((z, "saved_center"));
        }
    }
    if !h.has_probe() {
        return Ok(out);
    }
    let zoff = h.probe_offsets().2;
    if h.pkg_m2.mesh.is_some() && !env(h).mesh_relative {
        let st = match h.get_status("bed_mesh", eventtime) {
            Some(Ok(v)) => v,
            _ => PyVal::None,
        };
        let none = PyVal::None;
        let profiles = get(&st, "profiles").filter(|v| truthy(v)).unwrap_or(&none);
        let default = get(profiles, "default").filter(|v| truthy(v)).unwrap_or(&none);
        if let Some(PyVal::List(rows) | PyVal::Tuple(rows)) = get(default, "points").filter(|v| truthy(v)) {
            for row in rows {
                let (PyVal::List(row) | PyVal::Tuple(row)) = row else { continue };
                for p in row {
                    // usable_z(float(p) + zoff, ...)
                    let v = float_or_none(p)?.map(|f| f + zoff);
                    if let Some(z) = usable_z(v, zmin, zmax) {
                        out.push((z, "bed_mesh"));
                    }
                }
            }
        }
    }
    let (count, start) = (h.pkg_m2.probe.as_ref().map(|p| p.probes), env(h).probe_start);
    if count != start {
        let st = h.probe_status();
        if let Some(PyVal::Tuple(pos) | PyVal::List(pos)) = get(&st, "last_probe_position") {
            let v = match pos.get(2) {
                Some(z) => float_or_none(z)?.map(|f| f + zoff),
                None => None,
            };
            if let Some(z) = usable_z(v, zmin, zmax) {
                out.push((z, "probe"));
            }
        }
    }
    Ok(out)
}

// AD5XEnvelope.floor: (Z floor, source) for hand moves
#[optimize(size)]
fn floor(h: &mut Host, eventtime: f64) -> (f64, &'static str) {
    let zmin = env(h).machine.0[2];
    let found = match triggers(h, eventtime) {
        Ok(f) => f,
        Err(e) => {
            log::exception("ad5x_envelope: Z floor", e.ty, &e.msg);
            Vec::new()
        }
    };
    // min(found, key=...): the first lowest
    let Some(&(mut low, mut source)) = found.first() else {
        return (zmin, "position_min");
    };
    for &(v, s) in &found[1..] {
        if v < low {
            low = v;
            source = s;
        }
    }
    (py::max2(zmin, low - env(h).margin), source)
}

// ---- the hooks ----

/// AD5XEnvelope._handle_script, under the G-code mutex the caller holds:
/// each line run on its own, a jog command's greenlet marked while it
/// runs; stops at the first error. Without the module (or turned off) the
/// endpoint's gcode.run_script body.
#[optimize(size)]
pub fn run_script(h: &mut Host, script: &str) -> CResult {
    if !h.pkg_w2.envelope.as_ref().is_some_and(|e| e.enabled) {
        return h.run_script_from_command(script);
    }
    let key = h.reactor.current();
    for line in script.split('\n') {
        let name = kiln_motion::gcode::parse_line(line).command;
        if CONFINED.contains(&name.as_str()) {
            // (name, toolhead.get_position()[2])
            let z = h.mh.th.commanded_pos[2];
            let hand = &mut env(h).hand;
            match hand.iter_mut().find(|(g, _, _)| *g == key) {
                Some(e) => (e.1, e.2) = (name, z),
                None => hand.push((key, name, z)),
            }
        }
        let r = h.run_script_from_command(line);
        env(h).hand.retain(|(g, _, _)| *g != key);
        r?;
    }
    Ok(())
}

/// AD5XEnvelope._check_move after the kinematics' own check (the
/// toolhead's check_move_extra)
#[optimize(size)]
pub fn check_move(h: &mut Host, mv: &Move) -> Result<(), CommandError> {
    let Some(e) = h.pkg_w2.envelope.as_ref() else { return Ok(()) };
    if !e.enabled || e.hand.is_empty() {
        return Ok(());
    }
    let cur = h.reactor.current();
    let Some(&(_, _, start_z)) = h.pkg_w2.envelope.as_ref().unwrap().hand.iter().find(|(g, _, _)| *g == cur) else {
        return Ok(());
    };
    check_hand_move(h, mv, start_z)
}

// ad5x_envelope.out_of: how far v is outside lo..hi (0 inside)
#[optimize(size)]
fn out_of(v: f64, lo: f64, hi: f64) -> f64 {
    if v < lo {
        lo - v
    } else if v > hi {
        v - hi
    } else {
        0.
    }
}

// ad5x_envelope.xy_allowed: only the axes the move changes are checked,
// each ends inside or closer; in the purge box column (Y more than
// BOX_COLUMN_SLACK past y_max) a move that changes X must bring Y closer
// too (issue #132)
#[optimize(size)]
pub fn xy_allowed(start: &[f64], end: &[f64], bx: &[[f64; 2]; 2]) -> bool {
    let before = [out_of(start[0], bx[0][0], bx[0][1]), out_of(start[1], bx[1][0], bx[1][1])];
    let after = [out_of(end[0], bx[0][0], bx[0][1]), out_of(end[1], bx[1][0], bx[1][1])];
    let moved = [(end[0] - start[0]).abs() > EPS, (end[1] - start[1]).abs() > EPS];
    for i in 0..2 {
        if moved[i] && after[i] > EPS && !(after[i] < before[i] - EPS) {
            return false;
        }
    }
    if moved[0] && start[1] > bx[1][1] + BOX_COLUMN_SLACK {
        return moved[1] && after[1] < before[1] - EPS;
    }
    true
}

/// AD5XEnvelope._num: "%.3f" without trailing zeros and point
#[optimize(size)]
fn num(v: f64) -> String {
    py::fmt_f(v, 3).trim_end_matches('0').trim_end_matches('.').to_string()
}

// AD5XEnvelope.check_hand_move (start_z: the toolhead Z when the
// hand-sent line started)
#[optimize(size)]
fn check_hand_move(h: &mut Host, mv: &Move, start_z: f64) -> Result<(), CommandError> {
    let (sp, ep, d) = (&mv.start_pos, &mv.end_pos, &mv.axes_d);
    let mut z_floor = None;
    if d[2] < 0. {
        let t = h.monotonic();
        z_floor = Some(floor(h, t).0);
    }
    let bx = env(h).bx;
    let xy_ok = (d[0] == 0. && d[1] == 0.) || xy_allowed(sp, ep, &bx);
    let z_ok = z_floor.is_none_or(|f| ep[2] >= f - EPS || ep[2] >= start_z - EPS);
    if xy_ok && z_ok {
        return Ok(());
    }
    let z_floor = match z_floor {
        Some(f) => f,
        None => {
            let t = h.monotonic();
            floor(h, t).0
        }
    };
    Err(mv.move_error(&format!(
        "Move out of range (safe area X{}-{} Y{}-{} Z>={}; SAFE_AREA)",
        num(bx[0][0]),
        num(bx[0][1]),
        num(bx[1][0]),
        num(bx[1][1]),
        py::fmt_f(z_floor, 2)
    )))
}

/// AD5XEnvelope._kin_status's axis_minimum/axis_maximum, or None for the
/// kinematics' own (not installed, or turned off)
#[optimize(size)]
pub fn kin_axes(h: &mut Host, eventtime: f64) -> Option<([f64; 3], [f64; 3])> {
    let e = h.pkg_w2.envelope.as_ref()?;
    if !e.installed || !e.enabled {
        return None;
    }
    let (bx, zmax) = (e.bx, e.machine.1[2]);
    let z_floor = floor(h, eventtime).0;
    Some(([bx[0][0], bx[1][0], z_floor], [bx[0][1], bx[1][1], zmax]))
}

// ---- command and status ----

#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    h.pkg_w2.envelope.as_ref()?;
    match name {
        "SAFE_AREA" => Some(cmd_safe_area(h, gcmd)),
        _ => None,
    }
}

// AD5XEnvelope.cmd_SAFE_AREA
#[optimize(size)]
fn cmd_safe_area(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let c01 = Check { minval: Some(Num::I(0)), maxval: Some(Num::I(1)), ..Check::NONE };
    let enable = gcmd.get_int("ENABLE", Some(None), c01)?;
    if let Some(en) = enable {
        let e = env(h);
        if en != 0 && !e.installed {
            return Err(gcmd.error(format!("SAFE_AREA: not available: {}", e.problem)));
        }
        e.enabled = en != 0 && e.installed;
    }
    let msg = describe(h);
    h.respond_info(&msg, true);
    Ok(())
}

// AD5XEnvelope.describe
#[optimize(size)]
fn describe(h: &mut Host) -> String {
    let e = env(h);
    if !e.installed {
        return format!("SAFE_AREA: off, {}", e.problem);
    }
    let (lo, hi) = e.machine;
    let machine = format!("X {} to {}, Y {} to {}, Z {} to {}", num(lo[0]), num(hi[0]), num(lo[1]), num(hi[1]), num(lo[2]), num(hi[2]));
    if !e.enabled {
        return format!(
            "SAFE_AREA: off until Klipper restarts (SAFE_AREA ENABLE=1 turns it on). Jogs and console moves can reach the whole machine range: {machine}."
        );
    }
    let (bx, margin) = (e.bx, e.margin);
    let t = h.monotonic();
    let (z_floor, source) = floor(h, t);
    let why = match source {
        "saved_center" => Some("the bed centre saved with the default mesh"),
        "bed_mesh" => Some("the default bed mesh"),
        "probe" => Some("the last PROBE"),
        _ => None,
    };
    let zline = match why {
        None => format!("Z down to {} ([stepper_z] position_min: no probe result known yet)", py::fmt_f(z_floor, 2)),
        Some(why) => format!(
            "Z down to {} (the lowest probe trigger, from {why}, minus {} mm)",
            py::fmt_f(z_floor, 2),
            py::fmt_f(margin, 2)
        ),
    };
    format!(
        "SAFE_AREA: on. Jogs and console moves (G0-G3, TESTZ) stay in X {} to {}, Y {} to {}, {zline}. Macros, print files, homing and probing use the machine range: {machine}. SAFE_AREA ENABLE=0 turns it off until Klipper restarts.",
        num(bx[0][0]),
        num(bx[0][1]),
        num(bx[1][0]),
        num(bx[1][1])
    )
}

// AD5XEnvelope.get_status
#[optimize(size)]
pub fn get_status(h: &mut Host, eventtime: f64) -> Option<PyVal> {
    let e = h.pkg_w2.envelope.as_ref()?;
    let enabled = e.enabled;
    let f = PyVal::Float;
    let list = |v: &[f64; 3]| PyVal::List(v.iter().map(|x| PyVal::Float(*x)).collect());
    let (bx, z_floor, source, mmin, mmax) = if e.installed {
        let (bx, machine) = (e.bx, e.machine);
        let (zf, src) = floor(h, eventtime);
        (
            [[f(bx[0][0]), f(bx[0][1])], [f(bx[1][0]), f(bx[1][1])]],
            f(zf),
            PyVal::str(src),
            list(&machine.0),
            list(&machine.1),
        )
    } else {
        let n = || PyVal::None;
        ([[n(), n()], [n(), n()]], n(), n(), n(), n())
    };
    let [[x_min, x_max], [y_min, y_max]] = bx;
    Some(PyVal::dict(vec![
        ("enabled", PyVal::Bool(enabled)),
        ("x_min", x_min),
        ("x_max", x_max),
        ("y_min", y_min),
        ("y_max", y_max),
        ("z_floor", z_floor),
        ("z_floor_source", source),
        ("machine_minimum", mmin),
        ("machine_maximum", mmax),
    ]))
}

#[cfg(test)]
mod tests {
    use super::*;

    // AD5XEnvelope.triggers' float(): TypeError and ValueError leave the
    // value out, OverflowError (an int beyond the f64 range) goes up to
    // floor()'s logged fallback; kiln-host's SAVE_VARIABLE can't store
    // such an int (literal_eval stops at i128), so only here
    #[test]
    #[optimize(size)]
    fn floor_overflow_as_python() {
        assert_eq!(float_or_none(&PyVal::Int(-5)).unwrap(), Some(-5.0));
        assert_eq!(float_or_none(&PyVal::Bool(true)).unwrap(), Some(1.0));
        assert_eq!(float_or_none(&PyVal::Str("-3.5".into())).unwrap(), Some(-3.5));
        assert_eq!(float_or_none(&PyVal::Str("abc".into())).unwrap(), None);
        assert_eq!(float_or_none(&PyVal::None).unwrap(), None);
        assert_eq!(float_or_none(&PyVal::List(vec![PyVal::Int(1)])).unwrap(), None);
        let big = PyVal::BigInt(format!("1{}", "0".repeat(400)));
        let e = float_or_none(&big).unwrap_err();
        assert_eq!(e.ty, "OverflowError");
        assert_eq!(float_or_none(&PyVal::BigInt(format!("1{}", "0".repeat(40)))).unwrap(), Some(1e40));
    }

    // test_ad5x_envelope.py "xy_allowed: inside, closer, further, sideways"
    #[test]
    #[optimize(size)]
    fn xy_allowed_as_python() {
        let bx = [[0., 220.], [0., 220.]];
        assert!(xy_allowed(&[300., 300.], &[220., 220.], &bx));
        assert!(xy_allowed(&[52.5, 231.], &[52.5, 225.], &bx));
        assert!(!xy_allowed(&[52.5, 231.], &[100., 231.], &bx));
        assert!(!xy_allowed(&[52.5, 225.], &[52.5, 226.], &bx));
        assert!(xy_allowed(&[-2., -7.7], &[-2., -5.], &bx));
        // the cut spot: a diagonal with X further out
        assert!(!xy_allowed(&[-2., -7.7], &[-2.5, 0.], &bx));
        // within EPS of the edge
        assert!(xy_allowed(&[110., 110.], &[220.0000005, 110.], &bx));
        assert!(!xy_allowed(&[110., 110.], &[220.01, 110.], &bx));
        // "xy_allowed: an axis the move leaves alone is not checked (#132)"
        assert!(xy_allowed(&[220.037, 170.], &[220.037, 100.], &bx));
        assert!(xy_allowed(&[100., 220.05], &[150., 220.05], &bx));
        assert!(xy_allowed(&[-2., 100.], &[-2., 50.], &bx));
        assert!(!xy_allowed(&[220.037, 170.], &[220.04, 100.], &bx));
        assert!(!xy_allowed(&[52.5, 222.], &[60., 222.], &bx));
        assert!(xy_allowed(&[52.5, 231.], &[100., 200.], &bx));
        // the column's edge: Y exactly 1 mm past y_max is not in it
        assert!(xy_allowed(&[52.5, 221.], &[60., 221.], &bx));
        assert!(!xy_allowed(&[52.5, 221.0001], &[60., 221.0001], &bx));
        // in the column X and Y with Y going further out
        assert!(!xy_allowed(&[52.5, 225.], &[60., 226.], &bx));
        // an X move under EPS counts as not moved
        assert!(xy_allowed(&[220.037, 170.], &[220.0370005, 100.], &bx));
    }

    // AD5XEnvelope._num ('%.3f' % v).rstrip('0').rstrip('.')
    #[test]
    #[optimize(size)]
    fn num_as_python() {
        assert_eq!(num(220.), "220");
        assert_eq!(num(0.), "0");
        assert_eq!(num(-0.), "-0");
        assert_eq!(num(2.5), "2.5");
        assert_eq!(num(-1.25), "-1.25");
        assert_eq!(num(0.0004), "0");
        assert_eq!(num(100.1236), "100.124");
    }

    // test_ad5x_envelope.py "command_name: N line number, comment, case"
    #[test]
    #[optimize(size)]
    fn command_name_as_python() {
        let c = |l: &str| kiln_motion::gcode::parse_line(l).command;
        assert_eq!(c("n5 g1 x10 ; c"), "G1");
        assert_eq!(c("TESTZ Z=-.1"), "TESTZ");
        assert_eq!(c("SET_KINEMATIC_POSITION Z=1"), "SET_KINEMATIC_POSITION");
        assert_eq!(c("  "), "");
    }
}
