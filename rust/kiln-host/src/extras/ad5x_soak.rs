//! Kiln's klipper/extras/ad5x_soak.py (v1.0.1-next c783e3df, v1.1.0's
//! f487349e since stage 8 S0): the bed
//! heat soak. BED_SOAK_CALIBRATE (probe Z over time after heating, the
//! settle time saved per bed temperature), BED_SOAK_START / BED_SOAK_WAIT
//! (PRINT_START's soak: time mode or probe mode), BED_SOAK_ENABLE,
//! _PRINT_START_HEAT, the ad5x_soak/abort endpoint, the cancel flag the
//! wrapped pause_resume/cancel endpoint sets (webhooks_ep.rs calls
//! `cancel_wrapper`) and printer.ad5x_soak. Stage 7 package R; Kiln's
//! bugs are kept (D7). The config reads are kiln-config's shape.

use kiln_config::configfile::ConfigWrapper;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::py;
use kiln_serial::log;

use crate::gcode::{cerr, internal, CResult};
use crate::load;
use crate::printer::Host;
use crate::pyval::{self, PyVal};
use crate::webhooks::request::{dict_get_str, py_float};

const VARIABLE: &str = "ad5x_bed_soak";
const ON_VARIABLE: &str = "ad5x_bed_soak_on";
const CENTRE: (f64, f64) = (107.5, 107.5);
// Centre first, then 30 mm in from each corner (bed 0-215 x 0-215)
const POINTS5: [(f64, f64); 5] = [CENTRE, (30., 30.), (185., 30.), (185., 185.), (30., 185.)];
/// C: a bed this close to the target at the start needs none
const HOT: f64 = 5.;

pub const COMMANDS: [&str; 5] = ["BED_SOAK_CALIBRATE", "BED_SOAK_START", "BED_SOAK_ENABLE", "BED_SOAK_WAIT", "_PRINT_START_HEAT"];

/// ad5x_soak.BedSoak (Host.pkg_r.soak)
pub struct BedSoak {
    /// {"80": {...}, ...}: a dict of str keys, as Python's
    pub calibration: Vec<(String, PyVal)>,
    pub running: bool,
    /// [[t, z centre, z corners...], ...]
    pub last: Vec<Vec<f64>>,
    pub soak: f64,
    pub until: f64,
    pub mode: String,
    pub points: i128,
    pub enabled: bool,
    pub abort: bool,
    /// cancel_watch.active: a cancel waits (the status' cancel is false
    /// while a calibration runs)
    pub cancel: bool,
    /// _hook_cancel found pause_resume/cancel and wrapped it
    pub hooked: bool,
}

// ---- the pure functions (module level in the Python) ----

/// smooth(readings): each reading averaged with its neighbours
#[optimize(size)]
pub fn smooth(readings: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut out = Vec::with_capacity(readings.len());
    for i in 0..readings.len() {
        let lo = i.saturating_sub(1);
        let hi = (i + 2).min(readings.len());
        let near: Vec<f64> = readings[lo..hi].iter().map(|r| r.1).collect();
        out.push((readings[i].0, py::sum(&near) / near.len() as f64));
    }
    out
}

/// settle_time(readings, stable)
#[optimize(size)]
pub fn settle_time(readings: &[(f64, f64)], stable: f64) -> f64 {
    if readings.is_empty() {
        return 0.;
    }
    let sm = smooth(readings);
    let tail: Vec<f64> = readings[readings.len().saturating_sub(4)..].iter().map(|r| r.1).collect();
    let fin = py::sum(&tail) / tail.len() as f64;
    let mut settle = sm[sm.len() - 1].0;
    for &(t, z) in sm.iter().rev() {
        if (z - fin).abs() > stable {
            break;
        }
        settle = t;
    }
    settle
}

/// is_stable(readings, stable, window)
#[optimize(size)]
pub fn is_stable(readings: &[(f64, f64)], stable: f64, window: f64) -> bool {
    if readings.is_empty() || readings[readings.len() - 1].0 - readings[0].0 < window {
        return false;
    }
    let end = readings[readings.len() - 1].0;
    let zs: Vec<f64> = smooth(readings).into_iter().filter(|(t, _)| *t >= end - window).map(|(_, z)| z).collect();
    zs.len() >= 4 && py::max_of(&zs) - py::min_of(&zs) <= stable
}

/// _finite(v): v as a finite float, else None (float()'s TypeError and
/// ValueError are None; its OverflowError is raised: Err, the text)
#[optimize(size)]
fn finite(v: &PyVal) -> Result<Option<f64>, String> {
    match py_float(v) {
        Ok(f) => Ok(f.is_finite().then_some(f)),
        Err(e) if e.ty == "TypeError" || e.ty == "ValueError" => Ok(None),
        Err(e) => Err(e.text()),
    }
}

/// soak_seconds(bed, start, calibration, per_degree, max_s) (Kiln
/// f487349e: an entry without a usable settle time is not calibrated);
/// Err is a Python exception's text
#[optimize(size)]
pub fn soak_seconds(bed: f64, start: f64, calibration: &[(String, PyVal)], per_degree: f64, max_s: f64) -> Result<(f64, String), String> {
    let rise = bed - start;
    if rise <= HOT {
        return Ok((0., "bed already hot".into()));
    }
    let mut near: Option<(f64, f64, f64)> = None;
    let mut unreadable: Vec<&str> = Vec::new();
    for (key, cal) in calibration {
        let Some(t) = finite(&PyVal::Str(key.clone()))? else { continue };
        let (settle, frm) = match cal {
            PyVal::Dict(items) => {
                let none = PyVal::None;
                let settle = finite(dict_get_str(items, "settle").unwrap_or(&none))?;
                let frm = match dict_get_str(items, "from") {
                    Some(v) => finite(v)?,
                    None => Some(20.),
                };
                (settle, frm)
            }
            _ => (None, None),
        };
        let (Some(settle), Some(frm)) = (settle, frm) else {
            // not calibrated at this temperature
            unreadable.push(key);
            continue;
        };
        if settle < 0. {
            unreadable.push(key);
            continue;
        }
        if near.is_none() || (t - bed).abs() < (near.unwrap().0 - bed).abs() {
            near = Some((t, settle, frm));
        }
    }
    if let Some((t, settle, frm)) = near {
        let cal_rise = py::max2(t - frm, 1.);
        let s = if bed > t {
            // Hotter: scaled up by the bigger rise, never less than measured
            settle * py::min2(py::max2(rise / cal_rise, 1.), 2.)
        } else {
            // Not hotter: at most the measured time, less for a smaller rise
            settle * py::min2(rise / cal_rise, 1.)
        };
        return Ok((py::min2(s, max_s), format!("calibrated at {} C", kiln_py::fmt_d_float(t).map_err(String::from)?)));
    }
    let mut why = format!("{} s per degree", py::fmt_f(per_degree, 0));
    if !unreadable.is_empty() {
        kiln_py::sort(&mut unreadable);
        why.push_str(&format!("; calibration at {} C has no settle time, BED_SOAK_CALIBRATE again", unreadable.join(", ")));
    }
    Ok((py::min2(rise * per_degree, max_s), why))
}

/// Python float divmod(x, y) (floatobject.c float_divmod): (x // y, x % y)
#[optimize(size)]
pub fn py_divmod(vx: f64, wx: f64) -> (f64, f64) {
    let mut m = vx % wx;
    let mut div = (vx - m) / wx;
    if m != 0. {
        if (wx < 0.) != (m < 0.) {
            m += wx;
            div -= 1.;
        }
    } else {
        m = 0f64.copysign(wx);
    }
    let floordiv = if div != 0. {
        let mut f = div.floor();
        if div - f > 0.5 {
            f += 1.;
        }
        f
    } else {
        0f64.copysign(vx / wx)
    };
    (floordiv, m)
}

/// "%d:%02d" % (left // 60, left % 60)
#[optimize(size)]
fn mm_ss(left: f64) -> Result<String, String> {
    let (d, m) = py_divmod(left, 60.);
    let m = kiln_py::fmt_d_float(m)?;
    let m = if let Some(r) = m.strip_prefix('-') { format!("-{r:0>2}") } else { format!("{m:0>2}") };
    Ok(format!("{}:{m}", kiln_py::fmt_d_float(d)?))
}

/// "%+.Nf"
#[optimize(size)]
fn fmt_plus(x: f64, prec: usize) -> String {
    let s = py::fmt_f(x, prec);
    if s.starts_with('-') { s } else { format!("+{s}") }
}

/// round(x) of a float: an int, half to even (an int is kept)
#[optimize(size)]
fn round_int(x: f64) -> PyVal {
    PyVal::Int(x.round_ties_even() as i128)
}

// ---- load ----

// ad5x_soak.load_config (BedSoak.__init__): the shape registers the
// endpoint and the commands
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("ad5x_soak").load_config.unwrap())(p, config)?;
    super::modules(p).borrow_mut().x.pkg_r.soak = Some(BedSoak {
        calibration: Vec::new(),
        running: false,
        last: Vec::new(),
        soak: 0.,
        until: 0.,
        mode: "time".into(),
        points: 1,
        enabled: true,
        abort: false,
        cancel: false,
        hooked: false,
    });
    load::on(p, "klippy:connect", |h, _| {
        handle_connect(h);
        Ok(())
    });
    load::ported(p, &COMMANDS)?;
    Ok(o)
}

#[optimize(size)]
fn sk(h: &mut Host) -> &mut BedSoak {
    h.pkg_r.soak.as_mut().expect("[ad5x_soak]")
}

// BedSoak._connect
#[optimize(size)]
fn handle_connect(h: &mut Host) {
    load_vars(h);
    hook_cancel(h);
}

// BedSoak._load
#[optimize(size)]
fn load_vars(h: &mut Host) {
    let get = |h: &Host, n: &str| h.savevars.as_ref().and_then(|s| s.all.iter().find(|(k, _)| k == n).map(|(_, v)| v.clone()));
    let v = get(h, VARIABLE);
    let on = get(h, ON_VARIABLE);
    let s = sk(h);
    if let Some(PyVal::Dict(items)) = v {
        // {str(k): c for k, c in v.items() if isinstance(c, dict)}
        let mut cal: Vec<(String, PyVal)> = Vec::new();
        for (k, c) in items {
            if !matches!(c, PyVal::Dict(_)) {
                continue;
            }
            let k = pyval::str_of(&k);
            match cal.iter_mut().find(|(n, _)| *n == k) {
                Some(e) => e.1 = c,
                None => cal.push((k, c)),
            }
        }
        s.calibration = cal;
    }
    // on in (0, 1) and not isinstance(on, float)
    match on {
        Some(PyVal::Bool(b)) => s.enabled = b,
        Some(PyVal::Int(i)) if i == 0 || i == 1 => s.enabled = i == 1,
        _ => {}
    }
}

// BedSoak._hook_cancel: webhooks' pause_resume/cancel wrapped
#[optimize(size)]
fn hook_cancel(h: &mut Host) {
    let has = h.printer.webhooks.list.iter().any(|(p, _)| p == "pause_resume/cancel");
    if !has {
        log::info("ad5x_soak: no pause_resume/cancel endpoint; a cancel waits for the print start to end");
        return;
    }
    sk(h).hooked = true;
}

/// The wrapped pause_resume/cancel (`cancel` in _hook_cancel): the flag
/// set while the original handler runs (it waits for the G-code mutex)
#[optimize(size)]
pub fn cancel_wrapper<T>(h: &mut Host, orig: impl FnOnce(&mut Host) -> T) -> T {
    if !h.pkg_r.soak.as_ref().is_some_and(|s| s.hooked) {
        return orig(h);
    }
    sk(h).cancel = true;
    let r = orig(h);
    sk(h).cancel = false;
    r
}

// BedSoak._handle_abort (ad5x_soak/abort)
#[optimize(size)]
pub fn handle_abort(h: &mut Host) -> PyVal {
    let s = sk(h);
    if s.running {
        s.abort = true;
    }
    PyVal::dict(vec![("running", PyVal::Bool(s.running))])
}

// ---- helpers ----

// BedSoak._save
#[optimize(size)]
fn save(h: &mut Host) -> CResult {
    if h.savevars.is_none() {
        return Ok(());
    }
    let cal = cal_pyval(&sk(h).calibration);
    h.run_script_from_command(&format!("SAVE_VARIABLE VARIABLE={VARIABLE} VALUE=\"{}\"", pyval::repr(&cal)))
}

#[optimize(size)]
fn cal_pyval(c: &[(String, PyVal)]) -> PyVal {
    PyVal::Dict(c.iter().map(|(k, v)| (PyVal::str(k), v.clone())).collect())
}

// BedSoak._status
#[optimize(size)]
fn status_line(h: &mut Host, msg: &str) -> CResult {
    h.run_script_from_command(&format!("_PRINT_STATUS MSG=\"{msg}\""))
}

// BedSoak._check_cancel
#[optimize(size)]
fn check_cancel(h: &mut Host) -> CResult {
    let s = sk(h);
    if s.running {
        // Stop or a waiting cancel: a calibration ends with its own words
        if s.abort || s.cancel {
            return Err(cerr("Bed soak calibration stopped"));
        }
        return Ok(());
    }
    if s.cancel {
        return Err(cerr("Print start cancelled"));
    }
    Ok(())
}

// BedSoak._sleep
#[optimize(size)]
fn sleep(h: &mut Host, seconds: f64, start: bool) -> CResult {
    let end = h.monotonic() + seconds;
    while !h.is_shutdown() {
        if start || sk(h).running {
            check_cancel(h)?;
        }
        let now = h.monotonic();
        if now >= end {
            return Ok(());
        }
        h.pause(py::min2(end, now + 1.));
    }
    Err(cerr("Shutdown during the bed soak"))
}

/// A float of an object's status (get_status(eventtime)[key])
#[optimize(size)]
fn status_f(h: &mut Host, obj: &str, key: &str) -> Result<f64, kiln_motion::CommandError> {
    let t = h.monotonic();
    match h.get_status(obj, t) {
        Some(Ok(PyVal::Dict(d))) => match dict_get_str(&d, key) {
            Some(v) => py_float(v).map_err(|e| internal(e.text())),
            None => Err(internal(format!("KeyError: '{key}'"))),
        },
        Some(Err(e)) => Err(internal(e)),
        _ => Err(internal(format!("kiln-host: the status of {obj} is not ported"))),
    }
}

// BedSoak._temp
#[optimize(size)]
fn temp(h: &mut Host, name: &str) -> Result<f64, kiln_motion::CommandError> {
    status_f(h, name, "temperature")
}

// BedSoak._probe_at
#[optimize(size)]
fn probe_at(h: &mut Host, xy: (f64, f64)) -> Result<f64, kiln_motion::CommandError> {
    h.run_script_from_command(&format!(
        "G90\nG1 Z5 F800\nG1 X{} Y{} F30000\nWEIGHT_TARE\nPROBE\nG1 Z5 F800",
        py::fmt_f(xy.0, 1),
        py::fmt_f(xy.1, 1)
    ))?;
    let st = h.probe_status();
    let PyVal::Dict(d) = st else { unreachable!() };
    match dict_get_str(&d, "last_probe_position") {
        Some(PyVal::Tuple(v) | PyVal::List(v)) => py_float(&v[2]).map_err(|e| internal(e.text())),
        _ => Err(internal("kiln-host: probe's last_probe_position")),
    }
}

// BedSoak._probe_points
#[optimize(size)]
fn probe_points(h: &mut Host, n: i128) -> Result<Vec<f64>, kiln_motion::CommandError> {
    let pts: &[(f64, f64)] = if n == 5 { &POINTS5 } else { &POINTS5[..1] };
    let mut out = Vec::with_capacity(pts.len());
    for &xy in pts {
        out.push(probe_at(h, xy)?);
    }
    Ok(out)
}

#[optimize(size)]
fn pyerr(e: String) -> kiln_motion::CommandError {
    internal(e)
}

/// time.strftime(fmt) of now (a replay: live_replay.py's FixedTime,
/// gmtime(0): 1970-01-01)
#[optimize(size)]
pub fn strftime_now(date_only: bool) -> String {
    match crate::live::replay::wall_time() {
        Some(t) => strftime_tm(t, date_only, true).unwrap_or_default(),
        None => strftime_local(wall_now(), date_only).unwrap_or_default(),
    }
}

/// The replay's fixed date (FixedTime: gmtime(0), whatever the argument)
#[optimize(size)]
pub fn strftime_fixed(date_only: bool) -> String {
    strftime_tm(crate::live::replay::wall_time().unwrap_or(0.), date_only, true).unwrap_or_default()
}

/// time.time()
#[optimize(size)]
pub fn wall_now() -> f64 {
    let d = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default();
    // _PyTime_AsSecondsDouble: whole seconds exact, else ns / 1e9
    let ns = d.as_nanos() as i64;
    if ns % 1_000_000_000 == 0 { (ns / 1_000_000_000) as f64 } else { ns as f64 / 1e9 }
}

/// time.strftime("%Y-%m-%d[ %H:%M]", time.localtime(t)); Err: the
/// ValueError / OverflowError text
#[optimize(size)]
pub fn strftime_local(t: f64, date_only: bool) -> Result<String, String> {
    strftime_tm(t, date_only, false)
}

#[optimize(size)]
fn strftime_tm(t: f64, date_only: bool, utc: bool) -> Result<String, String> {
    if t.is_nan() {
        return Err("ValueError: Invalid value NaN (not a number)".into());
    }
    // _PyTime_ObjectToTime_t with ROUND_FLOOR
    let f = t.floor();
    if !(f >= libc::time_t::MIN as f64 && f < -(libc::time_t::MIN as f64)) {
        return Err("OverflowError: timestamp out of range for platform time_t".into());
    }
    let tt = f as libc::time_t;
    let mut tm: libc::tm = unsafe { std::mem::zeroed() };
    let r = if utc { unsafe { libc::gmtime_r(&tt, &mut tm) } } else { unsafe { libc::localtime_r(&tt, &mut tm) } };
    if r.is_null() {
        return Err("OSError: [Errno 75] Value too large for defined data type".into());
    }
    let d = format!("{:04}-{:02}-{:02}", tm.tm_year as i64 + 1900, tm.tm_mon + 1, tm.tm_mday);
    Ok(if date_only { d } else { format!("{d} {:02}:{:02}", tm.tm_hour, tm.tm_min) })
}

// ---- commands ----

#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    h.pkg_r.soak.as_ref()?;
    Some(match name {
        "BED_SOAK_CALIBRATE" => cmd_calibrate(h, gcmd),
        "BED_SOAK_START" => cmd_start(h, gcmd),
        "BED_SOAK_ENABLE" => cmd_enable(h, gcmd),
        "BED_SOAK_WAIT" => cmd_wait(h, gcmd),
        "_PRINT_START_HEAT" => cmd_print_start_heat(h, gcmd),
        _ => return None,
    })
}

#[optimize(size)]
fn fnum(v: f64) -> Check {
    Check { minval: Some(Num::F(v)), ..Check::NONE }
}

// The refusals of BedSoak.cmd_BED_SOAK_CALIBRATE
#[optimize(size)]
fn calibration_preflight(printing: bool, clean: bool, nozzle: f64, has_helper: bool) -> CResult {
    if printing {
        return Err(cerr("BED_SOAK_CALIBRATE: not during a print"));
    }
    if clean && nozzle <= 0. {
        return Err(cerr("BED_SOAK_CALIBRATE: NOZZLE=0 needs CLEAN=0 and an already clean nozzle"));
    }
    if clean && !has_helper {
        return Err(cerr("BED_SOAK_CALIBRATE: _PREPARE_NOZZLE is missing; update ad5x.cfg, or use CLEAN=0 with an already clean nozzle"));
    }
    Ok(())
}

// BedSoak.cmd_BED_SOAK_CALIBRATE
#[optimize(size)]
fn cmd_calibrate(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let now = h.monotonic();
    let printing = match h.get_status("print_stats", now) {
        Some(Ok(PyVal::Dict(state))) => matches!(dict_get_str(&state, "state"),
            Some(PyVal::Str(s)) if s == "printing" || s == "paused"),
        _ => false,
    };
    // Refuse before parsing or touching any heater, as Python klippy.
    calibration_preflight(printing, false, 0., false)?;
    let bed = gcmd.get_float("BED", None, Check { minval: Some(Num::F(40.)), maxval: Some(Num::F(110.)), ..Check::NONE })?.unwrap();
    let clean = gcmd.get_int("CLEAN", Some(Some(1)), Check { minval: Some(Num::I(0)), maxval: Some(Num::I(1)), ..Check::NONE })?.unwrap() != 0;
    let npts = gcmd.get_int("POINTS", Some(Some(5)), Check::NONE)?.unwrap();
    if npts != 1 && npts != 5 {
        return Err(cerr("POINTS is 1 or 5"));
    }
    let nozzle = gcmd.get_float("NOZZLE", Some(Some(140.)), Check { minval: Some(Num::F(0.)), maxval: Some(Num::F(200.)), ..Check::NONE })?.unwrap();
    calibration_preflight(false, clean, nozzle, h.printer.has_object("gcode_macro _PREPARE_NOZZLE"))?;
    let nozzle_soak = gcmd.get_float("NOZZLE_SOAK", Some(Some(300.)), fnum(0.))?.unwrap();
    let interval = gcmd.get_float("INTERVAL", Some(Some(if npts == 5 { 60. } else { 30. })), fnum(10.))?.unwrap();
    let stable = gcmd.get_float("STABLE", Some(Some(0.02)), Check::above(0.))?.unwrap();
    let window = gcmd.get_float("WINDOW", Some(Some(240.)), fnum(interval))?.unwrap();
    let max_s = gcmd.get_float("MAX", Some(Some(1500.)), fnum(window))?.unwrap();
    let mut start = temp(h, "heater_bed")?;
    if start > 40. && gcmd.get_int("FORCE", Some(Some(0)), Check::NONE)?.unwrap() == 0 {
        return Err(cerr(format!(
            "The bed is at {} C: start from a cold bed (below 40 C) for real numbers, or FORCE=1",
            py::fmt_f(start, 0)
        )));
    }
    {
        let s = sk(h);
        s.running = true;
        s.abort = false;
        s.last = Vec::new();
    }
    let mut readings: Vec<Vec<(f64, f64)>> = (0..npts).map(|_| Vec::new()).collect();
    let r = calibrate_body(h, gcmd, bed, &mut start, npts, nozzle, clean, nozzle_soak, interval, stable, window, max_s, &mut readings);
    // finally
    {
        let s = sk(h);
        s.running = false;
        s.abort = false;
    }
    h.run_script_from_command("M140 S0\nM104 S0\nM106 S0")?;
    status_line(h, "")?;
    r?;
    if readings[0].is_empty() {
        return Ok(());
    }
    let settle = settle_time(&readings[0], stable);
    let corner_times: Vec<f64> = readings[1..].iter().map(|r| settle_time(r, stable)).collect();
    let corners = if corner_times.is_empty() { 0. } else { py::max_of(&corner_times) };
    let last4: Vec<f64> = readings
        .iter()
        .map(|r| {
            let t: Vec<f64> = r[r.len().saturating_sub(4)..].iter().map(|x| x.1).collect();
            py::sum(&t) / t.len() as f64
        })
        .collect();
    let change: Vec<f64> = last4.iter().zip(&readings).map(|(f, r)| f - r[0].1).collect();
    let warps: Vec<f64> = change[1..].iter().map(|c| (c - change[0]).abs()).collect();
    let warp = if warps.is_empty() { 0. } else { py::max_of(&warps) };
    let done = readings.iter().all(|r| is_stable(r, stable, window));
    let key = match round_int(bed) {
        PyVal::Int(i) => i.to_string(),
        _ => unreachable!(),
    };
    let entry = PyVal::dict(vec![
        ("settle", round_int(settle)),
        ("settle_corners", round_int(corners)),
        ("drift", PyVal::Float(kiln_py::round_ndigits(change[0], 4))),
        ("warp", PyVal::Float(kiln_py::round_ndigits(warp, 4))),
        ("points", PyVal::Int(npts)),
        ("from", round_int(start)),
        ("stable", PyVal::Bool(done)),
        ("date", PyVal::Str(strftime_now(true))),
    ]);
    {
        let s = sk(h);
        match s.calibration.iter_mut().find(|(k, _)| *k == key) {
            Some(e) => e.1 = entry,
            None => s.calibration.push((key, entry)),
        }
    }
    save(h)?;
    let sd = kiln_py::fmt_d_float(settle).map_err(|e| pyerr(e.into()))?;
    let corners_txt = if npts == 1 {
        String::new()
    } else {
        format!(
            "; the corners moved up to {} mm more or less than the centre, the slowest settled after {} s",
            py::fmt_f(warp, 3),
            kiln_py::fmt_d_float(corners).map_err(|e| pyerr(e.into()))?
        )
    };
    let msg = format!(
        "Bed soak at {} C: the centre moved {} mm and stayed within {} mm after {sd} s{corners_txt}{}. PRINT_START now soaks {sd} s after the bed is hot (the purge and brushing count).",
        py::fmt_f(bed, 0),
        fmt_plus(change[0], 3),
        py::fmt_f(stable, 3),
        if done { "" } else { " (not all settled within MAX)" }
    );
    h.respond_info(&msg, true);
    Ok(())
}

#[allow(clippy::too_many_arguments)]
#[optimize(size)]
fn calibrate_body(
    h: &mut Host,
    gcmd: &GCodeCommand,
    bed: f64,
    start: &mut f64,
    npts: i128,
    nozzle: f64,
    clean: bool,
    nozzle_soak: f64,
    interval: f64,
    stable: f64,
    window: f64,
    max_s: f64,
    readings: &mut [Vec<(f64, f64)>],
) -> CResult {
    h.respond_info(
        &format!(
            "Bed soak calibration at {} C (from {} C): nozzle {} C, probing {} every {} s until Z stays within {} mm for {} s",
            py::fmt_f(bed, 0),
            py::fmt_f(*start, 0),
            py::fmt_f(nozzle, 0),
            if npts == 5 { "the centre and corners" } else { "the centre" },
            py::fmt_f(interval, 0),
            py::fmt_f(stable, 3),
            py::fmt_f(window, 0)
        ),
        true,
    );
    // The bed stays off while the nozzle is cleaned: the cold start's rise
    // is what this measures
    h.run_script_from_command("M140 S0\nG28")?;
    if clean {
        status_line(h, "Bed soak test: cleaning nozzle")?;
        h.run_script_from_command(&format!("_PREPARE_NOZZLE STANDBY={}", py::fmt_f(nozzle, 1)))?;
    }
    check_cancel(h)?;
    status_line(h, "Bed soak test: heating nozzle")?;
    // Bed up from the bottom switch at 10 mm/s first (as the print
    // start), then over to the centre (Kiln v1.1.1)
    h.run_script_from_command(&format!(
        "G90\nG1 Z10 F600\nG1 X{} Y{} F30000\nM109 S{}",
        py::fmt_f(CENTRE.0, 1),
        py::fmt_f(CENTRE.1, 1),
        py::fmt_f(nozzle, 0)
    ))?;
    let end = h.monotonic() + nozzle_soak;
    while h.monotonic() < end {
        let left = end - h.monotonic();
        status_line(h, &format!("Bed soak test: nozzle settling {}", mm_ss(left).map_err(pyerr)?))?;
        sleep(h, py::min2(left, 5.), false)?;
    }
    *start = temp(h, "heater_bed")?;
    if *start > 40. && gcmd.get_int("FORCE", Some(Some(0)), Check::NONE)?.unwrap() == 0 {
        return Err(cerr(format!(
            "The bed warmed to {} C during nozzle preparation: let it cool below 40 C and start again",
            py::fmt_f(*start, 0)
        )));
    }
    h.run_script_from_command(&format!("M140 S{}", py::fmt_f(bed, 0)))?;
    let heat_end = h.monotonic() + 900.;
    while temp(h, "heater_bed")? < bed - 1. {
        if h.monotonic() > heat_end {
            return Err(cerr(format!("Bed did not reach {} C in 15 min: check the bed", py::fmt_f(bed, 0))));
        }
        let t = temp(h, "heater_bed")?;
        status_line(h, &format!("Bed soak test: bed {} / {} C", py::fmt_f(t, 0), py::fmt_f(bed, 0)))?;
        sleep(h, 5., false)?;
    }
    let t0 = h.monotonic();
    loop {
        let t = h.monotonic() - t0;
        let zs = probe_points(h, npts)?;
        check_cancel(h)?;
        let rt = kiln_py::round_ndigits(t, 1);
        for (r, z) in readings.iter_mut().zip(&zs) {
            r.push((rt, kiln_py::round_ndigits(*z, 4)));
        }
        let mut row = vec![rt];
        row.extend(zs.iter().map(|z| kiln_py::round_ndigits(*z, 4)));
        sk(h).last.push(row);
        let d: Vec<f64> = zs.iter().zip(readings.iter()).map(|(z, r)| z - r[0].1).collect();
        let td = kiln_py::fmt_d_float(t).map_err(|e| pyerr(e.into()))?;
        let corners = if npts == 1 {
            String::new()
        } else {
            format!(", corners {}", d[1..].iter().map(|x| fmt_plus(*x, 4)).collect::<Vec<_>>().join(" "))
        };
        h.respond_info(&format!("{td:>4} s: centre {}{corners} (since the bed was hot)", fmt_plus(d[0], 4)), true);
        status_line(h, &format!("Bed soak test: {td} s, centre {}", fmt_plus(d[0], 3)))?;
        if readings.iter().all(|r| is_stable(r, stable, window)) || t >= max_s {
            break;
        }
        let w = py::max2(0., t0 + t + interval - h.monotonic());
        sleep(h, w, false)?;
    }
    Ok(())
}

// BedSoak.cmd_BED_SOAK_START
#[optimize(size)]
fn cmd_start(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let bed = gcmd.get_float("BED", None, Check::NONE)?.unwrap();
    let start = gcmd.get_float("FROM", Some(Some(0.)), Check::NONE)?.unwrap();
    let mode = kiln_config::py::lower(&gcmd.get("MODE", Some("time"))?.unwrap());
    sk(h).mode = mode.clone();
    if mode != "time" && mode != "probe" {
        return Err(cerr("MODE is time or probe"));
    }
    let points = gcmd.get_int("POINTS", Some(Some(1)), Check::NONE)?.unwrap();
    sk(h).points = points;
    if points != 1 && points != 5 {
        return Err(cerr("POINTS is 1 or 5"));
    }
    let (soak, why) = if gcmd.get("SECONDS", Some(""))?.unwrap() != "" {
        (gcmd.get_float("SECONDS", None, fnum(0.))?.unwrap(), "SOAK=".to_string())
    } else if !sk(h).enabled {
        (0., "off".to_string())
    } else {
        let per_degree = gcmd.get_float("PER_DEGREE", Some(Some(3.)), fnum(0.))?.unwrap();
        let max_s = gcmd.get_float("MAX", Some(Some(600.)), fnum(0.))?.unwrap();
        soak_seconds(bed, start, &sk(h).calibration, per_degree, max_s).map_err(pyerr)?
    };
    let now = h.monotonic();
    let s = sk(h);
    s.soak = soak;
    s.until = now + soak;
    if soak > 0. {
        let pre = if s.mode == "probe" { "up to " } else { "" };
        let d = kiln_py::fmt_d_float(soak).map_err(|e| pyerr(e.into()))?;
        h.respond_info(&format!("Bed heat soak: {pre}{d} s ({why})"), true);
    }
    Ok(())
}

// BedSoak.cmd_BED_SOAK_ENABLE
#[optimize(size)]
fn cmd_enable(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    if gcmd.get_command_parameters().contains_key("ENABLE") {
        let v = gcmd.get_int("ENABLE", None, Check { minval: Some(Num::I(0)), maxval: Some(Num::I(1)), ..Check::NONE })?.unwrap();
        sk(h).enabled = v == 1;
        if h.savevars.is_some() {
            let e = sk(h).enabled as i32;
            h.run_script_from_command(&format!("SAVE_VARIABLE VARIABLE={ON_VARIABLE} VALUE={e}"))?;
        }
    }
    let s = sk(h);
    let mut items: Vec<&(String, PyVal)> = s.calibration.iter().collect();
    kiln_py::sort_by(&mut items, |a, b| a.0.cmp(&b.0));
    let cal: Vec<String> = items
        .iter()
        .map(|(t, c)| {
            let settle = match c {
                PyVal::Dict(d) => dict_get_str(d, "settle").cloned().unwrap_or(PyVal::None),
                _ => PyVal::None,
            };
            format!("{t} C: {} s", pyval::str_of(&settle))
        })
        .collect();
    let cal = cal.join(", ");
    let msg = format!(
        "Bed heat soak is {}{}",
        if s.enabled { "on" } else { "off (PRINT_START SOAK= still works)" },
        if !cal.is_empty() { format!("; calibrated: {cal}") } else { "; not calibrated (3 s per degree the bed rises)".into() }
    );
    h.respond_info(&msg, true);
    Ok(())
}

// BedSoak.cmd_BED_SOAK_WAIT
#[optimize(size)]
fn cmd_wait(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    if sk(h).soak <= 0. {
        return Ok(());
    }
    let r = wait_body(h, gcmd);
    // finally
    sk(h).soak = 0.;
    r
}

#[optimize(size)]
fn wait_body(h: &mut Host, gcmd: &GCodeCommand) -> CResult {
    if sk(h).mode == "probe" {
        return probe_until_stable(h, gcmd, 0.005, 60.);
    }
    loop {
        let left = sk(h).until - h.monotonic();
        if left < 1. {
            break;
        }
        // "Heat soak", not "Bed heat soak" (HelixScreen's steps)
        status_line(h, &format!("Heat soak {}", mm_ss(left).map_err(pyerr)?))?;
        sleep(h, py::min2(left, 5.), true)?;
    }
    Ok(())
}

// BedSoak._probe_until_stable
#[optimize(size)]
fn probe_until_stable(h: &mut Host, _gcmd: &GCodeCommand, stable: f64, interval: f64) -> CResult {
    check_cancel(h)?;
    let points = sk(h).points;
    let mut prev = probe_points(h, points)?;
    while h.monotonic() < sk(h).until {
        status_line(h, "Heat soak: waiting for Z to settle")?;
        sleep(h, interval, true)?;
        let zs = probe_points(h, points)?;
        let diffs: Vec<f64> = zs.iter().zip(&prev).map(|(a, b)| (a - b).abs()).collect();
        let moved = py::max_of(&diffs);
        if moved <= stable {
            h.respond_info(
                &format!("Bed heat soak: Z settled (at most {} mm in {} s)", py::fmt_f(moved, 3), kiln_py::fmt_d_float(interval).unwrap()),
                true,
            );
            break;
        }
        prev = zs;
    }
    Ok(())
}

// BedSoak.cmd__PRINT_START_HEAT
#[optimize(size)]
fn cmd_print_start_heat(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let name = gcmd.get("HEATER", None)?.unwrap();
    // heaters.lookup_heater: a config_error as the command's error
    let Some(i) = h.pkg_h.heater_index(&name) else {
        return Err(cerr(format!("Unknown heater '{name}'")));
    };
    let minimum = gcmd.get_float("MINIMUM", Some(None), Check::NONE)?;
    let maximum = gcmd.get_float("MAXIMUM", Some(None), Check::NONE)?;
    if h.printer.get_start_args().contains_key("debugoutput") {
        // batch mode (tools/test_image.sh), as heaters.py
        return Ok(());
    }
    let mut eventtime = h.monotonic();
    while !h.is_shutdown() {
        check_cancel(h)?;
        let (t, target) = h.pkg_h.sensor_get_temp(super::pkg_h::SensorRef::Heater(i), eventtime);
        if minimum.is_some() || maximum.is_some() {
            // MINIMUM= and/or MAXIMUM= (the cooling wait)
            if minimum.is_none_or(|m| t >= m) && maximum.is_none_or(|m| t <= m) {
                return Ok(());
            }
        } else if target <= 0. || !h.pkg_h.heaters[i].check_busy() {
            return Ok(());
        }
        h.mh.th.get_last_move_time();
        h.pause(eventtime + 1.);
        eventtime = h.monotonic();
    }
    Err(cerr("Shutdown while heating"))
}

// BedSoak.get_status
#[optimize(size)]
pub fn get_status(s: &BedSoak) -> PyVal {
    PyVal::dict(vec![
        ("enabled", PyVal::Bool(s.enabled)),
        ("calibration", cal_pyval(&s.calibration)),
        ("running", PyVal::Bool(s.running)),
        ("soak", PyVal::Float(s.soak)),
        ("last", PyVal::List(s.last.iter().map(|r| PyVal::floats(r)).collect())),
        // BedSoak.cancel: not in a calibration (check_cancel ends that)
        ("cancel", PyVal::Bool(s.cancel && !s.running)),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[optimize(size)]
    fn cleaning_preflight_before_side_effects() {
        assert!(calibration_preflight(false, true, 140., true).is_ok());
        assert!(calibration_preflight(true, true, 140., true).is_err());
        assert!(calibration_preflight(false, true, 0., true).is_err());
        assert!(calibration_preflight(false, true, 140., false).is_err());
        assert!(calibration_preflight(false, false, 0., false).is_ok());
    }

    #[optimize(size)]
    fn cases() -> PyVal {
        // tools/edge-oracle/kiln/r_soak_cases.py: CPython's results
        pyval::json_loads(include_str!("ad5x_soak_cases.json")).unwrap()
    }

    #[optimize(size)]
    fn get<'a>(v: &'a PyVal, k: &str) -> &'a PyVal {
        match v {
            PyVal::Dict(d) => dict_get_str(d, k).unwrap(),
            _ => panic!("{k}"),
        }
    }

    #[optimize(size)]
    fn f(v: &PyVal) -> f64 {
        py_float(v).unwrap()
    }

    #[optimize(size)]
    fn list(v: &PyVal) -> &[PyVal] {
        match v {
            PyVal::List(l) => l,
            _ => panic!("list"),
        }
    }

    #[optimize(size)]
    fn pairs(v: &PyVal) -> Vec<(f64, f64)> {
        list(v).iter().map(|r| (f(&list(r)[0]), f(&list(r)[1]))).collect()
    }

    #[test]
    #[optimize(size)]
    fn smooth_settle_stable_as_cpython() {
        let c = cases();
        let mut n = 0;
        for case in list(get(&c, "readings")) {
            let rd = pairs(get(case, "readings"));
            let (st, win) = (f(get(case, "stable")), f(get(case, "window")));
            let want = pairs(get(case, "smooth"));
            let got = smooth(&rd);
            assert_eq!(got.len(), want.len());
            for (a, b) in got.iter().zip(&want) {
                assert_eq!((a.0.to_bits(), a.1.to_bits()), (b.0.to_bits(), b.1.to_bits()), "smooth {rd:?}");
            }
            assert_eq!(settle_time(&rd, st).to_bits(), f(get(case, "settle")).to_bits(), "settle_time {rd:?} {st}");
            assert_eq!(is_stable(&rd, st, win), matches!(get(case, "is_stable"), PyVal::Bool(true)), "is_stable {rd:?} {st} {win}");
            n += 1;
        }
        assert_eq!(n, 32);
        assert_eq!(settle_time(&[], 0.01), 0.);
        assert!(!is_stable(&[], 0.01, 10.));
    }

    #[test]
    #[optimize(size)]
    fn soak_seconds_as_cpython() {
        let c = cases();
        // the generator's calibrations: [[key, {...}], ...] each
        let cals: Vec<Vec<(String, PyVal)>> = list(get(&c, "cals"))
            .iter()
            .map(|cal| {
                list(cal)
                    .iter()
                    .map(|kv| match list(kv) {
                        [PyVal::Str(k), v] => (k.clone(), v.clone()),
                        _ => panic!("cal entry"),
                    })
                    .collect()
            })
            .collect();
        assert_eq!(cals.len(), 6);
        for case in list(get(&c, "soak")) {
            let cal: &[(String, PyVal)] = match get(case, "cal") {
                PyVal::Int(i) => &cals[*i as usize],
                _ => &[],
            };
            let (bed, start) = (f(get(case, "bed")), f(get(case, "start")));
            let r = soak_seconds(bed, start, cal, f(get(case, "per_degree")), f(get(case, "max"))).unwrap();
            assert_eq!(r.0.to_bits(), f(get(case, "soak")).to_bits(), "{bed} {start} {:?}", get(case, "cal"));
            assert_eq!(pyval::repr(&PyVal::Str(r.1)), pyval::repr(get(case, "why")), "{bed} {start} {:?}", get(case, "cal"));
        }
        // float() of an int beyond the float range: OverflowError, not
        // caught by _finite (TypeError, ValueError only)
        let big = vec![("70".to_string(), PyVal::dict(vec![("settle", PyVal::BigInt("1".repeat(400)))]))];
        assert_eq!(soak_seconds(72., 20., &big, 3., 600.).unwrap_err(), "OverflowError: int too large to convert to float");
    }

    #[test]
    #[optimize(size)]
    fn countdown_as_cpython() {
        let c = cases();
        for case in list(get(&c, "left")) {
            assert_eq!(pyval::repr(&PyVal::Str(mm_ss(f(get(case, "left"))).unwrap())), pyval::repr(get(case, "text")));
        }
        assert_eq!(mm_ss(f64::NAN).unwrap_err(), "ValueError: cannot convert float NaN to integer");
        assert_eq!(py_divmod(-7.5, 60.), (-1., 52.5));
        assert_eq!(py_divmod(7.5, -60.), (-1., -52.5));
        assert_eq!(fmt_plus(-0.0, 4), "-0.0000");
        assert_eq!(fmt_plus(0.12345, 3), "+0.123");
        assert_eq!(fmt_plus(f64::NAN, 3), "+nan");
    }

    #[test]
    #[optimize(size)]
    fn dates() {
        // TZ-independent: gmtime as the replay's FixedTime
        assert_eq!(strftime_tm(0., true, true).unwrap(), "1970-01-01");
        assert_eq!(strftime_tm(1795000000.5, false, true).unwrap(), "2026-11-18 11:06");
        assert_eq!(strftime_tm(-0.5, false, true).unwrap(), "1969-12-31 23:59");
        assert_eq!(strftime_tm(f64::NAN, true, true).unwrap_err(), "ValueError: Invalid value NaN (not a number)");
        assert_eq!(strftime_tm(1e300, true, true).unwrap_err(), "OverflowError: timestamp out of range for platform time_t");
    }
}
