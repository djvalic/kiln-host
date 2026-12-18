//! Kiln's official nozzle-guard plugin, klipper/plugins/nozzle-guard/
//! extras/ad5x_nozzle_guard.py (v1.0.1-next c783e3df, plugin 1.0.1: the
//! baseline taken again when watching starts again; Kiln v1.1.0's 5c694bd0
//! since stage 8 S0, plugin 1.0.2: one trip per pause; v1.2.2-fixes
//! 3633036a, plugin 1.1.0: PRINT_THRESHOLD=, arming while paused or as the
//! SD reader starts, the peak per file; Kiln master 624195f3, plugin
//! 1.2.0: TIME=, the trip time saved as readings in a row, status rate
//! and time): pause the print when
//! the bed feels a push. Native in kiln-host (decision D5): kiln-config's
//! kiln_plugins loader maps the plugin's module here
//! (Registry::override_plugin). Stage 7 package W2.
//!
//! It listens to ad5x_weight:sample (events.rs) and the homing events;
//! the weight monitor is ad5x_weight.rs's.

use std::collections::VecDeque;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::kiln_plugins::NozzleGuard;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::py;
use kiln_serial::log;

use super::ad5x_weight;
use crate::events;
use crate::gcode::CResult;
use crate::load;
use crate::printer::Host;
use crate::pyval::{self, PyVal};

/// SENSITIVITY (dict order)
const SENSITIVITY: [(&str, f64); 3] = [("low", 600.), ("medium", 300.), ("high", 150.)];
const VAR_ENABLED: &str = "nozzle_guard_enabled";
const VAR_THRESHOLD: &str = "nozzle_guard_threshold";
const VAR_SAMPLES: &str = "nozzle_guard_samples";
/// NOZZLE_GUARD TIME= limits (s) and the readings in a row it may give
const TIME_MIN: f64 = 0.2;
const TIME_MAX: f64 = 4.0;
const SAMPLES_MIN: i64 = 1;
const SAMPLES_MAX: i64 = 20;
const HISTORY: usize = 30;

// ad5x_nozzle_guard.round_half_up: int(math.floor(x + 0.5 + 1e-9))
#[optimize(size)]
fn round_half_up(x: f64) -> i64 {
    (x + 0.5 + 1e-9).floor() as i64
}

// ad5x_nozzle_guard.samples_for_time
#[optimize(size)]
fn samples_for_time(seconds: f64, rate: f64) -> i64 {
    SAMPLES_MIN.max(SAMPLES_MAX.min(round_half_up(seconds * rate)))
}

// ad5x_nozzle_guard.readings
#[optimize(size)]
fn readings(n: i64) -> String {
    format!("{n} reading{}", if n == 1 { "" } else { "s" })
}

// ad5x_nozzle_guard.trip_time: samples / rate to 0.1 s, halves up
#[optimize(size)]
fn trip_time(samples: i64, rate: f64) -> f64 {
    round_half_up(samples as f64 * 10. / rate) as f64 / 10.
}

/// '%g'
#[optimize(size)]
fn fmt_g(x: f64) -> String {
    kiln_template::pyfmt::fmt_g(x, 6, false, false)
}

/// NozzleGuard's last_trip
#[derive(Clone)]
struct Trip {
    time: f64,
    force: f64,
    threshold: f64,
    z: Option<f64>,
}

/// NozzleGuard's state (Host.pkg_w2.guard)
pub struct Guard {
    default_threshold: f64,
    /// the config's samples
    default_samples: i64,
    samples: i64,
    rate: f64,
    settle_time: f64,
    default_enabled: bool,
    /// _handle_connect ran (self.weight is set)
    connected: bool,
    enabled: bool,
    threshold: f64,
    /// this print's own limit (PRINT_THRESHOLD=), None: the saved one
    print_threshold: Option<f64>,
    armed: bool,
    homing: i64,
    suspended: Option<&'static str>,
    settle_until: f64,
    count: i64,
    print_peak: f64,
    trips: i64,
    last_trip: Option<Trip>,
    /// a trip's PAUSE not run yet
    pausing: bool,
    /// collections.deque(maxlen=30) of (round(now, 2), raw, round(force, 1))
    history: VecDeque<(f64, i64, f64)>,
}

// ad5x_nozzle_guard.load_config (NozzleGuard.__init__): kiln-config's
// shape (the reads, the connect check, the traced handlers), then the
// runtime handlers in the Python's order
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("ad5x_nozzle_guard").load_config.unwrap())(p, config)?;
    let gd = {
        let c = o.downcast_ref::<NozzleGuard>().expect("ad5x_nozzle_guard: kiln-config's NozzleGuard");
        Guard {
            default_threshold: c.threshold,
            default_samples: c.samples,
            samples: c.samples,
            rate: c.rate,
            settle_time: c.settle_time,
            default_enabled: c.enabled,
            connected: false,
            enabled: c.enabled,
            threshold: c.threshold,
            print_threshold: None,
            armed: false,
            homing: 0,
            suspended: None,
            settle_until: 0.,
            count: 0,
            print_peak: 0.,
            trips: 0,
            last_trip: None,
            pausing: false,
            history: VecDeque::with_capacity(HISTORY),
        }
    };
    super::modules(p).borrow_mut().x.pkg_w2.guard = Some(gd);
    load::on(p, "klippy:connect", |h, _| {
        handle_connect(h);
        Ok(())
    });
    load::on(p, events::WEIGHT_SAMPLE, |h, args| {
        let (eventtime, raw, force) = events::weight_sample(args).expect("ad5x_weight:sample's arguments");
        handle_sample(h, eventtime, raw, force);
        Ok(())
    });
    for ev in [events::HOMING_MOVE_BEGIN, events::HOME_RAILS_BEGIN] {
        load::on(p, ev, |h, _| {
            g(h).homing += 1;
            Ok(())
        });
    }
    for ev in [events::HOMING_MOVE_END, events::HOME_RAILS_END] {
        load::on(p, ev, |h, _| {
            homing_end(h);
            Ok(())
        });
    }
    // A file loaded for printing: the last print's own limit and its
    // largest push go
    load::on(p, "virtual_sdcard:reset_file", |h, _| {
        new_print(g(h));
        Ok(())
    });
    load::ported(p, &["NOZZLE_GUARD"])?;
    Ok(o)
}

#[optimize(size)]
fn g(h: &mut Host) -> &mut Guard {
    h.pkg_w2.guard.as_mut().expect("[ad5x_nozzle_guard]")
}

/// Python truth of a saved variable
#[optimize(size)]
fn truthy(v: &PyVal) -> bool {
    match v {
        PyVal::None => false,
        PyVal::Bool(b) => *b,
        PyVal::Int(i) => *i != 0,
        PyVal::BigInt(_) => true,
        PyVal::Float(f) => *f != 0.,
        PyVal::Str(s) => !s.is_empty(),
        PyVal::Bytes(b) => !b.is_empty(),
        PyVal::List(l) | PyVal::Tuple(l) | PyVal::Set(l) => !l.is_empty(),
        PyVal::Dict(d) => !d.is_empty(),
    }
}

/// float(v) of a saved variable; None: TypeError or ValueError (caught)
#[optimize(size)]
fn to_float(v: &PyVal) -> Option<f64> {
    match v {
        PyVal::Float(f) => Some(*f),
        PyVal::Str(s) => py::parse_float(s).ok(),
        v => match pyval::int_to_float(v) {
            Some(Ok(f)) => Some(f),
            // OverflowError is not caught: klippy's connect fails
            Some(Err(e)) => panic!("kiln-host: nozzle-guard's saved threshold: {}", e.text()),
            None => None,
        },
    }
}

// NozzleGuard._handle_connect (the [ad5x_weight] check is the shape's
// handler, registered first)
#[optimize(size)]
fn handle_connect(h: &mut Host) {
    type Saved = (Option<PyVal>, Option<PyVal>, Option<PyVal>);
    let vars: Option<Saved> = h.savevars.as_ref().map(|s| {
        let get = |n: &str| s.all.iter().find(|(k, _)| k == n).map(|(_, v)| v.clone());
        (get(VAR_ENABLED), get(VAR_THRESHOLD), get(VAR_SAMPLES))
    });
    let gd = g(h);
    gd.connected = true;
    if let Some((en, thr, smp)) = vars {
        (gd.enabled, gd.threshold) = saved_values(en.as_ref(), thr.as_ref(), gd.default_enabled, gd.default_threshold);
        let (n, line) = saved_samples(smp.as_ref(), gd.default_samples);
        gd.samples = n;
        match line {
            Some((true, t)) => log::info(&t),
            Some((false, t)) => log::warning(&t),
            None => {}
        }
    }
}

/// NozzleGuard._saved_samples: TIME='s readings in a row, a whole number
/// 1 to 20, else the config's samples; the log line (true: info, false:
/// warning)
#[optimize(size)]
fn saved_samples(val: Option<&PyVal>, default_samples: i64) -> (i64, Option<(bool, String)>) {
    let Some(val) = val else { return (default_samples, None) };
    // isinstance(val, (int, float)) and not bool, math.isfinite(val),
    // val == int(val), 1 <= val <= 20
    let whole = match val {
        PyVal::Int(i) => (SAMPLES_MIN as i128..=SAMPLES_MAX as i128).contains(i).then_some(*i as i64),
        PyVal::BigInt(_) => match pyval::int_to_float(val) {
            // math.isfinite(int) converts: OverflowError is not caught,
            // klippy's connect fails
            Some(Err(e)) => panic!("kiln-host: nozzle-guard's saved readings: {}", e.text()),
            // beyond i128: outside 1 to 20
            _ => None,
        },
        PyVal::Float(f) => {
            (f.is_finite() && *f == f.trunc() && (SAMPLES_MIN as f64) <= *f && *f <= SAMPLES_MAX as f64).then_some(*f as i64)
        }
        _ => None,
    };
    match whole {
        Some(n) => (n, Some((true, format!("nozzle-guard: trips after {n} readings (saved)")))),
        None => (
            default_samples,
            Some((
                false,
                format!(
                    "nozzle-guard: saved {VAR_SAMPLES} {} is not a whole number from {SAMPLES_MIN} to {SAMPLES_MAX}, using samples {default_samples} from the config",
                    pyval::repr(val)
                ),
            )),
        ),
    }
}

/// _handle_connect's reads of the saved variables: bool(enabled), and
/// max(20., float(threshold)), the default on TypeError or ValueError
#[optimize(size)]
fn saved_values(en: Option<&PyVal>, thr: Option<&PyVal>, default_enabled: bool, default_threshold: f64) -> (bool, f64) {
    let enabled = match en {
        Some(v) => truthy(v),
        None => default_enabled,
    };
    let threshold = match thr {
        None => py::max2(20., default_threshold),
        Some(v) => match to_float(v) {
            Some(f) => py::max2(20., f),
            None => default_threshold,
        },
    };
    (enabled, threshold)
}

// NozzleGuard._homing_end
#[optimize(size)]
fn homing_end(h: &mut Host) {
    let now = h.monotonic();
    let gd = g(h);
    gd.homing = (gd.homing - 1).max(0);
    gd.settle_until = now + gd.settle_time;
}

// NozzleGuard._forget_print_threshold
#[optimize(size)]
fn forget_print_threshold(gd: &mut Guard) {
    if let Some(t) = gd.print_threshold {
        log::info(&format!("nozzle-guard: this print's limit {} g forgotten", py::fmt_f(t, 0)));
    }
    gd.print_threshold = None;
}

// NozzleGuard._new_print
#[optimize(size)]
fn new_print(gd: &mut Guard) {
    forget_print_threshold(gd);
    gd.print_peak = 0.;
}

// NozzleGuard._limit
#[optimize(size)]
fn limit(gd: &Guard) -> f64 {
    gd.print_threshold.unwrap_or(gd.threshold)
}

// NozzleGuard._print_state
#[optimize(size)]
fn print_state(h: &mut Host) -> String {
    if h.pstats.is_none() {
        return "standby".into();
    }
    let now = h.monotonic();
    let st = h.print_stats_status(now);
    match &st {
        PyVal::Dict(d) => match d.iter().find(|(k, _)| matches!(k, PyVal::Str(s) if s == "state")) {
            Some((_, PyVal::Str(s))) => s.clone(),
            v => panic!("print_stats state is {v:?}"),
        },
        v => panic!("print_stats status is {v:?}"),
    }
}

// NozzleGuard._running: or the SD reader started (print_stats says
// "printing" once the reader takes the file's first line)
#[optimize(size)]
fn running(h: &Host, state: &str) -> bool {
    // self.vsd is set by _handle_connect
    state == "printing"
        || state == "paused"
        || (h.pkg_w2.guard.as_ref().is_some_and(|gd| gd.connected) && h.vsd.as_ref().is_some_and(|v| v.is_active()))
}

// NozzleGuard._paused
#[optimize(size)]
fn paused(h: &Host, state: &str) -> bool {
    state == "paused" || h.pause.as_ref().is_some_and(|p| p.is_paused)
}

// NozzleGuard._suspend_reason
#[optimize(size)]
fn suspend_reason(h: &mut Host, now: f64, state: &str) -> Option<&'static str> {
    if g(h).homing != 0 {
        return Some("homing");
    }
    if paused(h, state) {
        return Some("paused");
    }
    if g(h).pausing {
        // the trip's PAUSE waits for the G-code lock behind the print's
        // queued moves: the push still on the bed is the same hit
        return Some("pausing");
    }
    if h.pkg_i.ifs.as_ref().is_some_and(|i| i.busy) {
        return Some("colour change");
    }
    if now < g(h).settle_until {
        return Some("settling");
    }
    None
}

// NozzleGuard._arm
#[optimize(size)]
fn arm(h: &mut Host, state: &str) {
    let is_paused = paused(h, state);
    let now = h.monotonic();
    let gd = g(h);
    gd.armed = true;
    gd.pausing = false;
    gd.count = 0;
    // Paused: watching starts once the print resumes (the baseline is
    // taken again then)
    gd.suspended = if is_paused { Some("paused") } else { None };
    gd.settle_until = now + gd.settle_time;
    let rate = gd.rate;
    ad5x_weight::monitor_start(h, Some(rate));
    ad5x_weight::monitor_rebase(h);
    let gd = g(h);
    log::info(&format!(
        "nozzle-guard: armed, limit {} g, {} readings{}",
        py::fmt_f(limit(gd), 0),
        gd.samples,
        if gd.suspended.is_some() { ", watching after the resume" } else { "" }
    ));
}

// NozzleGuard._disarm
#[optimize(size)]
fn disarm(h: &mut Host, why: &str) {
    let gd = g(h);
    if gd.armed {
        log::info(&format!("nozzle-guard: off ({why}), largest push this print {} g", py::fmt_f(gd.print_peak, 0)));
    }
    gd.armed = false;
    gd.count = 0;
    gd.suspended = None;
    if gd.connected {
        ad5x_weight::monitor_stop(h);
    }
}

// NozzleGuard._handle_sample
#[optimize(size)]
fn handle_sample(h: &mut Host, _eventtime: f64, raw: i64, force: f64) {
    if !g(h).armed {
        return;
    }
    let state = print_state(h);
    if !running(h, &state) {
        disarm(h, &format!("print {state}"));
        forget_print_threshold(g(h));
        return;
    }
    let now = h.monotonic();
    if let Some(reason) = suspend_reason(h, now, &state) {
        if reason != "settling" && g(h).suspended != Some(reason) {
            // The bed may have been touched or the plate changed: start
            // the baseline again once watching resumes
            ad5x_weight::monitor_rebase(h);
        }
        let gd = g(h);
        if reason != "settling" {
            gd.settle_until = now + gd.settle_time;
        }
        gd.suspended = Some(reason);
        gd.count = 0;
        return;
    }
    if g(h).suspended.is_some() {
        // Watching again: take the baseline from the next reading
        g(h).suspended = None;
        ad5x_weight::monitor_rebase(h);
        g(h).count = 0;
        return;
    }
    let gd = g(h);
    if gd.history.len() == HISTORY {
        gd.history.pop_front();
    }
    gd.history.push_back((py::round_ndigits(now, 2), raw, py::round_ndigits(force, 1)));
    gd.print_peak = py::max2(gd.print_peak, force.abs());
    if force.abs() < limit(gd) {
        gd.count = 0;
        return;
    }
    gd.count += 1;
    if gd.count >= gd.samples && gd.enabled {
        trip(h, now, force);
    }
}

// NozzleGuard._trip
#[optimize(size)]
fn trip(h: &mut Host, now: f64, force: f64) {
    // toolhead.get_position()[2] (never fails here)
    let z = Some(h.mh.th.get_position()[2]);
    let gd = g(h);
    gd.count = 0;
    gd.trips += 1;
    let limit = limit(gd);
    let t = Trip { time: now, force: py::round_ndigits(force, 1), threshold: limit, z: z.map(|z| py::round_ndigits(z, 2)) };
    gd.last_trip = Some(t.clone());
    let hist = PyVal::List(
        gd.history.iter().map(|&(t, r, f)| PyVal::Tuple(vec![PyVal::Float(t), PyVal::Int(r as i128), PyVal::Float(f)])).collect(),
    );
    let zs = match t.z {
        Some(z) => py::repr(z),
        None => "None".into(),
    };
    log::warning(&format!(
        "nozzle-guard: push of {} g (limit {} g) at Z={zs}; last readings (time, raw, g): {}",
        py::fmt_f(force, 0),
        py::fmt_f(limit, 0),
        pyval::repr(&hist)
    ));
    let at = match z {
        None => String::new(),
        Some(z) => format!(" at Z {}", py::fmt_f(z, 2)),
    };
    let msg = format!(
        "Nozzle hit detected: the bed felt {} g (limit {} g){at}. Print paused: check the print and the nozzle, then resume or cancel.",
        py::fmt_f(force.abs(), 0),
        py::fmt_f(limit, 0)
    );
    g(h).pausing = true;
    // register_callback(lambda e: self._pause(msg))
    h.reactor.register_callback("_pause", move |h: &mut Host, _| pause(h, &msg), kiln_reactor::NOW);
}

// NozzleGuard._pause
#[optimize(size)]
fn pause(h: &mut Host, msg: &str) {
    h.respond_raw(&format!("!! {msg}"));
    if h.pause.as_ref().is_some_and(|p| !p.is_paused) {
        h.send_pause_command();
        if let Err(e) = h.run_script("PAUSE") {
            // logging.exception (kiln-host has no traceback to add)
            log::error(&format!("nozzle-guard: PAUSE failed\n{}", e.0.trim_start_matches(crate::gcode::INTERNAL)));
        }
    }
    // (finally:)
    g(h).pausing = false;
}

/// get_status's values
struct Status {
    enabled: bool,
    armed: bool,
    watching: bool,
    suspended: &'static str,
    threshold: f64,
    samples: i64,
    rate: f64,
    time: f64,
    print_threshold: Option<f64>,
    sensitivity: &'static str,
    print_peak: f64,
    trips: i64,
}

#[optimize(size)]
fn status_of(gd: &Guard) -> Status {
    Status {
        enabled: gd.enabled,
        armed: gd.armed,
        watching: gd.armed && gd.suspended.is_none(),
        suspended: gd.suspended.unwrap_or(""),
        threshold: gd.threshold,
        samples: gd.samples,
        rate: gd.rate,
        time: trip_time(gd.samples, gd.rate),
        print_threshold: gd.print_threshold,
        sensitivity: SENSITIVITY.iter().find(|(_, v)| *v == gd.threshold).map(|(k, _)| *k).unwrap_or("custom"),
        print_peak: py::round_ndigits(gd.print_peak, 1),
        trips: gd.trips,
    }
}

/// lookup_object('ad5x_nozzle_guard', None) and its .enabled
/// (ad5x_resume.py's resume_script)
#[optimize(size)]
pub fn loaded_and_enabled(h: &Host) -> bool {
    h.pkg_w2.guard.as_ref().is_some_and(|gd| gd.enabled)
}

// NozzleGuard.get_status
#[optimize(size)]
pub fn get_status(h: &Host, _eventtime: f64) -> Option<PyVal> {
    let gd = h.pkg_w2.guard.as_ref()?;
    let s = status_of(gd);
    let last = match &gd.last_trip {
        None => PyVal::None,
        Some(t) => PyVal::dict(vec![
            ("time", PyVal::Float(t.time)),
            ("force", PyVal::Float(t.force)),
            ("threshold", PyVal::Float(t.threshold)),
            ("z", t.z.map(PyVal::Float).unwrap_or(PyVal::None)),
        ]),
    };
    Some(PyVal::dict(vec![
        ("enabled", PyVal::Bool(s.enabled)),
        ("armed", PyVal::Bool(s.armed)),
        ("watching", PyVal::Bool(s.watching)),
        ("suspended", PyVal::str(s.suspended)),
        ("threshold", PyVal::Float(s.threshold)),
        ("samples", PyVal::Int(s.samples as i128)),
        ("rate", PyVal::Float(s.rate)),
        ("time", PyVal::Float(s.time)),
        ("print_threshold", s.print_threshold.map(PyVal::Float).unwrap_or(PyVal::None)),
        ("sensitivity", PyVal::str(s.sensitivity)),
        ("print_peak", PyVal::Float(s.print_peak)),
        ("trips", PyVal::Int(s.trips as i128)),
        ("last_trip", last),
    ]))
}

#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    h.pkg_w2.guard.as_ref()?;
    match name {
        "NOZZLE_GUARD" => Some(cmd_nozzle_guard(h, gcmd)),
        _ => None,
    }
}

// NozzleGuard._save
#[optimize(size)]
fn save(h: &mut Host, name: &str, value: &str) -> CResult {
    if h.savevars.is_none() {
        return Ok(());
    }
    h.run_script_from_command(&format!("SAVE_VARIABLE VARIABLE={name} VALUE={value}"))
}

/// cmd_NOZZLE_GUARD's TIME= check: float(tval) (nan on ValueError),
/// finite and 0.2 to 4.0; None: refused
#[optimize(size)]
fn time_secs(tval: &str) -> Option<f64> {
    let secs = py::parse_float(tval).unwrap_or(f64::NAN);
    // Not "secs < TIME_MIN or ...": nan and inf go through that
    (secs.is_finite() && TIME_MIN <= secs && secs <= TIME_MAX).then_some(secs)
}

// NozzleGuard.cmd_NOZZLE_GUARD
#[optimize(size)]
fn cmd_nozzle_guard(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let c01 = Check { minval: Some(Num::I(0)), maxval: Some(Num::I(1)), ..Check::NONE };
    let enable = gcmd.get_int("ENABLE", Some(None), c01)?;
    if let Some(e) = enable {
        g(h).enabled = e != 0;
        save(h, VAR_ENABLED, &e.to_string())?;
    }
    let sens = gcmd.get_command_parameters().get("SENSITIVITY").cloned();
    let mut thr = gcmd.get_float("THRESHOLD", Some(None), Check::minval(20.))?;
    if let Some(s) = sens {
        let low = s.to_lowercase();
        match SENSITIVITY.iter().find(|(k, _)| *k == low) {
            Some((_, v)) => thr = Some(*v),
            None => return Err(gcmd.error("NOZZLE_GUARD: SENSITIVITY is low, medium or high".into())),
        }
    }
    if let Some(t) = thr {
        g(h).threshold = t;
        save(h, VAR_THRESHOLD, &py::repr(t))?;
    }
    let tval = gcmd.get_command_parameters().get("TIME").cloned();
    if let Some(tv) = tval {
        let Some(secs) = time_secs(&tv) else {
            return Err(gcmd.error(format!(
                "NOZZLE_GUARD: TIME is the trip time in seconds, {} to {} (got {tv})",
                py::fmt_f(TIME_MIN, 1),
                py::fmt_f(TIME_MAX, 1)
            )));
        };
        let gd = g(h);
        gd.samples = samples_for_time(secs, gd.rate);
        let (n, rate) = (gd.samples, gd.rate);
        save(h, VAR_SAMPLES, &n.to_string())?;
        h.respond_info(&format!("NOZZLE_GUARD: trip time {} s ({} at {}/s)", py::fmt_f(trip_time(n, rate), 1), readings(n), fmt_g(rate)), true);
    }
    let pthr = gcmd.get_float("PRINT_THRESHOLD", Some(None), Check::minval(0.))?;
    if let Some(t) = pthr {
        if t == 0. {
            g(h).print_threshold = None;
        } else if t < 20. {
            return Err(gcmd.error("NOZZLE_GUARD: PRINT_THRESHOLD is 20 g or more, or 0 for the saved limit".into()));
        } else {
            let state = print_state(h);
            if !running(h, &state) {
                return Err(gcmd.error(
                    "NOZZLE_GUARD: PRINT_THRESHOLD is for the print running now (none is); THRESHOLD= saves a limit for every print"
                        .into(),
                ));
            }
            g(h).print_threshold = Some(t);
        }
    }
    let armv = gcmd.get_int("ARM", Some(None), c01)?;
    match armv {
        Some(a) if a != 0 => {
            let state = print_state(h);
            if !g(h).enabled {
                h.respond_info("Nozzle-hit guard is off (NOZZLE_GUARD ENABLE=1)", true);
                return Ok(());
            }
            if !running(h, &state) {
                h.respond_info("NOZZLE_GUARD: not armed: no print running", true);
                return Ok(());
            }
            arm(h, &state);
        }
        Some(_) => disarm(h, "ARM=0"),
        None => {}
    }
    let st = status_of(g(h));
    let watch = if st.armed {
        if st.watching { "watching".to_string() } else { format!("armed, not watching: {}", st.suspended) }
    } else {
        "not armed".to_string()
    };
    let limit = match st.print_threshold {
        Some(t) => format!("{} g for this print (saved {} g, {})", py::fmt_f(t, 0), py::fmt_f(st.threshold, 0), st.sensitivity),
        None => format!("{} g ({})", py::fmt_f(st.threshold, 0), st.sensitivity),
    };
    let msg = format!(
        "Nozzle-hit guard {}, trips after {} s over {limit}, {} at {}/s; {watch}; largest push this print {} g, {} hits",
        if st.enabled { "on" } else { "off" },
        py::fmt_f(st.time, 1),
        readings(st.samples),
        fmt_g(st.rate),
        py::fmt_f(st.print_peak, 0),
        st.trips
    );
    h.respond_info(&msg, true);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[optimize(size)]
    fn guard() -> Guard {
        Guard {
            default_threshold: 300.,
            default_samples: 3,
            samples: 3,
            rate: 5.,
            settle_time: 2.,
            default_enabled: true,
            connected: true,
            enabled: true,
            threshold: 300.,
            print_threshold: None,
            armed: false,
            homing: 0,
            suspended: None,
            settle_until: 0.,
            count: 0,
            print_peak: 0.,
            trips: 0,
            last_trip: None,
            pausing: false,
            history: VecDeque::new(),
        }
    }

    // the sensitivity names by value, print_peak's round(v, 1)
    #[test]
    #[optimize(size)]
    fn status_names() {
        let mut gd = guard();
        assert_eq!(status_of(&gd).sensitivity, "medium");
        gd.threshold = 150.;
        assert_eq!(status_of(&gd).sensitivity, "high");
        gd.threshold = 150.5;
        assert_eq!(status_of(&gd).sensitivity, "custom");
        gd.print_peak = 412.25;
        assert_eq!(py::repr(status_of(&gd).print_peak), "412.2");
        gd.armed = true;
        gd.suspended = Some("paused");
        let s = status_of(&gd);
        assert!(!s.watching);
        assert_eq!(s.suspended, "paused");
    }

    // _limit, _new_print and _forget_print_threshold (plugin 1.1.0): the
    // print's own limit wins and goes with the file, the peak goes only
    // with a new file; get_status reports it
    #[test]
    #[optimize(size)]
    fn print_threshold() {
        let mut gd = guard();
        assert_eq!(limit(&gd), 300.);
        assert_eq!(status_of(&gd).print_threshold, None);
        gd.print_threshold = Some(450.);
        gd.print_peak = 120.5;
        assert_eq!(limit(&gd), 450.);
        let s = status_of(&gd);
        assert_eq!(s.print_threshold, Some(450.));
        assert_eq!(s.threshold, 300.);
        assert_eq!(s.sensitivity, "medium");
        forget_print_threshold(&mut gd);
        assert_eq!(gd.print_threshold, None);
        assert_eq!(gd.print_peak, 120.5);
        gd.print_threshold = Some(25.);
        new_print(&mut gd);
        assert_eq!((gd.print_threshold, gd.print_peak), (None, 0.));
        assert_eq!(limit(&gd), 300.);
    }

    // bool() and float() of saved variables as Python's, and
    // _handle_connect's max(20., float(v)) (CPython 3.14's values:
    // max(20., nan) is 20.0, max(20., inf) inf)
    #[test]
    #[optimize(size)]
    fn saved_values_as_python() {
        let r = |v: PyVal| py::repr(saved_values(None, Some(&v), true, 300.).1);
        assert_eq!(r(PyVal::Float(5.5)), "20.0");
        assert_eq!(r(PyVal::str("nan")), "20.0");
        assert_eq!(r(PyVal::str("inf")), "inf");
        assert_eq!(r(PyVal::Bool(true)), "20.0");
        assert_eq!(r(PyVal::Int(20)), "20.0");
        assert_eq!(r(PyVal::str("-30")), "20.0");
        assert_eq!(r(PyVal::str("abc")), "300.0");
        assert_eq!(r(PyVal::None), "300.0");
        assert_eq!(saved_values(None, None, false, 300.), (false, 300.));
        assert_eq!(saved_values(Some(&PyVal::List(vec![PyVal::Int(0)])), None, false, 300.).0, true);
        assert!(!truthy(&PyVal::Int(0)));
        assert!(truthy(&PyVal::str("0")));
        assert!(!truthy(&PyVal::str("")));
        assert!(!truthy(&PyVal::Float(0.)));
        assert_eq!(to_float(&PyVal::str(" 1_50 ")), Some(150.));
        assert_eq!(to_float(&PyVal::Bool(true)), Some(1.));
        assert_eq!(to_float(&PyVal::str("x")), None);
        assert_eq!(to_float(&PyVal::List(vec![])), None);
        assert_eq!(to_float(&PyVal::None), None);
    }

    // TIME= (plugin 1.2.0): samples_for_time, halves up and the 1..20
    // clamp, for TIME 0.2 to 4.0 by 0.1 at each rate (CPython 3.14's
    // ng.samples_for_time(t / 10, rate))
    #[test]
    #[optimize(size)]
    fn trip_time_as_python() {
        let want: [(f64, &str); 7] = [
            (1., "1 1 1 1 1 1 1 1 1 1 1 1 1 2 2 2 2 2 2 2 2 2 2 3 3 3 3 3 3 3 3 3 3 4 4 4 4 4 4"),
            (2.5, "1 1 1 1 2 2 2 2 3 3 3 3 4 4 4 4 5 5 5 5 6 6 6 6 7 7 7 7 8 8 8 8 9 9 9 9 10 10 10"),
            (3., "1 1 1 2 2 2 2 3 3 3 4 4 4 5 5 5 5 6 6 6 7 7 7 8 8 8 8 9 9 9 10 10 10 11 11 11 11 12 12"),
            (4., "1 1 2 2 2 3 3 4 4 4 5 5 6 6 6 7 7 8 8 8 9 9 10 10 10 11 11 12 12 12 13 13 14 14 14 15 15 16 16"),
            (5., "1 2 2 3 3 4 4 5 5 6 6 7 7 8 8 9 9 10 10 11 11 12 12 13 13 14 14 15 15 16 16 17 17 18 18 19 19 20 20"),
            (7., "1 2 3 4 4 5 6 6 7 8 8 9 10 11 11 12 13 13 14 15 15 16 17 18 18 19 20 20 20 20 20 20 20 20 20 20 20 20 20"),
            (10., "2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 20 20 20 20 20 20 20 20 20 20 20 20 20 20 20 20 20 20 20 20"),
        ];
        for (rate, w) in want {
            let got: Vec<String> = (2..41).map(|t| samples_for_time(t as f64 / 10., rate).to_string()).collect();
            assert_eq!(got.join(" "), w, "rate {rate}");
        }
        // the Python test's table at 5/s (the strings as TIME= gives them)
        for (t, n) in [("0.2", 1), ("0.3", 2), ("0.5", 3), ("0.6", 3), ("0.7", 4), ("0.9", 5), ("1", 5), ("1.5", 8), ("2.5", 13), ("4", 20), ("4.0", 20)] {
            assert_eq!(samples_for_time(time_secs(t).unwrap(), 5.), n, "TIME={t}");
        }
        assert_eq!(samples_for_time(4., 10.), 20);
        assert_eq!(samples_for_time(0.2, 1.), 1);
        assert_eq!(samples_for_time(0.3, 4.), 1);
        // trip_time(n, rate) for n 1..20 (repr)
        let want: [(f64, &str); 6] = [
            (1., "1.0 2.0 3.0 4.0 5.0 6.0 7.0 8.0 9.0 10.0 11.0 12.0 13.0 14.0 15.0 16.0 17.0 18.0 19.0 20.0"),
            (3., "0.3 0.7 1.0 1.3 1.7 2.0 2.3 2.7 3.0 3.3 3.7 4.0 4.3 4.7 5.0 5.3 5.7 6.0 6.3 6.7"),
            (4., "0.3 0.5 0.8 1.0 1.3 1.5 1.8 2.0 2.3 2.5 2.8 3.0 3.3 3.5 3.8 4.0 4.3 4.5 4.8 5.0"),
            (5., "0.2 0.4 0.6 0.8 1.0 1.2 1.4 1.6 1.8 2.0 2.2 2.4 2.6 2.8 3.0 3.2 3.4 3.6 3.8 4.0"),
            (7., "0.1 0.3 0.4 0.6 0.7 0.9 1.0 1.1 1.3 1.4 1.6 1.7 1.9 2.0 2.1 2.3 2.4 2.6 2.7 2.9"),
            (10., "0.1 0.2 0.3 0.4 0.5 0.6 0.7 0.8 0.9 1.0 1.1 1.2 1.3 1.4 1.5 1.6 1.7 1.8 1.9 2.0"),
        ];
        for (rate, w) in want {
            let got: Vec<String> = (1..21).map(|n| py::repr(trip_time(n, rate))).collect();
            assert_eq!(got.join(" "), w, "rate {rate}");
        }
        // 11 * 10. / 8.8 is 12.499999999999998: the 1e-9 makes it 13
        // (CPython: trip_time(11, 8.8) == 1.3)
        assert_eq!(py::repr(trip_time(11, 8.8)), "1.3");
        assert_eq!((readings(1), readings(3)), ("1 reading".to_string(), "3 readings".to_string()));
        assert_eq!((fmt_g(5.), fmt_g(2.5), fmt_g(10.)), ("5".to_string(), "2.5".to_string(), "10".to_string()));
    }

    // TIME='s check: float() as CPython's (underscores, spaces, inf and
    // nan words), then finite and 0.2 to 4.0; the Python test's refusals
    #[test]
    #[optimize(size)]
    fn time_refused_as_python() {
        for bad in ["0.1", "0.19", "4.01", "5", "0", "-1", "abc", "", "nan", "inf", "1,5", "0x1", "infinity", "-nan", "4.0000000001"] {
            assert_eq!(time_secs(bad), None, "TIME={bad:?}");
        }
        for (ok, v) in [("0.2", 0.2), ("4", 4.), ("1_0e-1", 1.), ("  2 ", 2.), (".5", 0.5), ("4.", 4.), ("1e0", 1.)] {
            assert_eq!(time_secs(ok), Some(v), "TIME={ok:?}");
        }
    }

    // _saved_samples: CPython 3.14's results and log lines with the
    // config's samples 5
    #[test]
    #[optimize(size)]
    fn saved_samples_as_python() {
        assert_eq!(saved_samples(None, 5), (5, None));
        let ok = |v: PyVal, n: i64| {
            assert_eq!(saved_samples(Some(&v), 5), (n, Some((true, format!("nozzle-guard: trips after {n} readings (saved)")))), "{v:?}");
        };
        ok(PyVal::Float(6.), 6);
        ok(PyVal::Int(7), 7);
        ok(PyVal::Int(1), 1);
        ok(PyVal::Int(20), 20);
        ok(PyVal::Float(20.), 20);
        let bad = |v: PyVal, r: &str| {
            let line = format!("nozzle-guard: saved nozzle_guard_samples {r} is not a whole number from 1 to 20, using samples 5 from the config");
            assert_eq!(saved_samples(Some(&v), 5), (5, Some((false, line))), "{v:?}");
        };
        bad(PyVal::Int(0), "0");
        bad(PyVal::Int(21), "21");
        bad(PyVal::Int(-3), "-3");
        bad(PyVal::Float(2.5), "2.5");
        bad(PyVal::str("3"), "'3'");
        bad(PyVal::Bool(true), "True");
        bad(PyVal::None, "None");
        bad(PyVal::List(vec![PyVal::Int(3)]), "[3]");
        bad(PyVal::Float(f64::NAN), "nan");
        bad(PyVal::Float(f64::INFINITY), "inf");
        bad(PyVal::BigInt("10000000000000000000000000000000000000000".into()), "10000000000000000000000000000000000000000");
        bad(PyVal::Float(1e300), "1e+300");
        bad(PyVal::Tuple(vec![PyVal::Int(3)]), "(3,)");
        bad(PyVal::dict(vec![("a", PyVal::Int(1))]), "{'a': 1}");
        bad(PyVal::Float(-0.), "-0.0");
        bad(PyVal::Float(1.0000000001), "1.0000000001");
    }

    // get_status' rate and time with samples: 3 at 5/s is 0.6 s, TIME=0.7
    // gives 4 (0.8 s), 20 at 10/s 2.0 s
    #[test]
    #[optimize(size)]
    fn status_rate_and_time() {
        let mut gd = guard();
        let s = status_of(&gd);
        assert_eq!((s.samples, s.rate, s.time), (3, 5., 0.6));
        gd.samples = samples_for_time(time_secs("0.7").unwrap(), gd.rate);
        let s = status_of(&gd);
        assert_eq!((s.samples, s.time), (4, 0.8));
        gd.rate = 10.;
        gd.samples = samples_for_time(4., gd.rate);
        let s = status_of(&gd);
        assert_eq!((s.samples, s.rate, s.time), (20, 10., 2.));
    }
}
