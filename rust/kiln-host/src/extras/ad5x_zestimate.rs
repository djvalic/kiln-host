//! Kiln's klipper/extras/ad5x_zestimate.py (v1.0.1-next c783e3df, v1.1.0's
//! 0521888b since stage 8 S0): Z_OFFSET_ESTIMATE, the print Z offset from
//! the bed load cells (the scrub, a probe, a tare, the step-down reading
//! the force, the line fit). Stage 7 package W2.
//!
//! The weighing board is ad5x_weight.rs's (its `_run` wrappers); the
//! moves are toolhead.manual_move as the Python's. The config values are
//! kiln-config's (modules/kiln.rs).

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::kiln::Plain;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::py;
use kiln_serial::log;

use super::ad5x_weight;
use crate::gcode::{cerr, internal, CResult};
use crate::load;
use crate::printer::Host;
use crate::pyval::{self, PyVal};

/// AD5XZEstimate's state (Host.pkg_w2.zest)
pub struct ZEstimate {
    x: f64,
    y: f64,
    start: f64,
    step: f64,
    max_force: f64,
    min_force: f64,
    below: f64,
    samples: i64,
    counts_per_gram: Option<f64>,
    fit_from: f64,
    settle: f64,
    tare_wait: f64,
    /// self.last (a dict, insertion order)
    last: Vec<(&'static str, PyVal)>,
    /// self.z_offset, set by the command
    z_offset: f64,
}

#[optimize(size)]
fn value<'a>(o: &'a Plain, key: &str) -> &'a kiln_config::PyVal {
    &o.values.iter().find(|(k, _)| k == key).expect("ad5x_zestimate: kiln-config's value").1
}

#[optimize(size)]
fn fv(v: &kiln_config::PyVal) -> f64 {
    match v {
        kiln_config::PyVal::Float(v) => *v,
        kiln_config::PyVal::Int(v) => *v as f64,
        v => panic!("ad5x_zestimate: {v:?} is not a float"),
    }
}

// ad5x_zestimate.load_config (AD5XZEstimate.__init__)
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("ad5x_zestimate").load_config.unwrap())(p, config)?;
    let z = {
        let pl = o.downcast_ref::<Plain>().expect("ad5x_zestimate: kiln-config's Plain");
        let f = |k: &str| fv(value(pl, k));
        let (x, y) = match value(pl, "position") {
            kiln_config::PyVal::Tuple(t) | kiln_config::PyVal::List(t) => (fv(&t[0]), fv(&t[1])),
            v => panic!("ad5x_zestimate: position is {v:?}"),
        };
        ZEstimate {
            x,
            y,
            start: f("start_above"),
            step: f("step"),
            max_force: f("max_force"),
            min_force: f("min_force"),
            below: f("max_below_trigger"),
            samples: match value(pl, "samples") {
                kiln_config::PyVal::Int(v) => *v,
                v => panic!("ad5x_zestimate: samples is {v:?}"),
            },
            counts_per_gram: match value(pl, "counts_per_gram") {
                kiln_config::PyVal::None => None,
                v => Some(fv(v)),
            },
            fit_from: f("fit_from"),
            settle: f("settle"),
            tare_wait: f("tare_wait"),
            last: Vec::new(),
            z_offset: 0.,
        }
    };
    super::modules(p).borrow_mut().x.pkg_w2.zest = Some(z);
    load::ported(p, &["Z_OFFSET_ESTIMATE"])?;
    Ok(o)
}

#[optimize(size)]
fn ze(h: &mut Host) -> &mut ZEstimate {
    h.pkg_w2.zest.as_mut().expect("[ad5x_zestimate]")
}

/// fit_contact's result: (contact_z, grams_per_mm, r2, n)
pub type Fit = (f64, f64, f64, usize);

// ad5x_zestimate.fit_contact: least-squares line through the points at or
// above min_force (z going down); where it reaches 0 g, or None
#[optimize(size)]
pub fn fit_contact(points: &[(f64, f64)], min_force: f64) -> Option<Fit> {
    let pts: Vec<(f64, f64)> = points.iter().copied().filter(|&(_, f)| f >= min_force).collect();
    let n = pts.len();
    if n < 3 {
        return None;
    }
    let zs: Vec<f64> = pts.iter().map(|p| p.0).collect();
    let fs: Vec<f64> = pts.iter().map(|p| p.1).collect();
    let mz = py::sum(&zs) / n as f64;
    let mf = py::sum(&fs) / n as f64;
    let szz = py::sum(&pts.iter().map(|&(z, _)| py::pow2(z - mz)).collect::<Vec<_>>());
    let szf = py::sum(&pts.iter().map(|&(z, f)| (z - mz) * (f - mf)).collect::<Vec<_>>());
    if szz <= 0. || szf >= 0. {
        // force must rise as Z goes down
        return None;
    }
    // grams per mm (negative)
    let slope = szf / szz;
    let contact = mz - mf / slope;
    let sff = py::sum(&pts.iter().map(|&(_, f)| py::pow2(f - mf)).collect::<Vec<_>>());
    let r2 = if sff > 0. { (szf * szf) / (szz * sff) } else { 0. };
    Some((contact, -slope, r2, n))
}

/// Python "%+.Nf"
#[optimize(size)]
fn fmt_plus(x: f64, prec: usize) -> String {
    let s = py::fmt_f(x, prec);
    if s.starts_with('-') { s } else { format!("+{s}") }
}

// AD5XZEstimate._run
#[optimize(size)]
fn run(h: &mut Host, script: &str) -> CResult {
    h.run_script_from_command(script)
}

// AD5XZEstimate._move: toolhead coordinates, then wait_moves
#[optimize(size)]
fn mv(h: &mut Host, x: Option<f64>, y: Option<f64>, z: Option<f64>, speed: f64) -> CResult {
    h.toolhead_manual_move(&[x, y, z], speed)?;
    kiln_motion::toolhead::wait_moves(h);
    Ok(())
}

// AD5XZEstimate._trigger: last_probe_position.z + z_offset
#[optimize(size)]
fn trigger(h: &mut Host) -> f64 {
    let st = h.probe_status();
    let lz = match &st {
        PyVal::Dict(d) => d.iter().find(|(k, _)| matches!(k, PyVal::Str(s) if s == "last_probe_position")).map(|(_, v)| v),
        _ => None,
    };
    let z = match lz {
        Some(PyVal::Tuple(t)) => match t.get(2) {
            Some(PyVal::Float(z)) => *z,
            v => panic!("ad5x_zestimate: last_probe_position.z is {v:?}"),
        },
        v => panic!("ad5x_zestimate: last_probe_position is {v:?}"),
    };
    z + ze(h).z_offset
}

// AD5XZEstimate._raw: the mean raw count over `samples` H7 reads
#[optimize(size)]
fn raw(h: &mut Host) -> Result<f64, kiln_motion::CommandError> {
    let n = ze(h).samples;
    let mut vals: Vec<i128> = Vec::new();
    for _ in 0..n {
        let reply = ad5x_weight::run_request(h, "H7")?;
        match py::split(&reply).get(3).and_then(|s| py::parse_int(s).ok()) {
            Some(v) => vals.push(v),
            None => return Err(cerr(format!("Z_OFFSET_ESTIMATE: bad H7 reply {}", py::repr_str(&reply)))),
        }
    }
    // sum(vals) / float(len(vals)): the int sum as a float
    let s: i128 = vals.iter().sum();
    Ok(s as f64 / vals.len() as f64)
}

// AD5XZEstimate._clean: tare, probe at the front edge, scrub along it
#[optimize(size)]
fn clean(h: &mut Host) -> CResult {
    run(h, "G1 X60 Y-3 F30000\nWEIGHT_TARE\nPROBE")?;
    let z = trigger(h);
    mv(h, None, None, Some(z + 0.3), 1000. / 60.)?;
    mv(h, Some(130.), None, None, 20.)?;
    mv(h, Some(150.), None, None, 20.)?;
    mv(h, None, None, Some(z + 0.1), 1000. / 60.)?;
    mv(h, Some(170.), None, None, 20.)?;
    mv(h, None, None, Some(z + 5.), 10.)?;
    Ok(())
}

// AD5XZEstimate.get_status: dict(self.last)
#[optimize(size)]
pub fn get_status(h: &Host, _eventtime: f64) -> Option<PyVal> {
    let z = h.pkg_w2.zest.as_ref()?;
    Some(PyVal::Dict(z.last.iter().map(|(k, v)| (PyVal::str(k), v.clone())).collect()))
}

#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    h.pkg_w2.zest.as_ref()?;
    match name {
        "Z_OFFSET_ESTIMATE" => Some(cmd_z_offset_estimate(h, gcmd)),
        _ => None,
    }
}

/// `"%.3f" % saved` (a number; anything else is Python's TypeError)
#[optimize(size)]
fn fmt_saved(v: &PyVal) -> Result<String, kiln_motion::CommandError> {
    let f = match v {
        PyVal::Float(f) => *f,
        v => match pyval::int_to_float(v) {
            Some(Ok(f)) => f,
            Some(Err(e)) => return Err(internal(e.text())),
            None => return Err(internal(format!("TypeError: must be real number, not {}", pyval::type_name(v)))),
        },
    };
    Ok(py::fmt_f(f, 3))
}

// AD5XZEstimate.cmd_Z_OFFSET_ESTIMATE
#[optimize(size)]
fn cmd_z_offset_estimate(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    if h.pkg_w1.weight.is_none() || !h.has_probe() {
        return Err(gcmd.error("Z_OFFSET_ESTIMATE needs [ad5x_weight] and [probe]".into()));
    }
    // print_stats works out its durations from the time it is given while
    // printing (Kiln 0521888b: the reactor's time, not None)
    let now = h.monotonic();
    if matches!(h.print_stats_state(now).as_deref(), Some("printing" | "paused")) {
        return Err(gcmd.error("Not during a print".into()));
    }
    if !h.mh.th.kin.homed_axes().contains("xyz") {
        return Err(gcmd.error("Home first (G28)".into()));
    }
    let (dx, dy, dstep, dmax) = {
        let z = ze(h);
        (z.x, z.y, z.step, z.max_force)
    };
    let x = gcmd.get_float("X", Some(Some(dx)), Check::NONE)?.unwrap();
    let y = gcmd.get_float("Y", Some(Some(dy)), Check::NONE)?.unwrap();
    let c = Check { above: Some(Num::F(0.004)), maxval: Some(Num::F(0.05)), ..Check::NONE };
    let step = gcmd.get_float("STEP", Some(Some(dstep)), c)?.unwrap();
    let c = Check { above: Some(Num::F(50.)), maxval: Some(Num::F(1000.)), ..Check::NONE };
    let max_force = gcmd.get_float("MAX_FORCE", Some(Some(dmax)), c)?.unwrap();
    // float(cf.get_status(now)['settings']['probe']['z_offset'])
    let zo = {
        let st = h.printer.configfile().borrow().get_status();
        match st.get("settings").and_then(|s| s.get("probe")).and_then(|p| p.get("z_offset")) {
            Some(serde_json::Value::Number(n)) => n.as_f64(),
            Some(serde_json::Value::String(s)) => py::parse_float(s).ok(),
            _ => None,
        }
    };
    let Some(zo) = zo else {
        return Err(internal("KeyError: 'z_offset'"));
    };
    ze(h).z_offset = zo;
    run(h, "G90\nG1 Z5 F800")?;
    if gcmd.get_int("CLEAN", Some(Some(1)), Check::NONE)? != Some(0) {
        clean(h)?;
    }
    // 1. Probe: tared first, as the Z check does
    mv(h, Some(x), Some(y), None, 200.)?;
    run(h, "WEIGHT_TARE\nPROBE")?;
    let trigger = trigger(h);
    // 2. Above contact, tare, then step down (all in toolhead Z)
    let (start, below, settle, tare_wait, cpg_cfg, min_force, fit_from) = {
        let z = ze(h);
        (z.start, z.below, z.settle, z.tare_wait, z.counts_per_gram, z.min_force, z.fit_from)
    };
    let top = trigger + start;
    mv(h, None, None, Some(top), 5.)?;
    let now = h.monotonic();
    h.pause(now + tare_wait);
    ad5x_weight::run_tare(h)?;
    // self.counts_per_gram or weight.counts_per_gram
    let cpg = match cpg_cfg {
        Some(c) if c != 0. => c,
        _ => ad5x_weight::counts_per_gram(h),
    };
    let base = raw(h)?;
    let base_time = h.monotonic();
    let mut points: Vec<(f64, f64)> = Vec::new();
    let mut z = top;
    let bottom = trigger - below;
    let mut stop = "the lowest point".to_string();
    let r = (|| -> CResult {
        while z >= bottom - 1e-6 {
            mv(h, None, None, Some(z), 2.)?;
            let now = h.monotonic();
            h.pause(now + settle);
            let f = (raw(h)? - base) / cpg;
            points.push((py::round_ndigits(z - trigger, 4), py::round_ndigits(f, 1)));
            log::info(&format!("ad5x_zestimate: z {} (above trigger) {} g", fmt_plus(z - trigger, 3), py::fmt_f(f, 1)));
            if f >= max_force {
                stop = format!("{} g", py::fmt_f(max_force, 0));
                break;
            }
            z -= step;
        }
        Ok(())
    })();
    // finally
    mv(h, None, None, Some(top), 10.)?;
    r?;
    // The sensor's zero, clear of the bed again: how far it drifted
    let now = h.monotonic();
    h.pause(now + 0.5);
    let drift = (raw(h)? - base) / cpg;
    let drift_time = h.monotonic() - base_time;
    mv(h, None, None, Some(trigger + 5.), 10.)?;
    // 3. Fit
    if let Some(&(_, f0)) = points.first()
        && f0 >= min_force
    {
        return Err(gcmd.error(format!(
            "Z_OFFSET_ESTIMATE: already touching {} mm above the trigger ({} g): start_above higher",
            py::fmt_f(start, 1),
            py::fmt_f(f0, 0)
        )));
    }
    let peak = if points.is_empty() { 0. } else { py::max_of(&points.iter().map(|p| p.1).collect::<Vec<_>>()) };
    let fit = fit_contact(&points, py::max2(min_force, peak * fit_from));
    let soft = points.iter().find(|&&(_, f)| f >= min_force / 2.).map(|p| p.0);
    let Some((contact, stiffness, r2, n)) = fit else {
        let last = match points.last() {
            Some(p) => py::fmt_f(p.1, 0),
            None => "0".into(),
        };
        return Err(gcmd.error(format!(
            "Z_OFFSET_ESTIMATE: no clear contact ({} points, last {last} g, stopped at {stop}); see klippy.log",
            points.len()
        )));
    };
    // relative to the trigger
    let press_in = contact;
    let z_offset = ze(h).z_offset;
    let estimate = py::round_ndigits(press_in + z_offset, 3);
    let mut trig_force = None;
    for w in points.windows(2) {
        let ((z1, f1), (z2, f2)) = (w[0], w[1]);
        if z1 >= 0. && 0. >= z2 && z1 != z2 {
            trig_force = Some(f1 + (f2 - f1) * z1 / (z1 - z2));
        }
    }
    // sv.allVariables.get('zoffset').get('z') when it is a dict
    let saved = match h.savevars.as_ref().and_then(|s| s.all.iter().find(|(k, _)| k == "zoffset")) {
        Some((_, PyVal::Dict(d))) => {
            d.iter().find(|(k, _)| matches!(k, PyVal::Str(s) if s == "z")).map(|(_, v)| v.clone()).unwrap_or(PyVal::None)
        }
        _ => PyVal::None,
    };
    let of = |v: Option<f64>| v.map(PyVal::Float).unwrap_or(PyVal::None);
    ze(h).last = vec![
        ("estimate", PyVal::Float(estimate)),
        ("press_in", PyVal::Float(py::round_ndigits(press_in, 4))),
        ("stiffness", PyVal::Float(py::round_ndigits(stiffness, 1))),
        ("r2", PyVal::Float(py::round_ndigits(r2, 4))),
        ("points", PyVal::Int(n as i128)),
        ("trigger_force", of(trig_force.map(|t| py::round_ndigits(t, 1)))),
        ("saved", saved.clone()),
        ("drift", PyVal::Float(py::round_ndigits(drift, 1))),
        ("first_touch", of(soft)),
    ];
    let saved_s = if matches!(saved, PyVal::None) { "none".to_string() } else { fmt_saved(&saved)? };
    let fires = match trig_force {
        None => String::new(),
        Some(t) => format!(", probe fires at about {} g", py::fmt_f(t, 0)),
    };
    let mut msg = format!(
        "Z offset estimate {} mm (saved: {saved_s}). First contact {} mm above where the probe fires (ad5x.cfg assumes {}); bed {} g/mm, fit of {n} points r2 {}{fires}; stopped at {stop}.",
        py::fmt_f(estimate, 3),
        py::fmt_f(press_in, 3),
        py::fmt_f(-z_offset, 3),
        py::fmt_f(stiffness, 0),
        py::fmt_f(r2, 3),
    );
    let soft_s = match soft {
        None => "none".to_string(),
        Some(s) => py::fmt_f(s, 2),
    };
    msg += &format!(
        " Sensor zero drifted {} g in {} s; first force at {soft_s} mm above the trigger.",
        fmt_plus(drift, 0),
        py::fmt_f(drift_time, 0)
    );
    let pts = PyVal::List(points.iter().map(|&(z, f)| PyVal::Tuple(vec![PyVal::Float(z), PyVal::Float(f)])).collect());
    log::info(&format!("ad5x_zestimate: {msg} points {}", pyval::repr(&pts)));
    if r2 < 0.95 {
        msg += " The fit is poor (r2 below 0.95): don't trust it.";
    }
    if gcmd.get_int("SAVE", Some(Some(0)), Check::NONE)? != Some(0) {
        if r2 < 0.95 {
            return Err(gcmd.error(msg + " Not saved."));
        }
        run(h, &format!("SET_GCODE_OFFSET Z={}", py::fmt_f(estimate, 4)))?;
        msg += " Saved as the print Z offset.";
    }
    h.respond_info(&msg, true);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    // fit_contact against CPython 3.14.10 (ad5x_zestimate.fit_contact run on
    // the same points; repr of each value)
    #[test]
    #[optimize(size)]
    fn fit_as_python() {
        let r = py::repr;
        // l12's model: 2000 g/mm, 0.2 mm press-in at the trigger
        let pts = [(0.29, 0.0), (0.26, 0.0), (0.23, 0.0), (0.2, 0.0), (0.17, 58.9), (0.14, 119.6), (0.11, 180.4), (0.08, 238.9), (0.05, 300.0)];
        let (c, s, r2, n) = fit_contact(&pts, 75.).unwrap();
        assert_eq!((r(c), r(s), r(r2), n), ("0.19991495747873939".into(), "1998.9999999999998".into(), "0.9999319921854961".into(), 4));
        // test_ad5x_zestimate.py's printer readings (hot, centre)
        let pts = [(0.26, 21.), (0.24, 28.2), (0.22, 45.1), (0.2, 84.), (0.18, 127.7), (0.16, 154.8), (0.14, 198.5), (0.12, 247.9), (0.1, 300.3)];
        let (c, s, r2, n) = fit_contact(&pts, 75.).unwrap();
        assert_eq!((r(c), r(s), r(r2), n), ("0.2374097007223942".into(), "2122.5714285714284".into(), "0.9908818410938387".into(), 6));
        assert!(fit_contact(&[(0.3, 50.), (0.2, 40.), (0.1, 30.)], 1.).is_none());
        // Python's sum() is Neumaier's: a plain sum ends 2 ulp off in r2
        let (_, _, r2, _) = fit_contact(&[(0.3, 30.1), (0.2, 60.7), (0.1, 90.3)], 1.).unwrap();
        assert_eq!(r(r2), "0.9999080300778432");
        // too few, flat, rising the wrong way
        assert!(fit_contact(&pts, 250.).is_none());
        assert!(fit_contact(&[(0.3, 50.), (0.2, 50.), (0.1, 50.)], 23.).is_none());
        assert!(fit_contact(&[(0.3, 30.), (0.2, 40.), (0.1, 20.), (0.0, 10.)], 5.).is_none());
        // sff 0 can't happen with szf < 0; a two-valued set
        let (c, s, r2, n) = fit_contact(&[(0.1, 100.), (0.1, 100.), (0.0, 300.)], 23.).unwrap();
        assert_eq!((r(c), r(s), r(r2), n), ("0.15000000000000002".into(), "1999.9999999999998".into(), "0.9999999999999999".into(), 3));
    }

    #[test]
    #[optimize(size)]
    fn plus_format() {
        assert_eq!(fmt_plus(0.0, 3), "+0.000");
        assert_eq!(fmt_plus(-0.0, 3), "-0.000");
        assert_eq!(fmt_plus(-0.0001, 3), "-0.000");
        assert_eq!(fmt_plus(0.5, 0), "+0");
        assert_eq!(fmt_plus(1.5, 0), "+2");
        assert_eq!(fmt_plus(-12.4, 0), "-12");
    }
}
