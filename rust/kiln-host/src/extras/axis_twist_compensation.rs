//! extras/axis_twist_compensation.py (stage 15): AxisTwistCompensation's
//! probe:update_results handler (every probe result of [probe] gets the
//! interpolated X and Y corrections) and its Calibrater's
//! AXIS_TWIST_COMPENSATION_CALIBRATE (a probe and a manual nozzle probe
//! at each point, manual_probe.rs's helper with Finalize::AxisTwist). The
//! config is kiln-config's shape (modules/optional.rs); klippy:connect's
//! probe check is the shape's.

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::optional::{self as sopt, AxisTwistCompensation as Config};
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::py;

use super::manual_probe::Finalize;
use super::probe::ProbeResult;
use crate::gcode::{cerr, internal, CResult};
use crate::load;
use crate::printer::Host;

/// axis_twist_compensation.DEFAULT_SAMPLE_COUNT
const DEFAULT_SAMPLE_COUNT: i128 = 3;

/// The calibration in progress (Calibrater's state between the manual
/// probes)
pub struct Calibration {
    pub gcmd: GCodeCommand,
    pub test_points: Vec<(f64, f64)>,
    pub bed_points: Vec<(f64, f64)>,
    pub current_point_index: usize,
    pub results: Vec<f64>,
    pub current_axis: String,
    pub current_measured_z: f64,
}

/// AxisTwistCompensation's and its Calibrater's runtime (Host.opt.axis_twist)
pub struct AxisTwist {
    pub c: Config,
    /// Calibrater.lift_speed (klippy:connect: the probe's)
    pub lift_speed: f64,
    pub cal: Option<Calibration>,
}

// axis_twist_compensation.load_config (AxisTwistCompensation.__init__)
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = sopt::axis_twist_compensation_config(p, config)?;
    load::ported(p, &["AXIS_TWIST_COMPENSATION_CALIBRATE"])?;
    super::modules(p).borrow_mut().x.opt.axis_twist = Some(AxisTwist { c: c.clone(), lift_speed: 0., cal: None });
    // Calibrater._handle_connect: probe.get_probe_params()['lift_speed']
    load::on(p, "klippy:connect", |h, _| {
        if h.has_probe() {
            let gcmd = Host::create_gcode_command("", "", Vec::new());
            let lift_speed = h.probe_params(&gcmd).map_err(|e| kiln_config::Error::internal("error", e.0))?.lift_speed;
            h.at().lift_speed = lift_speed;
        }
        Ok(())
    });
    Ok(Rc::new(c))
}

// AxisTwistCompensation._get_interpolated_z_compensation
fn interpolated(coord: f64, z_compensations: &[f64], comp_start: Option<f64>, comp_end: Option<f64>) -> Result<f64, kiln_motion::CommandError> {
    let none = |a: &str, b: &str| internal(format!("TypeError: unsupported operand type(s) for -: '{a}' and '{b}'"));
    let sample_count = z_compensations.len() as f64;
    let (comp_start, comp_end) = match (comp_start, comp_end) {
        (Some(s), Some(e)) => (s, e),
        (None, Some(_)) => return Err(none("float", "NoneType")),
        (Some(_), None) => return Err(none("NoneType", "float")),
        (None, None) => return Err(none("NoneType", "NoneType")),
    };
    let zero = || internal("ZeroDivisionError: division by zero");
    if sample_count - 1. == 0. {
        return Err(zero());
    }
    let spacing = (comp_end - comp_start) / (sample_count - 1.);
    if spacing == 0. {
        return Err(zero());
    }
    let mut interpolate_t = (coord - comp_start) / spacing;
    // int(math.floor(t))
    if interpolate_t.is_nan() {
        return Err(internal("ValueError: cannot convert float NaN to integer"));
    }
    if interpolate_t.is_infinite() {
        return Err(internal("OverflowError: cannot convert float infinity to integer"));
    }
    let fl = interpolate_t.floor();
    // bed_mesh.constrain(i, 0, sample_count - 2)
    let hi = z_compensations.len() as f64 - 2.;
    let interpolate_i = if fl < 0. { 0. } else { fl };
    let interpolate_i = if hi < interpolate_i { hi } else { interpolate_i };
    interpolate_t -= interpolate_i;
    let i = interpolate_i as usize;
    // bed_mesh.lerp(t, v0, v1)
    Ok((1. - interpolate_t) * z_compensations[i] + interpolate_t * z_compensations[i + 1])
}

/// Python's repr of a list of floats
fn repr_list(v: &[f64]) -> String {
    format!("[{}]", v.iter().map(|&x| py::repr(x)).collect::<Vec<_>>().join(", "))
}

impl Host {
    fn at(&mut self) -> &mut AxisTwist {
        self.opt.axis_twist.as_mut().expect("[axis_twist_compensation]")
    }

    /// AxisTwistCompensation._update_z_compensation_value: the
    /// probe:update_results handler (a no-op without the module)
    pub fn axis_twist_update(&mut self, pos: ProbeResult) -> Result<ProbeResult, kiln_motion::CommandError> {
        let Some(at) = self.opt.axis_twist.as_ref() else { return Ok(pos) };
        let c = &at.c;
        let mut zo = 0.;
        if !c.z_compensations.is_empty() {
            zo += interpolated(pos.bed_x, &c.z_compensations, c.compensation_start_x, c.compensation_end_x)?;
        }
        if !c.zy_compensations.is_empty() {
            zo += interpolated(pos.bed_y, &c.zy_compensations, c.compensation_start_y, c.compensation_end_y)?;
        }
        Ok(ProbeResult { bed_z: pos.bed_z + zo, ..pos })
    }

    // AxisTwistCompensation.clear_compensations(axis)
    fn at_clear_compensations(&mut self, axis: &str) {
        let c = &mut self.at().c;
        match axis {
            "X" => c.z_compensations.clear(),
            "Y" => c.zy_compensations.clear(),
            _ => {}
        }
    }

    // Calibrater.cmd_AXIS_TWIST_COMPENSATION_CALIBRATE
    fn at_cmd_calibrate(&mut self, gcmd: &GCodeCommand) -> CResult {
        let (probe_x_offset, probe_y_offset, _) = self.probe_offsets();
        let sample_count = gcmd.get_int("SAMPLE_COUNT", Some(Some(DEFAULT_SAMPLE_COUNT)), Check::NONE)?.unwrap();
        let axis = gcmd.get("AXIS", Some("X"))?.unwrap();
        // check for valid sample_count
        if sample_count < 2 {
            return Err(cerr("SAMPLE_COUNT to probe must be at least 2"));
        }
        // calculate the points we want to measure, returned as a list of tuples
        let mut bed_points = Vec::new();
        let c = self.at().c.clone();
        if axis == "X" {
            self.at_clear_compensations("X");
            let (Some(sx), Some(ex), Some(y)) = (c.calibrate_start_x, c.calibrate_end_x, c.calibrate_y) else {
                return Err(cerr("AXIS_TWIST_COMPENSATION for X axis requires\n                    calibrate_start_x, calibrate_end_x and calibrate_y\n                    to be defined\n                    "));
            };
            let x_axis_range = ex - sx;
            let interval_dist = x_axis_range / (sample_count - 1) as f64;
            for i in 0..sample_count {
                bed_points.push((sx + i as f64 * interval_dist, y));
            }
        } else if axis == "Y" {
            self.at_clear_compensations("Y");
            let (Some(x), Some(sy), Some(ey)) = (c.calibrate_x, c.calibrate_start_y, c.calibrate_end_y) else {
                return Err(cerr("AXIS_TWIST_COMPENSATION for Y axis requires\n                    calibrate_start_y, calibrate_end_y and calibrate_x\n                    to be defined\n                    "));
            };
            let y_axis_range = ey - sy;
            let interval_dist = y_axis_range / (sample_count - 1) as f64;
            for i in 0..sample_count {
                bed_points.push((x, sy + i as f64 * interval_dist));
            }
        } else {
            return Err(cerr("AXIS_TWIST_COMPENSATION_CALIBRATE: Invalid axis."));
        }
        // _calculate_test_points
        let test_points = bed_points.iter().map(|&(x, y)| (x - probe_x_offset, y - probe_y_offset)).collect();
        // verify no other manual probe is in progress
        self.verify_no_manual_probe()?;
        // begin calibration
        self.at().cal = Some(Calibration {
            gcmd: gcmd.clone(),
            test_points,
            bed_points,
            current_point_index: 0,
            results: Vec::new(),
            current_axis: axis,
            current_measured_z: 0.,
        });
        self.at_calibration()
    }

    fn at_cal(&mut self) -> &mut Calibration {
        self.at().cal.as_mut().expect("an axis twist calibration")
    }

    // Calibrater._move_helper(target_coordinates, override_speed=None)
    fn at_move(&mut self, target: [Option<f64>; 3]) -> CResult {
        let speed = if target[2].is_none() { self.at().c.speed } else { self.at().lift_speed };
        self.toolhead_manual_move(&target, speed)
    }

    // Calibrater._calibration
    fn at_calibration(&mut self) -> CResult {
        let (i, n, gcmd) = {
            let cal = self.at_cal();
            (cal.current_point_index, cal.test_points.len(), cal.gcmd.clone())
        };
        self.respond_info(&format!("AXIS_TWIST_COMPENSATION_CALIBRATE: Probing point {} of {}", i + 1, n), true);
        let hmz = self.at().c.horizontal_move_z;
        // horizontal_move_z (to prevent probe trigger or hitting bed)
        self.at_move([None, None, Some(hmz)])?;
        // move to point to probe
        let tp = self.at_cal().test_points[i];
        self.at_move([Some(tp.0), Some(tp.1), None])?;
        // probe the point
        let pos = self.run_single_probe(&gcmd)?;
        self.at_cal().current_measured_z = pos.bed_z;
        // horizontal_move_z (to prevent probe trigger or hitting bed)
        self.at_move([None, None, Some(hmz)])?;
        // move the nozzle over the position that was just probed
        let bp = self.at_cal().bed_points[i];
        self.at_move([Some(bp.0), Some(bp.1), None])?;
        // start the manual (nozzle) probe; the callback's is_end now
        let is_end = i == n - 1;
        self.manual_probe_helper(&gcmd, Finalize::AxisTwist(is_end))
    }

    /// Calibrater._manual_probe_callback_factory's callback(mpresult)
    pub fn at_manual_probe_callback(&mut self, mpresult: Option<ProbeResult>, is_end: bool) -> CResult {
        let Some(r) = mpresult else {
            // probe was cancelled
            self.respond_info("AXIS_TWIST_COMPENSATION_CALIBRATE: Probe cancelled, calibration aborted", true);
            return Ok(());
        };
        let cal = self.at_cal();
        let z_offset = cal.current_measured_z - r.bed_z;
        cal.results.push(z_offset);
        if is_end {
            // end of calibration
            self.at_finalize_calibration()
        } else {
            // move to next point
            self.at_cal().current_point_index += 1;
            self.at_calibration()
        }
    }

    // Calibrater._finalize_calibration
    fn at_finalize_calibration(&mut self) -> CResult {
        // calculate average of results
        let results = self.at_cal().results.clone();
        let avg = py::sum(&results) / results.len() as f64;
        // subtract average from each result
        let results: Vec<f64> = results.iter().map(|&x| avg - x).collect();
        self.at_cal().results = results.clone();
        // save the config
        let values_as_str = results.iter().map(|&x| py::fmt_f(x, 6)).collect::<Vec<_>>().join(", ");
        let (configname, axis) = (self.at().c.configname.clone(), self.at_cal().current_axis.clone());
        let c = self.at().c.clone();
        // str() of the configured points (None when unset)
        let s = |v: Option<f64>| v.map(py::repr).unwrap_or_else(|| "None".into());
        if axis == "X" {
            self.configfile_set(&configname, "z_compensations", &values_as_str);
            self.configfile_set(&configname, "compensation_start_x", &s(c.calibrate_start_x));
            self.configfile_set(&configname, "compensation_end_x", &s(c.calibrate_end_x));
            let c = &mut self.at().c;
            c.z_compensations = results.clone();
            c.compensation_start_x = c.calibrate_start_x;
            c.compensation_end_x = c.calibrate_end_x;
        } else if axis == "Y" {
            self.configfile_set(&configname, "zy_compensations", &values_as_str);
            self.configfile_set(&configname, "compensation_start_y", &s(c.calibrate_start_y));
            self.configfile_set(&configname, "compensation_end_y", &s(c.calibrate_end_y));
            let c = &mut self.at().c;
            c.zy_compensations = results.clone();
            c.compensation_start_y = c.calibrate_start_y;
            c.compensation_end_y = c.calibrate_end_y;
        }
        self.respond_info(
            "AXIS_TWIST_COMPENSATION state has been saved for the current session.  The SAVE_CONFIG command will update the printer config file and restart the printer.",
            true,
        );
        // output result
        self.respond_info(
            &format!(
                "AXIS_TWIST_COMPENSATION_CALIBRATE: Calibration complete, offsets: {}, mean z_offset: {}",
                repr_list(&results),
                py::fmt_f(avg, 6)
            ),
            true,
        );
        Ok(())
    }

    pub fn axis_twist_command(&mut self, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
        self.opt.axis_twist.as_ref()?;
        Some(match name {
            "AXIS_TWIST_COMPENSATION_CALIBRATE" => self.at_cmd_calibrate(gcmd),
            _ => return None,
        })
    }
}
