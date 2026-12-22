//! Batch hw: extras/z_tilt.py (ZTilt, ZAdjustHelper, ZAdjustStatus,
//! RetryHelper): Z_TILT_ADJUST probes the points through probe.rs's
//! ProbePointsHelper, fits the bed tilt (mathutil.solve_linear_equations,
//! shaper.rs) and moves the Z motors one at a time. The AD5X has one Z
//! motor, so klippy stops at connect (kiln-config's check); this runs
//! with a second Z stepper on the same MCU.

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::hw_probe::ZTilt as Config;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::py;
use kiln_motion::toolhead;
use kiln_motion::CommandError;
use kiln_serial::log;

use super::manual_probe::PointsFinalize;
use super::probe::ProbeResult;
use crate::gcode::{cerr, CResult};
use crate::load;
use crate::printer::Host;
use crate::pyval::PyVal;

/// z_tilt.ZTilt with its ZAdjustStatus and RetryHelper state
pub struct ZTilt {
    pub z_positions: Vec<Vec<f64>>,
    pub retries: i64,
    pub retry_tolerance_cfg: f64,
    pub probe_helper: kiln_config::modules::probe::ProbePoints,
    /// ZAdjustStatus.applied
    pub applied: bool,
    /// RetryHelper.start's values
    max_retries: i64,
    retry_tolerance: f64,
    current_retry: i64,
    previous: Option<f64>,
    increasing: i64,
}

// z_tilt.load_config (ZTilt.__init__)
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("z_tilt").load_config.unwrap())(p, config)?;
    let c = o.downcast_ref::<Config>().expect("z_tilt's shape");
    super::modules(p).borrow_mut().x.pkg_m2.z_tilt = Some(ZTilt {
        z_positions: c.z_positions.clone(),
        retries: c.retries,
        retry_tolerance_cfg: c.retry_tolerance,
        probe_helper: c.probe_helper.clone(),
        applied: false,
        max_retries: 0,
        retry_tolerance: 0.,
        current_retry: 0,
        previous: None,
        increasing: 0,
    });
    // ZAdjustStatus._motor_off
    load::on(p, "stepper_enable:motor_off", |h, _| {
        h.zt().applied = false;
        Ok(())
    });
    load::ported(p, &["Z_TILT_ADJUST"])?;
    Ok(o)
}

/// Python's repr of a list of manual_probe.ProbeResult namedtuples
#[optimize(size)]
fn repr_results(positions: &[ProbeResult]) -> String {
    let items: Vec<String> = positions
        .iter()
        .map(|p| {
            format!(
                "probe_result(bed_x={}, bed_y={}, bed_z={}, test_x={}, test_y={}, test_z={})",
                py::repr(p.bed_x),
                py::repr(p.bed_y),
                py::repr(p.bed_z),
                py::repr(p.test_x),
                py::repr(p.test_y),
                py::repr(p.test_z)
            )
        })
        .collect();
    format!("[{}]", items.join(", "))
}

impl Host {
    #[optimize(size)]
    fn zt(&mut self) -> &mut ZTilt {
        self.pkg_m2.z_tilt.as_mut().expect("z_tilt")
    }

    /// ZTilt.get_status (ZAdjustStatus's)
    #[optimize(size)]
    pub fn z_tilt_status(&mut self) -> PyVal {
        PyVal::dict(vec![("applied", PyVal::Bool(self.zt().applied))])
    }

    // ZTilt.cmd_Z_TILT_ADJUST
    #[optimize(size)]
    pub fn cmd_z_tilt_adjust(&mut self, gcmd: &GCodeCommand) -> CResult {
        self.zt().applied = false;
        // RetryHelper.start
        let (def_retries, def_tol) = (self.zt().retries, self.zt().retry_tolerance_cfg);
        let max_retries = gcmd
            .get_int("RETRIES", Some(Some(def_retries as i128)), Check { minval: Some(Num::I(0)), maxval: Some(Num::I(30)), ..Check::NONE })?
            .unwrap();
        let retry_tolerance = gcmd
            .get_float("RETRY_TOLERANCE", Some(Some(def_tol)), Check { minval: Some(Num::F(0.0)), maxval: Some(Num::F(1.0)), ..Check::NONE })?
            .unwrap();
        let z = self.zt();
        z.max_retries = py::int_to_i64(max_retries);
        z.retry_tolerance = retry_tolerance;
        z.current_retry = 0;
        z.previous = None;
        z.increasing = 0;
        let helper = self.zt().probe_helper.clone();
        self.probe_points_start_r(&helper, false, gcmd, PointsFinalize::Retry(|h, positions, lift_speed| h.z_tilt_probe_finalize(&positions, lift_speed)))
    }

    // ZTilt.probe_finalize: Ok(false) is "retry"
    #[optimize(size)]
    fn z_tilt_probe_finalize(&mut self, positions: &[ProbeResult], speed: f64) -> Result<bool, CommandError> {
        // Setup for coordinate descent analysis
        log::info(&format!("Calculating bed tilt with: {}", repr_results(positions)));
        let mut eqs = Vec::new();
        let mut ans = Vec::new();
        for pos in positions {
            eqs.push(vec![1., pos.bed_x, pos.bed_y]);
            ans.push(vec![pos.bed_z]);
        }
        let res = crate::shaper::solve_linear_equations(&eqs, &ans, true).ok_or_else(|| crate::gcode::internal("TypeError: 'NoneType' object is not subscriptable"))?;
        let z_adjust = res[0][0];
        let x_adjust = res[1][0];
        let y_adjust = res[2][0];
        log::info(&format!(
            "Calculated bed tilt parameters: x_adjust={} y_adjust={} z_adjust={}",
            py::fmt_f(x_adjust, 6),
            py::fmt_f(y_adjust, 6),
            py::fmt_f(z_adjust, 6)
        ));
        // Apply the calculated offsets
        let adjustments: Vec<f64> = self.zt().z_positions.iter().map(|xy| xy[0] * x_adjust + xy[1] * y_adjust + z_adjust).collect();
        self.z_adjust_steppers(&adjustments, speed)?;
        let z: Vec<f64> = positions.iter().map(|p| p.bed_z).collect();
        let done = self.z_tilt_check_retry(&z)?;
        if done {
            // ZAdjustStatus.check_retry_result
            self.zt().applied = true;
        }
        Ok(done)
    }

    // RetryHelper.check_increase
    #[optimize(size)]
    fn z_tilt_check_increase(&mut self, error: f64) -> bool {
        let z = self.zt();
        if z.previous.is_some_and(|p| py::truthy(p) && error > p + 0.0000001) {
            z.increasing += 1;
        } else if z.increasing > 0 {
            z.increasing -= 1;
        }
        z.previous = Some(error);
        z.increasing > 1
    }

    // RetryHelper.check_retry: Ok(true) "done", Ok(false) "retry"
    #[optimize(size)]
    fn z_tilt_check_retry(&mut self, z_positions: &[f64]) -> Result<bool, CommandError> {
        if self.zt().max_retries == 0 {
            return Ok(true);
        }
        let error = py::round_ndigits(py::max_of(z_positions) - py::min_of(z_positions), 6);
        let z = self.zt();
        let msg = format!(
            "Retries: {}/{} Probed points range: {} tolerance: {}",
            z.current_retry,
            z.max_retries,
            py::fmt_f(error, 6),
            py::fmt_f(z.retry_tolerance, 6)
        );
        self.respond_info(&msg, true);
        if self.z_tilt_check_increase(error) {
            return Err(cerr("Retries aborting: Probed points range is increasing. "));
        }
        let z = self.zt();
        if error <= z.retry_tolerance {
            return Ok(true);
        }
        z.current_retry += 1;
        if z.current_retry > z.max_retries {
            return Err(cerr("Too many retries"));
        }
        Ok(false)
    }

    /// The toolhead's Z steppers (ZAdjustHelper.z_steppers: kin.get_steppers()
    /// with is_active_axis('z'), the Z rail's)
    #[optimize(size)]
    fn z_tilt_steppers(&self) -> Vec<usize> {
        self.rails.get(2).map(|r| r.steppers.clone()).unwrap_or_default()
    }

    #[optimize(size)]
    fn z_set_trapq(&mut self, s: usize, toolhead: bool) {
        let mut w = self.w.borrow_mut();
        let tq = if toolhead { Some(w.trapqs[self.mh.th.trapq.0].clone()) } else { None };
        w.steppers[s].set_trapq(tq);
    }

    // ZAdjustHelper.adjust_steppers
    #[optimize(size)]
    fn z_adjust_steppers(&mut self, adjustments: &[f64], speed: f64) -> CResult {
        let z_steppers = self.z_tilt_steppers();
        let mut curpos = self.mh.th.get_position();
        // Report on movements
        let stepstrs: Vec<String> = {
            let w = self.w.borrow();
            z_steppers.iter().zip(adjustments).map(|(&s, a)| format!("{} = {}", w.steppers[s].name, py::fmt_f(*a, 6))).collect()
        };
        let msg = format!("Making the following Z adjustments:\n{}", stepstrs.join("\n"));
        self.respond_info(&msg, true);
        // Disable Z stepper movements
        toolhead::flush_step_generation(self)?;
        for &s in &z_steppers {
            self.z_set_trapq(s, false);
        }
        // Move each z stepper (sorted from lowest to highest) until they match
        let mut positions: Vec<(f64, usize)> = adjustments.iter().zip(&z_steppers).map(|(a, &s)| (-a, s)).collect();
        kiln_py::sort_by(&mut positions, |a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        let (first_stepper_offset, _) = positions[0];
        let z_low = curpos[2] - first_stepper_offset;
        for i in 0..positions.len() - 1 {
            let (_, stepper) = positions[i];
            let (next_stepper_offset, _) = positions[i + 1];
            toolhead::flush_step_generation(self)?;
            self.z_set_trapq(stepper, true);
            curpos[2] = z_low + next_stepper_offset;
            let r = toolhead::move_to(self, &curpos, speed).and_then(|_| self.toolhead_set_position([curpos[0], curpos[1], curpos[2]], ""));
            if let Err(e) = r {
                log::exception("ZAdjustHelper adjust_steppers", "CommandError", &e.0);
                toolhead::flush_step_generation(self)?;
                for &s in &z_steppers {
                    self.z_set_trapq(s, true);
                }
                return Err(e);
            }
        }
        // Z should now be level - do final cleanup
        let (_, last_stepper) = positions[positions.len() - 1];
        toolhead::flush_step_generation(self)?;
        self.z_set_trapq(last_stepper, true);
        curpos[2] += first_stepper_offset;
        self.toolhead_set_position([curpos[0], curpos[1], curpos[2]], "")
    }
}
