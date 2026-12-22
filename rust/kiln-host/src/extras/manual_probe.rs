//! extras/manual_probe.py at the pin: ManualProbe (MANUAL_PROBE,
//! Z_ENDSTOP_CALIBRATE, Z_OFFSET_APPLY_ENDSTOP, its status) and
//! ManualProbeHelper (ACCEPT, NEXT, ABORT, TESTZ, registered while a
//! manual probe runs), with its three other users: probe.py's
//! PROBE_CALIBRATE (ProbeCommandHelper.cmd_PROBE_CALIBRATE) and
//! ProbePointsHelper's manual probing (bed_mesh's and screws_tilt_adjust's
//! METHOD=manual, or no probe). Stage 7 package U2.
//!
//! The helper's state is pkg_u2's (one helper at a time: a second one
//! fails verify_no_manual_probe while ACCEPT is registered). Batch hw:
//! AutoProbeHelper (MANUAL_METHOD=tap, the method a probe_eddy_current
//! registers: eddy.rs; any other method, or "tap" without one, is
//! klippy's "Not supported manual method"). Not ported: delta printers'
//! Z_OFFSET_APPLY_ENDSTOP (kiln-host has no delta kinematics).

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::probe as sprobe;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::py;

use super::probe::{create_probe_result, ProbeResult};
use crate::gcode::{cerr, internal, CResult};
use crate::load;
use crate::printer::Host;
use crate::pyval::PyVal;

/// manual_probe.Z_BOB_MINIMUM, BISECT_MAX
const Z_BOB_MINIMUM: f64 = 0.500;
const BISECT_MAX: f64 = 0.200;

/// The helper's finalize_callback
#[derive(Clone, Copy, Debug)]
pub enum Finalize {
    /// ManualProbe.manual_probe_finalize
    ManualProbe,
    /// ManualProbe.z_endstop_finalize
    ZEndstop,
    /// ProbeCommandHelper.probe_calibrate_finalize with its
    /// probe_calibrate_info (ppos, offsets)
    ProbeCalibrate(ProbeResult, (f64, f64, f64)),
    /// ProbePointsHelper._manual_probe_finalize (pkg_u2's points)
    Points,
    /// stage 15: axis_twist_compensation's Calibrater callback (is_end)
    AxisTwist(bool),
    /// batch hw: EddyCalibrationTool.post_manual_probe (eddy.rs)
    EddyCalibrate,
    /// TemperatureProbe._manual_probe_finalize of pkg_hw2.tps[i]
    /// (hw2_tprobe.rs)
    TempProbe(usize),
}

/// manual_probe.AutoProbeHelper (batch hw: the "tap" method)
pub struct AutoProbe {
    gcmd: GCodeCommand,
    pos: Option<ProbeResult>,
    finalize: Finalize,
}

/// manual_probe.ManualProbeHelper
pub struct Helper {
    finalize: Finalize,
    speed: f64,
    past_positions: Vec<f64>,
    last_toolhead_pos: Option<Vec<f64>>,
    last_kinematics_pos: [f64; 3],
    start_position: Vec<f64>,
}

/// ProbePointsHelper's finalize_callback: one that never asks for a
/// "retry", or (batch hw: z_tilt) one that can (Ok(false)) and reads
/// get_lift_speed()
#[derive(Clone, Copy)]
pub enum PointsFinalize {
    Plain(fn(&mut Host, Vec<ProbeResult>) -> CResult),
    Retry(fn(&mut Host, Vec<ProbeResult>, f64) -> Result<bool, kiln_motion::CommandError>),
}

impl PointsFinalize {
    /// _invoke_callback's result: done (true) or "retry"
    #[optimize(size)]
    pub fn call(self, h: &mut Host, results: Vec<ProbeResult>, lift_speed: f64) -> Result<bool, kiln_motion::CommandError> {
        match self {
            PointsFinalize::Plain(f) => f(h, results).map(|_| true),
            PointsFinalize::Retry(f) => f(h, results, lift_speed),
        }
    }
}

/// ProbePointsHelper's manual probing state (manual_results), with the
/// helper's config and its finalize_callback
pub struct Points {
    helper: sprobe::ProbePoints,
    use_offsets: bool,
    finalize: PointsFinalize,
    horizontal_move_z: f64,
    manual_results: Vec<ProbeResult>,
}

/// ManualProbe.status: None is reset_status's; else z_position and the
/// lower and upper positions tested
pub type Status = Option<(f64, Option<f64>, Option<f64>)>;

// manual_probe.load_config (ManualProbe.__init__)
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("manual_probe").load_config.unwrap())(p, config)?;
    load::ported(p, &["MANUAL_PROBE"])?;
    let mp = o.downcast_ref::<sprobe::ManualProbe>().expect("manual_probe shape");
    if mp.z_position_endstop.is_some() {
        load::ported(p, &["Z_ENDSTOP_CALIBRATE", "Z_OFFSET_APPLY_ENDSTOP"])?;
    }
    Ok(o)
}

/// ManualProbe.get_status
#[optimize(size)]
pub fn status(st: &Status) -> PyVal {
    let opt = |v: Option<f64>| v.map(PyVal::Float).unwrap_or(PyVal::None);
    let (active, z, lower, upper) = match *st {
        None => (false, PyVal::None, PyVal::None, PyVal::None),
        Some((z, lo, up)) => (true, PyVal::Float(z), opt(lo), opt(up)),
    };
    PyVal::dict(vec![("is_active", PyVal::Bool(active)), ("z_position", z), ("z_position_lower", lower), ("z_position_upper", upper)])
}

/// bisect.bisect_left(pp, z)
#[optimize(size)]
fn bisect_left(pp: &[f64], z: f64) -> usize {
    pp.partition_point(|&v| v < z)
}

/// report_z_status's lower and upper neighbours of z_pos in the tested
/// positions (indexes into pp)
#[optimize(size)]
fn neighbours(pp: &[f64], z_pos: f64) -> (Option<f64>, Option<f64>) {
    let mut next_pos = bisect_left(pp, z_pos);
    let prev_pos = next_pos as isize - 1;
    if next_pos < pp.len() && pp[next_pos] == z_pos {
        next_pos += 1;
    }
    let prev = (prev_pos >= 0).then(|| pp[prev_pos as usize]);
    let next = (next_pos < pp.len()).then(|| pp[next_pos]);
    (prev, next)
}

/// cmd_TESTZ's next position from the Z request (after z_pos was
/// inserted at insert_pos); None: a number (gcmd.get_float("Z"))
#[optimize(size)]
fn bisect_target(pp: &[f64], insert_pos: usize, z_pos: f64, req: &str) -> Option<f64> {
    if req == "+" || req == "++" {
        let mut check_z = 9999999999999.9;
        if insert_pos + 1 < pp.len() {
            check_z = pp[insert_pos + 1];
        }
        if req == "+" {
            check_z = (check_z + z_pos) / 2.;
        }
        return Some(py::min2(check_z, z_pos + BISECT_MAX));
    }
    if req == "-" || req == "--" {
        let mut check_z = -9999999999999.9;
        if insert_pos > 0 {
            check_z = pp[insert_pos - 1];
        }
        if req == "-" {
            check_z = (check_z + z_pos) / 2.;
        }
        return Some(py::max2(check_z, z_pos - BISECT_MAX));
    }
    None
}

const HELPER_COMMANDS: [(&str, Option<&str>); 4] = [
    ("ACCEPT", Some("Accept the current Z position")),
    ("NEXT", None),
    ("ABORT", Some("Abort manual Z probing tool")),
    ("TESTZ", Some("Move to new Z height")),
];

impl Host {
    #[optimize(size)]
    fn mp_helper(&mut self) -> &mut Helper {
        self.pkg_u2.helper.as_mut().expect("a manual probe helper")
    }

    /// gcode.register_command(cmd, handler, desc) at run time
    #[optimize(size)]
    pub(crate) fn mp_register(&mut self, cmd: &'static str, desc: Option<&str>) -> CResult {
        let sh = self.printer.shared.clone();
        self.printer.gcode.register_command(&sh, cmd, false, false).map_err(|e| internal(e.msg))?;
        self.printer.gcode.set_handler(cmd, Cmd::Ported(cmd)).map_err(|e| internal(e.msg))?;
        if let Some(d) = desc {
            self.printer.gcode.set_help(cmd, d);
        }
        Ok(())
    }

    /// gcode.register_command(cmd, None)
    #[optimize(size)]
    pub(crate) fn mp_unregister(&mut self, cmd: &str) {
        let sh = self.printer.shared.clone();
        // removing never fails
        let _ = self.printer.gcode.register_command(&sh, cmd, true, false);
    }

    // manual_probe.verify_no_manual_probe (register_command('ACCEPT',
    // 'dummy') fails while a helper has it; then ACCEPT is removed again:
    // nothing changes)
    #[optimize(size)]
    pub fn verify_no_manual_probe(&mut self) -> CResult {
        if self.printer.gcode.ready.contains("ACCEPT") {
            return Err(cerr("Already in a manual Z probe. Use ABORT to abort it."));
        }
        Ok(())
    }

    // ManualProbeHelper.__init__
    #[optimize(size)]
    pub fn manual_probe_helper(&mut self, gcmd: &GCodeCommand, finalize: Finalize) -> CResult {
        let speed = gcmd.get_float("SPEED", Some(Some(5.)), Check::NONE)?.unwrap();
        // Register commands
        self.verify_no_manual_probe()?;
        let method = gcmd.get("MANUAL_METHOD", Some("manual"))?.unwrap();
        if method != "manual" {
            // ManualProbe.get_manual_method: probe_eddy_current's "tap"
            if method != "tap" || !self.is_eddy() {
                return Err(cerr("Not supported manual method"));
            }
            // AutoProbeHelper.__init__ and reactor.register_callback
            self.pkg_u2.auto = Some(AutoProbe { gcmd: gcmd.clone(), pos: None, finalize });
            self.mp_register("NEXT", None)?;
            self.mp_register("ACCEPT", None)?;
            self.reactor.register_callback("AutoProbeHelper.callback", |h: &mut Host, _| h.mp_auto_callback(), kiln_reactor::NOW);
            return Ok(());
        }
        self.pkg_u2.helper = Some(Helper {
            finalize,
            speed,
            past_positions: Vec::new(),
            last_toolhead_pos: None,
            last_kinematics_pos: [0.; 3],
            start_position: Vec::new(),
        });
        for (cmd, desc) in HELPER_COMMANDS {
            self.mp_register(cmd, desc)?;
        }
        self.respond_info("Starting manual Z probe. Use TESTZ to adjust position.\nFinish with ACCEPT or ABORT command.", true);
        let start = self.mh.th.get_position();
        self.mp_helper().start_position = start;
        self.mp_report_z_status(false, 0.)
    }

    // ManualProbeHelper.get_kinematics_pos
    #[optimize(size)]
    fn mp_get_kinematics_pos(&mut self) -> Result<[f64; 3], kiln_motion::CommandError> {
        let toolhead_pos = self.mh.th.get_position();
        if self.mp_helper().last_toolhead_pos.as_ref() == Some(&toolhead_pos) {
            return Ok(self.mp_helper().last_kinematics_pos);
        }
        kiln_motion::toolhead::flush_step_generation(self)?;
        // kin.calc_position({s.get_name(): s.get_commanded_position()}):
        // the rails' positions by rail name
        let kin_pos = {
            let w = self.w.borrow();
            let mut rail_pos = [0.; 3];
            for (i, r) in self.rails.iter().enumerate().take(3) {
                let s = w.stepper_by_name(&r.name).expect("a rail's stepper has its name");
                rail_pos[i] = w.steppers[s].get_commanded_position();
            }
            self.mh.th.kin.calc_position(rail_pos)
        };
        let hp = self.mp_helper();
        hp.last_toolhead_pos = Some(toolhead_pos);
        hp.last_kinematics_pos = kin_pos;
        Ok(kin_pos)
    }

    // ManualProbeHelper.move_z
    #[optimize(size)]
    fn mp_move_z(&mut self, z_pos: f64) -> CResult {
        let curpos = self.mh.th.get_position();
        let speed = self.mp_helper().speed;
        let r = (|| {
            let z_bob_pos = z_pos + Z_BOB_MINIMUM;
            if curpos[2] < z_bob_pos {
                self.toolhead_manual_move(&[None, None, Some(z_bob_pos)], speed)?;
            }
            self.toolhead_manual_move(&[None, None, Some(z_pos)], speed)
        })();
        if let Err(e) = r {
            self.mp_finalize(false)?;
            return Err(e);
        }
        Ok(())
    }

    // ManualProbeHelper.report_z_status
    #[optimize(size)]
    fn mp_report_z_status(&mut self, warn_no_change: bool, prev_pos: f64) -> CResult {
        // Get position
        let kin_pos = self.mp_get_kinematics_pos()?;
        let z_pos = kin_pos[2];
        if warn_no_change && z_pos == prev_pos {
            self.respond_info("WARNING: No change in position (reached stepper resolution)", true);
        }
        // Find recent positions that were tested
        let (prev, next) = neighbours(&self.mp_helper().past_positions, z_pos);
        let s = |v: Option<f64>| v.map(|v| py::fmt_f(v, 3)).unwrap_or_else(|| "??????".into());
        let (prev_str, next_str) = (s(prev), s(next));
        self.pkg_u2.status = Some((z_pos, prev, next));
        // Find recent positions
        self.respond_info(&format!("Z position: {prev_str} --> {} <-- {next_str}", py::fmt_f(z_pos, 3)), true);
        Ok(())
    }

    // ManualProbeHelper.cmd_ACCEPT (NEXT too)
    #[optimize(size)]
    fn mp_cmd_accept(&mut self) -> CResult {
        let pos = self.mh.th.get_position();
        let start_pos = self.mp_helper().start_position.clone();
        if pos[..2] != start_pos[..2] || pos[2] >= start_pos[2] {
            self.respond_info("Manual probe failed! Use TESTZ commands to position the\nnozzle prior to running ACCEPT.", true);
            return self.mp_finalize(false);
        }
        self.mp_finalize(true)
    }

    // ManualProbeHelper.cmd_TESTZ
    #[optimize(size)]
    fn mp_cmd_testz(&mut self, gcmd: &GCodeCommand) -> CResult {
        // Store current position for later reference
        let kin_pos = self.mp_get_kinematics_pos()?;
        let z_pos = kin_pos[2];
        let pp = &mut self.mp_helper().past_positions;
        let insert_pos = bisect_left(pp, z_pos);
        if insert_pos >= pp.len() || pp[insert_pos] != z_pos {
            pp.insert(insert_pos, z_pos);
        }
        // Determine next position to move to
        let req = gcmd.get("Z", None)?.unwrap();
        let next_z_pos = match bisect_target(&self.mp_helper().past_positions, insert_pos, z_pos, &req) {
            Some(z) => z,
            None => z_pos + gcmd.get_float("Z", None, Check::NONE)?.unwrap(),
        };
        // Move to given position and report it
        self.mp_move_z(next_z_pos)?;
        self.mp_report_z_status(next_z_pos != z_pos, z_pos)
    }

    // AutoProbeHelper.callback (errors were reported by run_script)
    #[optimize(size)]
    fn mp_auto_callback(&mut self) {
        for cmd in ["NEXT", "ACCEPT"] {
            if let Err(e) = self.run_script(cmd)
                && crate::gcode::is_internal(&e)
            {
                super::lis2dw::unhandled(&e);
            }
        }
    }

    // AutoProbeHelper.cmd_next
    #[optimize(size)]
    fn mp_auto_next(&mut self) -> CResult {
        self.mp_unregister("NEXT");
        let gcmd = self.pkg_u2.auto.as_ref().expect("an AutoProbeHelper").gcmd.clone();
        let pos = self.eddy_manual_probe_via_tap(&gcmd)?;
        self.pkg_u2.auto.as_mut().expect("an AutoProbeHelper").pos = Some(pos);
        Ok(())
    }

    // AutoProbeHelper.cmd_accept
    #[optimize(size)]
    fn mp_auto_accept(&mut self) -> CResult {
        self.mp_unregister("ACCEPT");
        let a = self.pkg_u2.auto.take().expect("an AutoProbeHelper");
        self.mp_call_finalize(a.finalize, a.pos)
    }

    // ManualProbeHelper.finalize
    #[optimize(size)]
    fn mp_finalize(&mut self, success: bool) -> CResult {
        self.pkg_u2.status = None;
        for (cmd, _) in HELPER_COMMANDS {
            self.mp_unregister(cmd);
        }
        let mut mpresult = None;
        if success {
            let kin_pos = self.mp_get_kinematics_pos()?;
            mpresult = Some(create_probe_result(&kin_pos, (0., 0., 0.)));
        }
        let finalize = self.pkg_u2.helper.take().expect("a manual probe helper").finalize;
        self.mp_call_finalize(finalize, mpresult)
    }

    /// The helper's finalize_callback(mpresult)
    #[optimize(size)]
    fn mp_call_finalize(&mut self, finalize: Finalize, mpresult: Option<ProbeResult>) -> CResult {
        match finalize {
            Finalize::ManualProbe => self.mp_manual_probe_finalize(mpresult),
            Finalize::ZEndstop => self.mp_z_endstop_finalize(mpresult),
            Finalize::ProbeCalibrate(ppos, offsets) => self.mp_probe_calibrate_finalize(mpresult, ppos, offsets),
            Finalize::Points => self.mp_points_finalize(mpresult),
            Finalize::AxisTwist(is_end) => self.at_manual_probe_callback(mpresult, is_end),
            Finalize::EddyCalibrate => self.eddy_post_manual_probe(mpresult),
            Finalize::TempProbe(i) => self.tp_manual_probe_finalize(i, mpresult),
        }
    }

    /// The manual_probe object's config (its shape)
    #[optimize(size)]
    fn mp_object(&self) -> (Option<f64>, Option<String>) {
        let o = self.printer.lookup_object_opt("manual_probe");
        let mp = o.as_ref().and_then(|o| o.downcast_ref::<sprobe::ManualProbe>());
        mp.map(|m| (m.z_position_endstop, m.z_endstop_config_name.clone())).unwrap_or((None, None))
    }

    // ManualProbe.manual_probe_finalize
    #[optimize(size)]
    fn mp_manual_probe_finalize(&mut self, mpresult: Option<ProbeResult>) -> CResult {
        if let Some(r) = mpresult {
            self.respond_info(&format!("Z position is {}", py::fmt_f(r.bed_z, 3)), true);
        }
        Ok(())
    }

    // ManualProbe.z_endstop_finalize
    #[optimize(size)]
    fn mp_z_endstop_finalize(&mut self, mpresult: Option<ProbeResult>) -> CResult {
        let Some(r) = mpresult else { return Ok(()) };
        let (Some(endstop), Some(name)) = self.mp_object() else { return Ok(()) };
        let z_pos = endstop - r.bed_z;
        self.respond_info(
            &format!(
                "{name}: position_endstop: {}\nThe SAVE_CONFIG command will update the printer config file\nwith the above and restart the printer.",
                py::fmt_f(z_pos, 3)
            ),
            true,
        );
        self.configfile_set(&name, "position_endstop", &py::fmt_f(z_pos, 3));
        Ok(())
    }

    // ManualProbe.cmd_Z_OFFSET_APPLY_ENDSTOP
    #[optimize(size)]
    fn mp_cmd_z_offset_apply_endstop(&mut self) -> CResult {
        let offset = self.mh.gm.homing_position[2];
        let (Some(endstop), Some(name)) = self.mp_object() else { return Ok(()) };
        if offset == 0. {
            self.respond_info("Nothing to do: Z Offset is 0", true);
            return Ok(());
        }
        let new_calibrate = endstop - offset;
        self.respond_info(
            &format!(
                "{name}: position_endstop: {}\nThe SAVE_CONFIG command will update the printer config file\nwith the above and restart the printer.",
                py::fmt_f(new_calibrate, 3)
            ),
            true,
        );
        self.configfile_set(&name, "position_endstop", &py::fmt_f(new_calibrate, 3));
        Ok(())
    }

    // ProbeCommandHelper.cmd_PROBE_CALIBRATE
    #[optimize(size)]
    fn mp_cmd_probe_calibrate(&mut self, gcmd: &GCodeCommand) -> CResult {
        self.verify_no_manual_probe()?;
        let params = self.probe_params(gcmd)?;
        // Perform initial probe
        let ppos = self.run_single_probe(gcmd)?;
        // Move away from the bed
        let mut curpos = self.mh.th.get_position();
        curpos[2] += 5.;
        let coord = |c: &[f64]| c.iter().map(|&v| Some(v)).collect::<Vec<_>>();
        self.toolhead_manual_move(&coord(&curpos), params.lift_speed)?;
        // Move the nozzle over the probe point
        curpos[0] = ppos.bed_x;
        curpos[1] = ppos.bed_y;
        self.toolhead_manual_move(&coord(&curpos), params.probe_speed)?;
        // Start manual probe
        let offsets = self.probe_offsets_of(gcmd)?;
        self.manual_probe_helper(gcmd, Finalize::ProbeCalibrate(ppos, offsets))
    }

    // ProbeCommandHelper.probe_calibrate_finalize
    #[optimize(size)]
    fn mp_probe_calibrate_finalize(&mut self, mpresult: Option<ProbeResult>, ppos: ProbeResult, offsets: (f64, f64, f64)) -> CResult {
        let Some(r) = mpresult else { return Ok(()) };
        let z_offset = offsets.2 - r.bed_z + ppos.bed_z;
        let name = self.probe_name();
        self.respond_info(
            &format!(
                "{name}: z_offset: {}\nThe SAVE_CONFIG command will update the printer config file\nwith the above and restart the printer.",
                py::fmt_f(z_offset, 3)
            ),
            true,
        );
        self.configfile_set(&name, "z_offset", &py::fmt_f(z_offset, 3));
        Ok(())
    }

    /// ProbePointsHelper.start_probe's manual branch (after its
    /// verify_no_manual_probe and HORIZONTAL_MOVE_Z): lift_speed is the
    /// helper's speed, probe_offsets (0, 0, 0)
    #[optimize(size)]
    pub fn probe_points_manual(
        &mut self,
        helper: &sprobe::ProbePoints,
        use_offsets: bool,
        horizontal_move_z: f64,
        finalize: PointsFinalize,
    ) -> CResult {
        self.pkg_u2.points =
            Some(Points { helper: helper.clone(), use_offsets, finalize, horizontal_move_z, manual_results: Vec::new() });
        self.mp_points_start()
    }

    // ProbePointsHelper._manual_probe_start
    #[optimize(size)]
    fn mp_points_start(&mut self) -> CResult {
        let pt = self.pkg_u2.points.as_ref().expect("manual probe points");
        // _raise_tool(not manual_results): lift_speed is speed here
        let (hmz, speed) = (pt.horizontal_move_z, pt.helper.speed);
        self.toolhead_manual_move(&[None, None, Some(hmz)], speed)?;
        let pt = self.pkg_u2.points.as_ref().unwrap();
        let mut n = pt.manual_results.len();
        if n >= pt.helper.probe_points.len() {
            // _invoke_callback: flush the lookahead queue first
            let (finalize, results) = (pt.finalize, pt.manual_results.clone());
            self.mh.th.get_last_move_time();
            if finalize.call(self, results, speed)? {
                return Ok(());
            }
            // Caller wants a "retry" - clear results and restart probing
            self.pkg_u2.points.as_mut().unwrap().manual_results.clear();
            n = 0;
        }
        let pt = self.pkg_u2.points.as_ref().unwrap();
        // _move_next(len(manual_results)): probe_offsets are (0, 0, 0)
        let mut nextpos = pt.helper.probe_points[n].clone();
        if pt.use_offsets {
            nextpos[0] -= 0.;
            nextpos[1] -= 0.;
        }
        let coord: Vec<Option<f64>> = nextpos.iter().map(|&v| Some(v)).collect();
        self.toolhead_manual_move(&coord, speed)?;
        let gcmd = Host::create_gcode_command("", "", Vec::new());
        self.manual_probe_helper(&gcmd, Finalize::Points)
    }

    // ProbePointsHelper._manual_probe_finalize
    #[optimize(size)]
    fn mp_points_finalize(&mut self, mpresult: Option<ProbeResult>) -> CResult {
        let Some(r) = mpresult else { return Ok(()) };
        self.pkg_u2.points.as_mut().expect("manual probe points").manual_results.push(r);
        self.mp_points_start()
    }
}

/// manual_probe's commands and the helper's (pkg_u2::command)
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    Some(match name {
        // ManualProbe.cmd_MANUAL_PROBE, cmd_Z_ENDSTOP_CALIBRATE
        "MANUAL_PROBE" => h.manual_probe_helper(gcmd, Finalize::ManualProbe),
        "Z_ENDSTOP_CALIBRATE" => h.manual_probe_helper(gcmd, Finalize::ZEndstop),
        "Z_OFFSET_APPLY_ENDSTOP" => h.mp_cmd_z_offset_apply_endstop(),
        "PROBE_CALIBRATE" => h.mp_cmd_probe_calibrate(gcmd),
        "NEXT" if h.pkg_u2.auto.is_some() => h.mp_auto_next(),
        "ACCEPT" if h.pkg_u2.auto.is_some() => h.mp_auto_accept(),
        "ACCEPT" | "NEXT" if h.pkg_u2.helper.is_some() => h.mp_cmd_accept(),
        // ManualProbeHelper.cmd_ABORT
        "ABORT" if h.pkg_u2.helper.is_some() => h.mp_finalize(false),
        "TESTZ" if h.pkg_u2.helper.is_some() => h.mp_cmd_testz(gcmd),
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    // ManualProbe.reset_status / report_z_status: keys in klippy's order
    #[test]
    #[optimize(size)]
    fn status_shape() {
        let j = crate::pyval::json_dumps_compact(&status(&None)).unwrap();
        assert_eq!(j, "{\"is_active\":false,\"z_position\":null,\"z_position_lower\":null,\"z_position_upper\":null}");
        let j = crate::pyval::json_dumps_compact(&status(&Some((0.25, None, Some(0.5))))).unwrap();
        assert_eq!(j, "{\"is_active\":true,\"z_position\":0.25,\"z_position_lower\":null,\"z_position_upper\":0.5}");
    }

    // report_z_status and cmd_TESTZ's bisection, against values printed
    // by CPython with manual_probe.py's code
    #[test]
    #[optimize(size)]
    fn bisection_as_python() {
        let pp = [-0.1, 0.2, 0.5];
        assert_eq!(neighbours(&pp, 0.2), (Some(-0.1), Some(0.5)));
        assert_eq!(neighbours(&pp, 0.3), (Some(0.2), Some(0.5)));
        assert_eq!(neighbours(&pp, -0.5), (None, Some(-0.1)));
        assert_eq!(neighbours(&pp, 0.5), (Some(0.2), None));
        assert_eq!(neighbours(&[], 1.), (None, None));
        // pp = [0.0, 0.0875, 0.3]; z at 0.0875 (index 1)
        let pp = [0.0, 0.0875, 0.3];
        assert_eq!(bisect_target(&pp, 1, 0.0875, "+"), Some(0.19374999999999998));
        assert_eq!(bisect_target(&pp, 1, 0.0875, "++"), Some(0.2875));
        assert_eq!(bisect_target(&pp, 1, 0.0875, "-"), Some(0.04375));
        assert_eq!(bisect_target(&pp, 1, 0.0875, "--"), Some(0.0));
        // nothing above or below: BISECT_MAX
        assert_eq!(bisect_target(&[1.], 0, 1., "+"), Some(1.2));
        assert_eq!(bisect_target(&[1.], 0, 1., "-"), Some(0.8));
        assert_eq!(bisect_target(&[1.], 0, 1., "0.1"), None);
    }
}
