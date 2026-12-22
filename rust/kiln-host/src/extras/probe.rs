//! extras/probe.py: PrinterProbe with its helpers (ProbeOffsetsHelper,
//! ProbeParameterHelper, ProbeEndstopWrapper, DescendToEndstopHelper,
//! LookupZSteppers, SampleAveragingHelper, ProbeCommandHelper: QUERY_PROBE,
//! PROBE, PROBE_ACCURACY, Z_OFFSET_APPLY_PROBE), ProbePointsHelper's
//! automatic probing (bed_mesh's and screws_tilt_adjust's), and
//! manual_probe.py's ProbeResult. The probe's pin is an M1 endstop
//! (`pkg_m1.endstops`), its moves M1's `probing_move`.
//!
//! In batch mode every probing move "triggers" at its end (M1: the trigger
//! completes in wait_end): each probe reads z_min_position less the
//! halted steps, and QUERY_PROBE reads 0.
//!
//! PROBE_CALIBRATE and ProbePointsHelper's manual probing are stage 7
//! U2's (manual_probe.rs). Batch hw: probe:z_virtual_endstop homing
//! (homing.rs's do_home_z_via_probe, through this probe's session), the
//! bltouch probe (bltouch.rs) and probe_eddy_current's (eddy.rs: the
//! descend, tap and scan sessions; no PROBE_CALIBRATE). probe:update_results'
//! handler is axis_twist_compensation's (stage 15).

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::probe as sprobe;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::py;
use kiln_motion::CommandError;
use kiln_serial::log;

use super::manual_probe::PointsFinalize;
use crate::gcode::{cerr, CResult};
use crate::load;
use crate::printer::Host;
use crate::pyval::PyVal;

/// probe.HINT_TIMEOUT
const HINT_TIMEOUT: &str = "\nIf the probe did not move far enough to trigger, then\nconsider reducing the Z axis minimum position so the probe\ncan travel further (the Z minimum position can be negative).\n";

/// A not-ported case met at run time
fn not_ported(what: &str) -> CommandError {
    cerr(format!("kiln-host: {what} is not ported yet"))
}

/// manual_probe.ProbeResult
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProbeResult {
    pub bed_x: f64,
    pub bed_y: f64,
    pub bed_z: f64,
    pub test_x: f64,
    pub test_y: f64,
    pub test_z: f64,
}

impl ProbeResult {
    fn field(&self, i: usize) -> f64 {
        [self.bed_x, self.bed_y, self.bed_z, self.test_x, self.test_y, self.test_z][i]
    }
}

// manual_probe.create_probe_result
pub fn create_probe_result(test_pos: &[f64], offsets: (f64, f64, f64)) -> ProbeResult {
    let (x_offset, y_offset, z_offset) = offsets;
    ProbeResult {
        bed_x: test_pos[0] + x_offset,
        bed_y: test_pos[1] + y_offset,
        bed_z: test_pos[2] - z_offset,
        test_x: test_pos[0],
        test_y: test_pos[1],
        test_z: test_pos[2],
    }
}

/// Python `sorted(items, key=k)` for a few floats: stable, by `<` only
fn sorted_by_key<T: Copy>(items: &[T], key: impl Fn(&T) -> f64) -> Vec<T> {
    let mut out: Vec<T> = Vec::with_capacity(items.len());
    for &it in items {
        // insert after every item not greater (stable)
        let k = key(&it);
        let mut i = out.len();
        while i > 0 && k < key(&out[i - 1]) {
            i -= 1;
        }
        out.insert(i, it);
    }
    out
}

// probe.calc_probe_z_average
pub fn calc_probe_z_average(positions: &[ProbeResult], method: &str) -> ProbeResult {
    if method != "median" {
        // Use mean average
        let inv_count = 1. / positions.len() as f64;
        let f = |i: usize| {
            let v: Vec<f64> = positions.iter().map(|p| p.field(i)).collect();
            py::sum(&v) * inv_count
        };
        return ProbeResult { bed_x: f(0), bed_y: f(1), bed_z: f(2), test_x: f(3), test_y: f(4), test_z: f(5) };
    }
    // Use median
    let z_sorted = sorted_by_key(positions, |p| p.bed_z);
    let middle = positions.len() / 2;
    if positions.len() & 1 == 1 {
        // odd number of samples
        return z_sorted[middle];
    }
    // even number of samples
    calc_probe_z_average(&z_sorted[middle - 1..middle + 1], "average")
}

/// Python's `x ** y` / `pow(x, y)` for floats as these modules use it
/// (CPython float_pow: a negative base with an integral exponent goes
/// through pow(-x, y); then libm pow)
pub fn py_pow(x: f64, y: f64) -> Result<f64, CommandError> {
    unsafe extern "C" {
        fn pow(x: f64, y: f64) -> f64;
    }
    if y == 0. {
        return Ok(1.);
    }
    if x == 0. && y < 0. {
        return Err(crate::gcode::internal("ZeroDivisionError: 0.0 cannot be raised to a negative power"));
    }
    if x < 0. && x.is_finite() && y.is_finite() {
        if y != y.floor() {
            return Err(not_ported("a negative float to a fractional power (a complex result)"));
        }
        let odd = (y / 2.).floor() * 2. != y;
        let r = unsafe { pow(-x, std::hint::black_box(y)) };
        return Ok(if odd { -r } else { r });
    }
    Ok(unsafe { pow(x, std::hint::black_box(y)) })
}

/// ProbeParameterHelper.get_probe_params' dict
#[derive(Clone, Debug)]
pub struct ProbeParams {
    pub probe_speed: f64,
    pub lift_speed: f64,
    pub samples: i64,
    pub sample_retract_dist: f64,
    pub samples_tolerance: f64,
    pub samples_tolerance_retries: i64,
    pub samples_result: String,
}

/// ProbeEndstopWrapper.multi (BLTouchProbe.multi too)
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Multi {
    Off,
    First,
    On,
}

/// probe.PrinterProbe and its helpers
pub struct Probe {
    /// ProbeCommandHelper.name
    pub name: String,
    pub offsets: (f64, f64, f64),
    pub config: sprobe::ProbeParams,
    /// the probe pin's endstop (pkg_m1.endstops)
    pub endstop: usize,
    /// ProbeEndstopWrapper
    stow_on_each_sample: bool,
    activate_gcode: (String, String),
    deactivate_gcode: (String, String),
    multi: Multi,
    /// DescendToEndstopHelper
    z_min_position: f64,
    descend_results: Vec<ProbeResult>,
    /// SampleAveragingHelper
    hw_session: bool,
    results: Vec<ProbeResult>,
    /// ProbeCommandHelper (last_state: False until QUERY_PROBE's int)
    last_state: PyVal,
    last_probe_position: [f64; 3],
    last_z_result: f64,
    /// PROBE commands that set last_probe_position (ad5x_envelope tells a
    /// new result from the start value by the object's identity)
    pub probes: u64,
    /// batch hw: a BLTouch's own state (bltouch.rs; None: [probe])
    pub blt: Option<super::bltouch::BlTouch>,
    /// batch hw: a probe_eddy_current's state (eddy.rs)
    pub eddy: Option<Box<super::eddy::Eddy>>,
}

// probe_accuracy.load_config (Klipper v0.14): PROBE_ACCURACY runs on
// printer.lookup_object('probe'): [probe], [bltouch] or
// [probe_eddy_current NAME] (batch hw), the probes kiln-host has
pub fn probe_accuracy_load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    // the file's sections, not ConfigWrapper.has_section: klippy's
    // ProbeAccuracy asks for none (the config trace has no such call)
    let f = &config.fileconfig;
    let probe = f.has_section("probe") || f.has_section("bltouch")
        || f.sections().iter().any(|s| s.starts_with("probe_eddy_current "));
    if !probe {
        return Err(kiln_config::Error::not_ported("probe_accuracy without a [probe] section"));
    }
    let o = (p.registry.shape("probe_accuracy").load_config.unwrap())(p, config)?;
    load::ported(p, &["PROBE_ACCURACY"])?;
    Ok(o)
}

/// probe_accuracy.ProbeAccuracy.get_status: `{'samples': [gcode.Coord((x,
/// y, z)), ...]}` (Coord's e defaults to 0)
pub fn accuracy_status(samples: &[[f64; 3]]) -> PyVal {
    let l = samples.iter()
        .map(|s| PyVal::Tuple(vec![PyVal::Float(s[0]), PyVal::Float(s[1]), PyVal::Float(s[2]), PyVal::Int(0)]))
        .collect();
    PyVal::dict(vec![("samples", PyVal::List(l))])
}

// probe.PrinterProbe.__init__
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = (p.registry.shape("probe").load_config.unwrap())(p, config)?;
    let pc = c.downcast_ref::<sprobe::PrinterProbe>().expect("probe shape");
    load::ported(p, &["QUERY_PROBE", "PROBE", "PROBE_ACCURACY", "Z_OFFSET_APPLY_PROBE"])?;
    // ProbeCommandHelper.cmd_PROBE_CALIBRATE: manual_probe.rs (stage 7 U2)
    load::ported(p, &["PROBE_CALIBRATE"])?;
    let m = &pc.mcu_probe;
    let tpl = |t: &kiln_config::modules::gcode_macro::Template| (t.name.clone(), t.script.clone());
    let templates = (tpl(&m.activate_gcode), tpl(&m.deactivate_gcode));
    load_probe_with(p, config, &m.mcu_endstop, &pc.offsets, &pc.params, m.stow_on_each_sample, m.z_min_position, templates, None)?;
    Ok(c)
}

/// The probe object of [probe] or (batch hw) [bltouch]: pkg_m2.probe and
/// its LookupZSteppers and SampleAveragingHelper handlers
pub fn load_probe(
    p: &mut Printer,
    config: &ConfigWrapper,
    mcu_endstop: &Object,
    offsets: &sprobe::ProbeOffsets,
    params: &sprobe::ProbeParams,
    stow_on_each_sample: bool,
    z_min_position: f64,
    blt: Option<super::bltouch::BlTouch>,
) -> kiln_config::Result<()> {
    let empty = (String::new(), String::new());
    load_probe_with(p, config, mcu_endstop, offsets, params, stow_on_each_sample, z_min_position, (empty.clone(), empty), blt)
}

#[allow(clippy::too_many_arguments)]
fn load_probe_with(
    p: &mut Printer,
    config: &ConfigWrapper,
    mcu_endstop: &Object,
    offsets: &sprobe::ProbeOffsets,
    params: &sprobe::ProbeParams,
    stow_on_each_sample: bool,
    z_min_position: f64,
    templates: ((String, String), (String, String)),
    blt: Option<super::bltouch::BlTouch>,
) -> kiln_config::Result<()> {
    let b = load::build(p);
    let endstop = {
        let mut b = b.borrow_mut();
        // ProbeEndstopWrapper's setup_pin('endstop') was logged by the shape
        b.sync_steppers(p)?;
        b.endstop_index(mcu_endstop)?
    };
    install_probe(p, config, endstop, offsets, params, stow_on_each_sample, z_min_position, templates, blt, None)
}

/// batch hw: the probe object of a [probe_eddy_current] (eddy.rs): its
/// MCU_trigger_analog as the endstop
pub fn load_eddy_probe(
    p: &mut Printer,
    config: &ConfigWrapper,
    endstop: crate::endstop::Endstop,
    offsets: &sprobe::ProbeOffsets,
    params: &sprobe::ProbeParams,
    z_min_position: f64,
    eddy: Box<super::eddy::Eddy>,
) -> kiln_config::Result<()> {
    let b = load::build(p);
    let e = {
        let mut b = b.borrow_mut();
        b.sync_steppers(p)?;
        b.x.pkg_m1.endstops.push(endstop);
        b.x.pkg_m1.endstops.len() - 1
    };
    let empty = (String::new(), String::new());
    install_probe(p, config, e, offsets, params, true, z_min_position, (empty.clone(), empty), None, Some(eddy))?;
    // EddyScanningProbe's gcode:command_error handler (after the two
    // SampleAveragingHelpers')
    load::on(p, "gcode:command_error", |h, _| {
        h.eddy_scan_handle_command_error();
        Ok(())
    });
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn install_probe(
    p: &mut Printer,
    config: &ConfigWrapper,
    endstop: usize,
    offsets: &sprobe::ProbeOffsets,
    params: &sprobe::ProbeParams,
    stow_on_each_sample: bool,
    z_min_position: f64,
    templates: ((String, String), (String, String)),
    blt: Option<super::bltouch::BlTouch>,
    eddy: Option<Box<super::eddy::Eddy>>,
) -> kiln_config::Result<()> {
    let b = load::build(p);
    {
        let mut b = b.borrow_mut();
        b.x.pkg_m2.probe = Some(Probe {
            name: config.get_name().to_string(),
            offsets: (offsets.x_offset, offsets.y_offset, offsets.z_offset),
            config: params.clone(),
            endstop,
            stow_on_each_sample,
            activate_gcode: templates.0,
            deactivate_gcode: templates.1,
            multi: Multi::Off,
            z_min_position,
            descend_results: Vec::new(),
            hw_session: false,
            results: Vec::new(),
            last_state: PyVal::Bool(false),
            last_probe_position: [0.; 3],
            last_z_result: 0.,
            probes: 0,
            blt,
            eddy,
        });
    }
    // DescendToEndstopHelper's LookupZSteppers
    load::on(p, "klippy:mcu_identify", |h, _| h.probe_handle_mcu_identify());
    // SampleAveragingHelper
    load::on(p, "gcode:command_error", |h, _| {
        h.probe_handle_command_error();
        Ok(())
    });
    Ok(())
}

impl Host {
    fn probe(&mut self) -> &mut Probe {
        self.pkg_m2.probe.as_mut().expect("probe")
    }

    /// the probe's MCU endstop (its query_endstop)
    pub fn probe_endstop(&mut self) -> usize {
        self.probe().endstop
    }

    /// the probe's multi state (BLTouchProbe.multi)
    pub fn probe_multi(&mut self) -> Multi {
        self.probe().multi
    }

    pub fn set_probe_multi(&mut self, m: Multi) {
        self.probe().multi = m;
    }

    /// DescendToEndstopHelper.descend_until_trigger for bltouch.rs
    pub fn probe_descend_pub(&mut self, gcmd: &GCodeCommand) -> CResult {
        self.probe_descend(gcmd)
    }

    pub fn has_probe(&self) -> bool {
        self.pkg_m2.probe.is_some()
    }

    /// probe.get_offsets(gcmd)
    pub fn probe_offsets(&mut self) -> (f64, f64, f64) {
        self.probe().offsets
    }

    /// ProbeCommandHelper.name
    pub fn probe_name(&mut self) -> String {
        self.probe().name.clone()
    }

    // LookupZSteppers._handle_mcu_identify: mcu_probe.add_stepper for the
    // kinematics' z steppers (TriggerDispatch.add_stepper)
    fn probe_handle_mcu_identify(&mut self) -> kiln_config::Result<()> {
        let e = self.probe().endstop;
        if let crate::endstop::Endstop::Analog(ta) = &self.pkg_m1.endstops[e] {
            // PrinterEddyProbe's LookupZSteppers: the trigger dispatch's
            let ta = ta.clone();
            let zs: Vec<usize> = self.rails.get(2).map(|r| r.steppers.clone()).unwrap_or_default();
            for s in zs {
                let mcu = self.w.borrow().steppers[s].mcu;
                if mcu != ta.mcu {
                    return Err(load::not_ported("a probe on another MCU than its z steppers"));
                }
                ta.dispatch.add_stepper(mcu, s);
            }
            return Ok(());
        }
        let Ok(es) = self.mcu_endstop(e) else {
            return Err(load::not_ported("a probe pin that is not an MCU endstop"));
        };
        let zs: Vec<usize> = self.rails.get(2).map(|r| r.steppers.clone()).unwrap_or_default();
        for s in zs {
            let mcu = self.w.borrow().steppers[s].mcu;
            if mcu != es.mcu {
                // a trsync on another MCU made after the config load
                return Err(load::not_ported("a probe on another MCU than its z steppers"));
            }
            es.dispatch.add_stepper(mcu, s);
        }
        Ok(())
    }

    // SampleAveragingHelper._handle_command_error
    fn probe_handle_command_error(&mut self) {
        if self.pkg_m2.probe.as_ref().is_some_and(|p| p.hw_session)
            && let Err(e) = self.probe_end_session()
        {
            log::error(&format!("Multi-probe end\n{}", e.0));
        }
    }

    // ProbeParameterHelper.get_probe_params(gcmd)
    pub fn probe_params(&mut self, gcmd: &GCodeCommand) -> Result<ProbeParams, CommandError> {
        if self.is_eddy()
            && let Some(p) = self.eddy_probe_params(gcmd)?
        {
            return Ok(p);
        }
        let c = self.probe().config.clone();
        let probe_speed = gcmd.get_float("PROBE_SPEED", Some(Some(c.speed)), Check::above(0.))?.unwrap();
        let lift_speed = gcmd.get_float("LIFT_SPEED", Some(Some(c.lift_speed)), Check::above(0.))?.unwrap();
        let samples = gcmd.get_int("SAMPLES", Some(Some(c.sample_count as i128)), Check { minval: Some(kiln_motion::gcode::Num::I(1)), ..Check::NONE })?.unwrap();
        let sample_retract_dist =
            gcmd.get_float("SAMPLE_RETRACT_DIST", Some(Some(c.sample_retract_dist)), Check::above(0.))?.unwrap();
        let samples_tolerance =
            gcmd.get_float("SAMPLES_TOLERANCE", Some(Some(c.samples_tolerance)), Check::minval(0.))?.unwrap();
        let samples_tolerance_retries =
            gcmd.get_int("SAMPLES_TOLERANCE_RETRIES", Some(Some(c.samples_retries as i128)), Check { minval: Some(kiln_motion::gcode::Num::I(0)), ..Check::NONE })?.unwrap();
        let samples_result = gcmd.get("SAMPLES_RESULT", Some(&c.samples_result))?.unwrap();
        Ok(ProbeParams {
            probe_speed,
            lift_speed,
            samples: py::int_to_i64(samples),
            sample_retract_dist,
            samples_tolerance,
            samples_tolerance_retries: py::int_to_i64(samples_tolerance_retries),
            samples_result,
        })
    }

    /// toolhead.manual_move(coord, speed) and its "toolhead:manual_move"
    /// (gcode_move.reset_last_position, its only handler)
    pub fn toolhead_manual_move(&mut self, coord: &[Option<f64>], speed: f64) -> CResult {
        kiln_motion::toolhead::manual_move(self, coord, speed)?;
        self.mh.gm.reset_last_position(&self.mh.th);
        Ok(())
    }

    // ProbeEndstopWrapper._raise_probe / _lower_probe
    fn probe_run_template(&mut self, lower: bool) -> CResult {
        let start_pos = self.mh.th.get_position();
        let (name, script) = if lower { self.probe().activate_gcode.clone() } else { self.probe().deactivate_gcode.clone() };
        let script = super::pkg_j::render(self, &name, &script, super::pkg_j::Ctx::Plain)?;
        self.run_script_from_command(&script)?;
        if self.mh.th.get_position()[..3] != start_pos[..3] {
            let which = if lower { "activate_gcode" } else { "deactivate_gcode" };
            return Err(cerr(format!("Toolhead moved during probe {which} script")));
        }
        Ok(())
    }

    // SampleAveragingHelper.start_probe_session (with
    // ProbeEndstopWrapper.start_probe_session)
    pub fn probe_start_session(&mut self, gcmd: &GCodeCommand) -> CResult {
        if self.is_eddy() {
            // PrinterEddyProbe.start_probe_session
            let m = Host::eddy_method(gcmd)?;
            if m == super::eddy::Method::Scan {
                self.eddy_scan_start(gcmd)?;
                self.eddy().cur = Some(m);
                return Ok(());
            }
            if self.probe().hw_session {
                return Err(cerr("Internal probe error - start/end probe session mismatch"));
            }
            self.eddy_hw_start(m, gcmd)?;
            self.eddy().cur = Some(m);
            let pr = self.probe();
            pr.hw_session = true;
            pr.results.clear();
            return Ok(());
        }
        if self.probe().hw_session {
            return Err(cerr("Internal probe error - start/end probe session mismatch"));
        }
        let pr = self.probe();
        pr.descend_results.clear();
        if !pr.stow_on_each_sample {
            pr.multi = Multi::First;
        }
        pr.hw_session = true;
        pr.results.clear();
        Ok(())
    }

    // SampleAveragingHelper.end_probe_session (with
    // ProbeEndstopWrapper.end_probe_session)
    pub fn probe_end_session(&mut self) -> CResult {
        if self.is_eddy() && self.eddy().cur == Some(super::eddy::Method::Scan) {
            self.eddy().cur = None;
            return self.eddy_scan_end();
        }
        if !self.probe().hw_session {
            return Err(cerr("Internal probe error - start/end probe session mismatch"));
        }
        let pr = self.probe();
        pr.results.clear();
        pr.hw_session = false;
        pr.descend_results.clear();
        if let Some(e) = pr.eddy.as_mut() {
            // EddyDescend / EddyTap.end_probe_session
            let m = e.cur.take().expect("an eddy session");
            self.eddy_hw_end(m);
            return Ok(());
        }
        if !pr.stow_on_each_sample {
            if pr.blt.is_some() {
                return self.blt_end_session();
            }
            self.probe_run_template(false)?;
            self.probe().multi = Multi::Off;
        }
        Ok(())
    }

    // DescendToEndstopHelper.descend_until_trigger
    fn probe_descend(&mut self, gcmd: &GCodeCommand) -> CResult {
        let mut pos = self.mh.th.get_position();
        pos[2] = self.probe().z_min_position;
        let speed = self.probe_params(gcmd)?.probe_speed;
        // phoming.check_probe_first_home(gcmd)
        let first_home = gcmd.command == "G28" && gcmd.get_command_parameters().get("HOME_ATTEMPT_NUM").map(String::as_str) == Some("1");
        // a BLTouch's DescendToEndstopHelper: always_check_movement=True
        let check_movement = self.probe().blt.is_some() || !first_home;
        let e = self.probe().endstop;
        let ppos = self.probing_move(e, &pos, speed, check_movement)?;
        let offsets = self.probe().offsets;
        let res = create_probe_result(&ppos, offsets);
        self.probe().descend_results.push(res);
        Ok(())
    }

    // ProbeEndstopWrapper.run_probe
    fn probe_hw_run(&mut self, gcmd: &GCodeCommand) -> CResult {
        if self.is_eddy() {
            // the eddy session's run_probe and pull_probed_results()[0]
            let m = self.eddy().cur.expect("an eddy session");
            let res = self.eddy_hw_run(m, gcmd)?;
            self.probe().descend_results.push(res);
            return Ok(());
        }
        if self.probe().blt.is_some() {
            // BLTouchProbe.run_probe
            return self.blt_run_probe(gcmd);
        }
        // _probe_prepare
        let m = self.probe().multi;
        if m == Multi::Off || m == Multi::First {
            self.probe_run_template(true)?;
            if m == Multi::First {
                self.probe().multi = Multi::On;
            }
        }
        let r = self.probe_descend(gcmd);
        // _probe_finish
        if self.probe().multi == Multi::Off {
            self.probe_run_template(false)?;
        }
        r
    }

    // SampleAveragingHelper._probe
    fn probe_one(&mut self, gcmd: &GCodeCommand) -> Result<ProbeResult, CommandError> {
        if !self.mh.th.kin.homed_axes().contains('z') {
            return Err(cerr("Must home before probe"));
        }
        let r = self.probe_hw_run(gcmd).map(|_| {
            let res = std::mem::take(&mut self.probe().descend_results);
            res[0]
        });
        let epos = match r {
            Ok(p) => p,
            Err(e) if !crate::gcode::is_internal(&e) => {
                let mut reason = e.0;
                if reason.contains("Timeout during endstop homing") {
                    reason.push_str(HINT_TIMEOUT);
                }
                return Err(cerr(reason));
            }
            Err(e) => return Err(e),
        };
        // Allow axis_twist_compensation to update results
        // (probe:update_results; [probe] is not a nozzle probe, eddy's
        // tap session is)
        let nozzle = self.is_eddy() && self.eddy().cur == Some(super::eddy::Method::Tap);
        let epos = if nozzle { epos } else { self.axis_twist_update(epos)? };
        // Report results
        if gcmd.command != "G28" {
            self.respond_info(
                &format!(
                    "probe: at {},{} bed will contact at z={}",
                    py::fmt_f(epos.bed_x, 3),
                    py::fmt_f(epos.bed_y, 3),
                    py::fmt_f(epos.bed_z, 6)
                ),
                true,
            );
        }
        Ok(epos)
    }

    // SampleAveragingHelper.run_probe
    pub fn probe_run(&mut self, gcmd: &GCodeCommand) -> CResult {
        if self.is_eddy() && self.eddy().cur == Some(super::eddy::Method::Scan) {
            return self.eddy_scan_run();
        }
        if !self.probe().hw_session {
            return Err(cerr("Internal probe error - start/end probe session mismatch"));
        }
        let params = self.probe_params(gcmd)?;
        let probexy = self.mh.th.get_position();
        let mut retries = 0;
        let mut positions: Vec<ProbeResult> = Vec::new();
        let sample_count = params.samples;
        while (positions.len() as i64) < sample_count {
            // Probe position
            let pos = self.probe_one(gcmd)?;
            positions.push(pos);
            // Check samples tolerance
            let z: Vec<f64> = positions.iter().map(|p| p.bed_z).collect();
            if py::max_of(&z) - py::min_of(&z) > params.samples_tolerance {
                if retries >= params.samples_tolerance_retries {
                    return Err(cerr("Probe samples exceed samples_tolerance"));
                }
                self.respond_info("Probe samples exceed tolerance. Retrying...", true);
                retries += 1;
                positions.clear();
            }
            // Retract
            if (positions.len() as i64) < sample_count {
                let cur_z = self.mh.th.get_position()[2];
                self.toolhead_manual_move(&[Some(probexy[0]), Some(probexy[1]), Some(cur_z + params.sample_retract_dist)], params.lift_speed)?;
            }
        }
        // Calculate result
        let epos = calc_probe_z_average(&positions, &params.samples_result);
        self.probe().results.push(epos);
        Ok(())
    }

    // SampleAveragingHelper.pull_probed_results
    pub fn probe_pull_results(&mut self) -> Result<Vec<ProbeResult>, CommandError> {
        if self.is_eddy() && self.eddy().cur == Some(super::eddy::Method::Scan) {
            return self.eddy_scan_pull();
        }
        Ok(std::mem::take(&mut self.probe().results))
    }

    /// probe.get_offsets(gcmd) (a probe_eddy_current's METHOD=tap: none)
    pub fn probe_offsets_of(&mut self, gcmd: &GCodeCommand) -> Result<(f64, f64, f64), CommandError> {
        if self.is_eddy() {
            return self.eddy_offsets(Some(gcmd));
        }
        Ok(self.probe().offsets)
    }

    // probe.run_single_probe
    pub fn run_single_probe(&mut self, gcmd: &GCodeCommand) -> Result<ProbeResult, CommandError> {
        self.probe_start_session(gcmd)?;
        self.probe_run(gcmd)?;
        let pos = self.probe_pull_results()?[0];
        self.probe_end_session()?;
        Ok(pos)
    }

    /// QUERY_PROBE
    // ProbeCommandHelper.cmd_QUERY_PROBE
    pub fn cmd_query_probe(&mut self) -> CResult {
        let print_time = self.mh.th.get_last_move_time();
        let e = self.probe().endstop;
        let res = self.query_endstop(e, print_time).map_err(cerr)?;
        self.probe().last_state = PyVal::Int(res as i128);
        self.respond_info(&format!("probe: {}", if res != 0 { "TRIGGERED" } else { "open" }), true);
        Ok(())
    }

    /// PROBE
    // ProbeCommandHelper.cmd_PROBE
    pub fn cmd_probe(&mut self, gcmd: &GCodeCommand) -> CResult {
        let pos = self.run_single_probe(gcmd)?;
        self.respond_info(
            &format!(
                "Result: at {},{} estimate contact at z={}",
                py::fmt_f(pos.bed_x, 3),
                py::fmt_f(pos.bed_y, 3),
                py::fmt_f(pos.bed_z, 6)
            ),
            true,
        );
        let pr = self.probe();
        pr.last_probe_position = [pos.bed_x, pos.bed_y, pos.bed_z];
        pr.probes += 1;
        let z_offset = pr.offsets.2;
        pr.last_z_result = pos.bed_z + z_offset; // Deprecated
        Ok(())
    }

    /// PROBE_ACCURACY
    // probe_accuracy.ProbeAccuracy.cmd_PROBE_ACCURACY (Klipper v0.14; the
    // same as ProbeCommandHelper's before, plus the samples kept)
    pub fn cmd_probe_accuracy(&mut self, gcmd: &GCodeCommand) -> CResult {
        let params = self.probe_params(gcmd)?;
        let sample_count = gcmd.get_int("SAMPLES", Some(Some(10)), Check { minval: Some(kiln_motion::gcode::Num::I(1)), ..Check::NONE })?.unwrap();
        let start_pos = self.mh.th.get_position();
        self.respond_info(
            &format!(
                "PROBE_ACCURACY at X:{} Y:{} Z:{} (samples={} retract={} speed={} lift_speed={})\n",
                py::fmt_f(start_pos[0], 3),
                py::fmt_f(start_pos[1], 3),
                py::fmt_f(start_pos[2], 3),
                sample_count,
                py::fmt_f(params.sample_retract_dist, 3),
                py::fmt_f(params.probe_speed, 1),
                py::fmt_f(params.lift_speed, 1)
            ),
            true,
        );
        // Create dummy gcmd with SAMPLES=1
        let mut fo = Host::create_gcode_command("", "", Vec::new());
        for (k, v) in gcmd.get_command_parameters().iter() {
            fo.params.insert(k.clone(), v.clone());
        }
        fo.params.insert("SAMPLES".into(), "1".into());
        // Probe bed sample_count times
        self.probe_start_session(&fo)?;
        let mut probe_num = 0;
        while probe_num < sample_count {
            // Probe position
            self.probe_run(&fo)?;
            probe_num += 1;
            // Retract
            let lift_z = self.mh.th.get_position()[2] + params.sample_retract_dist;
            self.toolhead_manual_move(&[Some(start_pos[0]), Some(start_pos[1]), Some(lift_z)], params.lift_speed)?;
        }
        let positions = self.probe_pull_results()?;
        self.probe_end_session()?;
        // Calculate maximum, minimum and average values
        let z: Vec<f64> = positions.iter().map(|p| p.bed_z).collect();
        let max_value = py::max_of(&z);
        let min_value = py::min_of(&z);
        let range_value = max_value - min_value;
        let avg_value = calc_probe_z_average(&positions, "average").bed_z;
        let median = calc_probe_z_average(&positions, "median").bed_z;
        // calculate the standard deviation (deviation_sum starts as int 0)
        let mut deviation_sum = 0.;
        for p in &positions {
            deviation_sum += py_pow(p.bed_z - avg_value, 2.)?;
        }
        let sigma = py_pow(deviation_sum / positions.len() as f64, 0.5)?;
        // Store results
        self.pkg_m2.accuracy_samples = positions.iter().map(|p| [p.bed_x, p.bed_y, p.bed_z]).collect();
        // Show information
        self.respond_info(
            &format!(
                "probe accuracy results: maximum {}, minimum {}, range {}, average {}, median {}, standard deviation {}",
                py::fmt_f(max_value, 6),
                py::fmt_f(min_value, 6),
                py::fmt_f(range_value, 6),
                py::fmt_f(avg_value, 6),
                py::fmt_f(median, 6),
                py::fmt_f(sigma, 6)
            ),
            true,
        );
        Ok(())
    }

    /// Z_OFFSET_APPLY_PROBE
    // ProbeCommandHelper.cmd_Z_OFFSET_APPLY_PROBE
    pub fn cmd_z_offset_apply_probe(&mut self) -> CResult {
        let offset = self.mh.gm.homing_position[2];
        if offset == 0. {
            self.respond_info("Nothing to do: Z Offset is 0", true);
            return Ok(());
        }
        let (name, z_offset) = (self.probe().name.clone(), self.probe().offsets.2);
        let new_calibrate = z_offset - offset;
        self.respond_info(
            &format!(
                "{name}: z_offset: {}\nThe SAVE_CONFIG command will update the printer config file\nwith the above and restart the printer.",
                py::fmt_f(new_calibrate, 3)
            ),
            true,
        );
        self.configfile_set(&name, "z_offset", &py::fmt_f(new_calibrate, 3));
        Ok(())
    }

    // PrinterProbe.get_status (ProbeCommandHelper's)
    pub fn probe_status(&mut self) -> PyVal {
        let pr = self.probe();
        let lp = pr.last_probe_position;
        PyVal::dict(vec![
            ("name", PyVal::str(&pr.name)),
            ("last_query", pr.last_state.clone()),
            // gcode.Coord((x, y, z)): e defaults to 0
            ("last_probe_position", PyVal::Tuple(vec![PyVal::Float(lp[0]), PyVal::Float(lp[1]), PyVal::Float(lp[2]), PyVal::Int(0)])),
            ("last_z_result", PyVal::Float(pr.last_z_result)),
        ])
    }

    /// `ProbePointsHelper.start_probe(gcmd)`; `finalize` is the helper's
    /// finalize_callback (never "retry" here)
    pub fn probe_points_start(
        &mut self,
        helper: &sprobe::ProbePoints,
        use_offsets: bool,
        gcmd: &GCodeCommand,
        finalize: fn(&mut Host, Vec<ProbeResult>) -> CResult,
    ) -> CResult {
        self.probe_points_start_r(helper, use_offsets, gcmd, PointsFinalize::Plain(finalize))
    }

    /// The same with a finalize_callback that can ask for a "retry"
    /// (batch hw: z_tilt)
    pub fn probe_points_start_r(
        &mut self,
        helper: &sprobe::ProbePoints,
        use_offsets: bool,
        gcmd: &GCodeCommand,
        finalize: PointsFinalize,
    ) -> CResult {
        self.verify_no_manual_probe()?;
        // Lookup objects
        let method = kiln_config::py::lower(&gcmd.get("METHOD", Some("automatic"))?.unwrap());
        let horizontal_move_z = gcmd.get_float("HORIZONTAL_MOVE_Z", Some(Some(helper.default_horizontal_move_z)), Check::NONE)?.unwrap();
        if !self.has_probe() || method == "manual" {
            // Manual probe (manual_probe.rs)
            return self.probe_points_manual(helper, use_offsets, horizontal_move_z, finalize);
        }
        // Perform automatic probing
        let lift_speed = self.probe_params(gcmd)?.lift_speed;
        let probe_offsets = self.probe_offsets_of(gcmd)?;
        if horizontal_move_z < probe_offsets.2 {
            return Err(cerr("horizontal_move_z can't be less than probe's z_offset"));
        }
        self.probe_start_session(gcmd)?;
        let mut probe_num = 0;
        loop {
            // _raise_tool(not probe_num)
            let speed = if probe_num == 0 { helper.speed } else { lift_speed };
            self.toolhead_manual_move(&[None, None, Some(horizontal_move_z)], speed)?;
            if probe_num >= helper.probe_points.len() {
                let results = self.probe_pull_results()?;
                // _invoke_callback: flush the lookahead queue first
                self.mh.th.get_last_move_time();
                let done = finalize.call(self, results, lift_speed)?;
                if done {
                    break;
                }
                // Caller wants a "retry" - restart probing
                probe_num = 0;
            }
            // _move_next(probe_num)
            let mut nextpos = helper.probe_points[probe_num].clone();
            if use_offsets {
                nextpos[0] -= probe_offsets.0;
                nextpos[1] -= probe_offsets.1;
            }
            let coord: Vec<Option<f64>> = nextpos.iter().map(|&v| Some(v)).collect();
            self.toolhead_manual_move(&coord, helper.speed)?;
            self.probe_run(gcmd)?;
            probe_num += 1;
        }
        self.probe_end_session()
    }
}

/// The probe's commands (pkg_m2::command)
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    if !h.has_probe() {
        return None;
    }
    if let Some(r) = super::bltouch::command(h, name, gcmd) {
        return Some(r);
    }
    if h.is_eddy()
        && let Some(r) = h.eddy_command(name, gcmd)
    {
        return Some(r);
    }
    Some(match name {
        "QUERY_PROBE" => h.cmd_query_probe(),
        "PROBE" => h.cmd_probe(gcmd),
        "PROBE_ACCURACY" => h.cmd_probe_accuracy(gcmd),
        "Z_OFFSET_APPLY_PROBE" => h.cmd_z_offset_apply_probe(),
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn r(z: f64) -> ProbeResult {
        create_probe_result(&[1., 2., z, 0.], (0., 0., -0.25))
    }

    #[test]
    fn z_average_and_median() {
        let ps = [r(-10.), r(-9.9), r(-10.1)];
        assert_eq!(calc_probe_z_average(&ps, "median").bed_z, -9.75);
        let even = [r(-10.), r(-9.9), r(-10.1), r(-9.8)];
        let m = calc_probe_z_average(&even, "median");
        assert_eq!(m.bed_z, py::sum(&[-9.75, -9.65]) * 0.5);
        assert_eq!(py_pow(-3., 2.).unwrap(), 9.);
        assert_eq!(py_pow(2., 0.5).unwrap(), 2f64.sqrt());
    }
}
