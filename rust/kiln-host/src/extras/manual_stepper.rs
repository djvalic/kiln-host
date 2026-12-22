//! manual_stepper.py: `ManualStepper` (MANUAL_STEPPER ENABLE,
//! SET_POSITION, MOVE, SYNC and STOP_ON_ENDSTOP; no GCODE_AXIS), moved
//! out of printer.rs and load.rs in stage 7 K0. Package U1 owns this file.
//!
//! STOP_ON_ENDSTOP (stage 7 U1): home, try_home, inverted_home,
//! try_inverted_home, probe (and the deprecated -2, -1, 1, 2) through
//! homing.rs's HomingMove with this stepper as its toolhead
//! (`homing::Toolhead::Manual`): the "Toolhead wrappers to support homing"
//! below. In batch mode the endstop "triggers" at the move's end, as
//! klippy's does (endstop.rs).

use std::rc::Rc;

use kiln_chelper::{StepperKinematics, TrapQ};
use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::motion as smotion;
use kiln_config::printer::{Object, Printer};
use kiln_config::{PyVal, Result};
use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::py;
use kiln_motion::reactor::{DripCompletion, NEVER};
use kiln_motion::toolhead;
use kiln_motion::CommandError;

use crate::extras::homing::Toolhead;
use crate::load::build;
use crate::printer::Host;
use crate::stepper;

type CResult = std::result::Result<(), CommandError>;

fn cerr(msg: impl Into<String>) -> CommandError {
    CommandError(msg.into())
}

/// manual_stepper.py `ManualStepper` (no GCODE_AXIS)
pub struct ManualStepper {
    pub name: String,
    pub steppers: Vec<usize>,
    pub can_home: bool,
    /// rail.get_endstops(): (index in the host's endstops, name)
    pub endstops: Vec<(usize, String)>,
    pub velocity: f64,
    pub accel: f64,
    pub homing_accel: f64,
    pub next_cmd_time: f64,
    pub commanded_pos: f64,
    pub pos_min: Option<f64>,
    pub pos_max: Option<f64>,
    pub trapq: Rc<TrapQ>,
}

// manual_stepper.ManualStepper.__init__
pub fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let ms = smotion::manual_stepper_config(p, config)?;
    let b = build(p);
    let mut b = b.borrow_mut();
    b.sync_steppers(p)?;
    let mut steppers = Vec::new();
    for s in &ms.steppers {
        steppers.push(b.stepper_index(&s.name)?);
    }
    let trapq = TrapQ::new();
    b.pending_trapqs.push(trapq.clone());
    // rail.setup_itersolve('cartesian_stepper_alloc', 1., 0., 0.); set_trapq
    {
        let mut w = b.w.borrow_mut();
        for &s in &steppers {
            w.steppers[s].setup_itersolve(StepperKinematics::cartesian([1., 0., 0.]));
        }
        for &s in &steppers {
            w.steppers[s].set_trapq(Some(trapq.clone()));
        }
    }
    // rail.get_endstops() (built by sync_steppers above)
    let mut endstops = Vec::new();
    if let Some(rail) = &ms.rail {
        for (o, n) in &rail.endstops {
            endstops.push((b.endstop_index(o)?, n.clone()));
        }
    }
    let short = ms.name.split_whitespace().nth(1).unwrap_or("").to_string();
    p.gcode.set_mux_handler("MANUAL_STEPPER", &PyVal::Str(short), Cmd::Ported("MANUAL_STEPPER"))?;
    b.manual.push(ManualStepper {
        name: ms.name.clone(),
        steppers,
        can_home: ms.can_home,
        endstops,
        velocity: ms.velocity,
        accel: ms.accel,
        homing_accel: ms.accel,
        next_cmd_time: 0.,
        commanded_pos: 0.,
        pos_min: ms.pos_min,
        pos_max: ms.pos_max,
        trapq,
    });
    Ok(Rc::new(ms))
}

/// A STOP_ON_ENDSTOP request: do_homing_move's probe_pos, triggered and
/// check_trigger, and whether it was one of the deprecated numbers
#[derive(Debug, PartialEq)]
pub struct StopOnEndstop {
    pub deprecated: bool,
    pub probe: bool,
    pub triggered: bool,
    pub check_trigger: bool,
}

/// cmd_MANUAL_STEPPER's parse of STOP_ON_ENDSTOP (the old numbers mapped,
/// then "try_" and "inverted_" stripped in that order); None: "Unknown
/// STOP_ON_ENDSTOP request"
pub fn stop_on_endstop(value: &str) -> Option<StopOnEndstop> {
    let old_map = match value {
        "-2" => Some("try_inverted_home"),
        "-1" => Some("inverted_home"),
        "1" => Some("home"),
        "2" => Some("try_home"),
        _ => None,
    };
    let mut homing_move = old_map.unwrap_or(value);
    let is_try = homing_move.starts_with("try_");
    if is_try {
        homing_move = &homing_move[4..];
    }
    let is_inverted = homing_move.starts_with("inverted_");
    if is_inverted {
        homing_move = &homing_move[9..];
    }
    if homing_move != "probe" && homing_move != "home" {
        return None;
    }
    Some(StopOnEndstop { deprecated: old_map.is_some(), probe: homing_move == "probe", triggered: !is_inverted, check_trigger: !is_try })
}

impl Host {
    /// ManualStepper.sync_print_time
    pub(crate) fn ms_sync_print_time(&mut self, i: usize) {
        let print_time = self.mh.th.get_last_move_time();
        let nct = self.manual[i].next_cmd_time;
        if nct > print_time {
            toolhead::dwell(self, nct - print_time);
        } else {
            self.manual[i].next_cmd_time = print_time;
        }
    }

    /// ManualStepper._submit_move
    pub(crate) fn ms_submit_move(&mut self, i: usize, movetime: f64, movepos: f64, speed: f64, accel: f64) -> f64 {
        let m = &mut self.manual[i];
        let cp = m.commanded_pos;
        let dist = movepos - cp;
        let (axis_r, accel_t, cruise_t, cruise_v) = stepper::calc_move_time(dist, speed, accel);
        m.trapq.append(movetime, accel_t, cruise_t, accel_t, [cp, 0., 0.], [axis_r, 0., 0.], 0., cruise_v, accel);
        m.commanded_pos = movepos;
        movetime + accel_t + cruise_t + accel_t
    }

    /// ManualStepper.do_move
    fn ms_do_move(&mut self, i: usize, movepos: f64, speed: f64, accel: f64, sync: bool) {
        self.ms_sync_print_time(i);
        let nct = self.manual[i].next_cmd_time;
        let t = self.ms_submit_move(i, nct, movepos, speed, accel);
        self.manual[i].next_cmd_time = t;
        self.mh.th.mq.note_mcu_movequeue_activity(t, true);
        if sync {
            self.ms_sync_print_time(i);
        }
    }

    /// ManualStepper.do_homing_move
    #[allow(clippy::too_many_arguments)]
    fn ms_do_homing_move(&mut self, i: usize, movepos: f64, speed: f64, accel: f64, probe_pos: bool, triggered: bool, check_trigger: bool) -> CResult {
        if !self.manual[i].can_home {
            return Err(cerr("No endstop for this manual stepper"));
        }
        self.manual[i].homing_accel = accel;
        let pos = [movepos, 0., 0., 0.];
        let endstops = self.manual[i].endstops.clone();
        self.manual_home_with(Toolhead::Manual(i), &endstops, &pos, speed, probe_pos, triggered, check_trigger)?;
        self.ms_sync_print_time(i);
        Ok(())
    }

    // ---- Toolhead wrappers to support homing ----

    /// ManualStepper.get_position
    pub(crate) fn ms_get_position(&self, i: usize) -> Vec<f64> {
        vec![self.manual[i].commanded_pos, 0., 0., 0.]
    }

    /// ManualStepper.set_position(newpos): do_set_position(newpos[0])
    pub(crate) fn ms_set_position(&mut self, i: usize, newpos: &[f64]) -> CResult {
        self.ms_do_set_position(i, newpos[0])
    }

    /// ManualStepper.do_set_position
    fn ms_do_set_position(&mut self, i: usize, setpos: f64) -> CResult {
        toolhead::flush_step_generation(self)?;
        self.manual[i].commanded_pos = setpos;
        let mut w = self.w.borrow_mut();
        for &s in &self.manual[i].steppers {
            w.steppers[s].set_position([setpos, 0., 0.]);
        }
        Ok(())
    }

    /// ManualStepper.get_last_move_time
    pub(crate) fn ms_get_last_move_time(&mut self, i: usize) -> f64 {
        self.ms_sync_print_time(i);
        self.manual[i].next_cmd_time
    }

    /// ManualStepper.dwell
    pub(crate) fn ms_dwell(&mut self, i: usize, delay: f64) {
        self.manual[i].next_cmd_time += py::max2(0., delay);
    }

    /// ManualStepper.drip_move(newpos, speed, drip_completion)
    pub(crate) fn ms_drip_move(&mut self, i: usize, newpos: &[f64], speed: f64, completion: &mut dyn DripCompletion) -> CResult {
        // Submit move to trapq
        self.ms_sync_print_time(i);
        let start_time = self.manual[i].next_cmd_time;
        let accel = self.manual[i].homing_accel;
        let end_time = self.ms_submit_move(i, start_time, newpos[0], speed, accel);
        // Drip updates to motors
        toolhead::drip_update_time(self, start_time, end_time, completion)?;
        // Clear trapq of any remaining parts of movement
        // (motion_queuing.wipe_trapq)
        self.manual[i].trapq.finalize_moves(NEVER, 0.);
        Ok(())
    }

    pub(crate) fn cmd_manual_stepper(&mut self, gcmd: &GCodeCommand, i: usize) -> CResult {
        if gcmd.get_command_parameters().contains_key("GCODE_AXIS") {
            return Err(cerr("MANUAL_STEPPER GCODE_AXIS is not supported by kiln-host"));
        }
        if let Some(enable) = gcmd.get_int("ENABLE", Some(None), Check::NONE)? {
            // do_enable
            let steppers = self.manual[i].steppers.clone();
            self.set_motors_enable(&steppers, enable)?;
        }
        if let Some(setpos) = gcmd.get_float("SET_POSITION", Some(None), Check::NONE)? {
            self.ms_do_set_position(i, setpos)?;
        }
        let speed = gcmd.get_float("SPEED", Some(Some(self.manual[i].velocity)), Check::above(0.))?.unwrap();
        let accel = gcmd.get_float("ACCEL", Some(Some(self.manual[i].accel)), Check::minval(0.))?.unwrap();
        if let Some(homing_move) = gcmd.get_command_parameters().get("STOP_ON_ENDSTOP").cloned() {
            let Some(req) = stop_on_endstop(&homing_move) else {
                return Err(cerr("Unknown STOP_ON_ENDSTOP request"));
            };
            if req.deprecated {
                if let Some(pc) = self.printer.pconfig.clone() {
                    pc.borrow().shared.deprecate_gcode("MANUAL_STEPPER", Some("STOP_ON_ENDSTOP"), Some(&PyVal::Str(homing_move.clone())), None);
                }
            }
            let movepos = gcmd.get_float("MOVE", None, Check::NONE)?.unwrap();
            let m = &self.manual[i];
            if m.pos_min.is_some_and(|lo| movepos < lo) || m.pos_max.is_some_and(|hi| movepos > hi) {
                return Err(cerr("Move out of range"));
            }
            return self.ms_do_homing_move(i, movepos, speed, accel, req.probe, req.triggered, req.check_trigger);
        }
        if let Some(movepos) = gcmd.get_float("MOVE", Some(None), Check::NONE)? {
            let m = &self.manual[i];
            if m.pos_min.is_some_and(|lo| movepos < lo) || m.pos_max.is_some_and(|hi| movepos > hi) {
                return Err(cerr("Move out of range"));
            }
            let sync = gcmd.get_int("SYNC", Some(Some(1)), Check::NONE)?.unwrap();
            self.ms_do_move(i, movepos, speed, accel, sync != 0);
        } else if gcmd.get_int("SYNC", Some(Some(0)), Check::NONE)?.unwrap() != 0 {
            self.ms_sync_print_time(i);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::{stop_on_endstop, StopOnEndstop};

    fn req(deprecated: bool, probe: bool, triggered: bool, check_trigger: bool) -> Option<StopOnEndstop> {
        Some(StopOnEndstop { deprecated, probe, triggered, check_trigger })
    }

    // manual_stepper.py's old_map and the try_/inverted_ prefixes
    #[test]
    fn stop_on_endstop_requests() {
        assert_eq!(stop_on_endstop("home"), req(false, false, true, true));
        assert_eq!(stop_on_endstop("try_home"), req(false, false, true, false));
        assert_eq!(stop_on_endstop("inverted_home"), req(false, false, false, true));
        assert_eq!(stop_on_endstop("try_inverted_home"), req(false, false, false, false));
        assert_eq!(stop_on_endstop("probe"), req(false, true, true, true));
        assert_eq!(stop_on_endstop("try_inverted_probe"), req(false, true, false, false));
        assert_eq!(stop_on_endstop("1"), req(true, false, true, true));
        assert_eq!(stop_on_endstop("2"), req(true, false, true, false));
        assert_eq!(stop_on_endstop("-1"), req(true, false, false, true));
        assert_eq!(stop_on_endstop("-2"), req(true, false, false, false));
        for bad in ["", "0", "3", "try_", "inverted_", "inverted_try_home", "HOME", "home ", "try_try_home", "bogus"] {
            assert_eq!(stop_on_endstop(bad), None, "{bad:?}");
        }
    }
}
