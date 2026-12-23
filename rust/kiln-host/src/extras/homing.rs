//! extras/homing.py: `HomingMove`, `Homing` (the homing state) and
//! `PrinterHoming` (G28, manual_home, probing_move), with the kinematics'
//! `home()` (corexy.py and cartesian.py have the same code).
//!
//! Batch mode (homing in docs/bleeding-edge.md, "Stage 4 M1"): every
//! homing move runs to its end and "triggers" there (endstop.rs), so the
//! trigger time is the move's end, halt and trigger positions come from
//! stepcompress' history at that time, and check_no_movement is never an
//! error (debuginput is set).
//!
//! API for probing (M2): `Host::probing_move(endstop, pos, speed,
//! check_movement)` and `Host::manual_home(endstops, pos, speed,
//! probe_pos, triggered, check_triggered)` as PrinterHoming's, with
//! `HomingMove::new(host, endstops)` / `Host::homing_move` /
//! `HomingMove::check_no_movement` underneath; an endstop is an index in
//! `Host::endstops` (endstop.rs).

use kiln_config::configfile::ConfigWrapper;
use kiln_config::printer::{EventArg, Object, Printer};
use kiln_config::PyVal as CPyVal;
use kiln_motion::gcode::GCodeCommand;
use kiln_motion::py;
use kiln_motion::reactor::DripCompletion;
use kiln_motion::toolhead;
use kiln_motion::CommandError;
use kiln_serial::log;

use crate::endstop::Completion;
use crate::gcode::{cerr, internal, CResult};
use crate::load;
use crate::printer::Host;

pub const HOMING_START_DELAY: f64 = 0.001;
pub const ENDSTOP_SAMPLE_TIME: f64 = 0.000015;
pub const ENDSTOP_SAMPLE_COUNT: i64 = 4;

// homing.PrinterHoming.__init__
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("homing").load_config.unwrap())(p, config)?;
    load::ported(p, &["G28"])?;
    Ok(o)
}

/// `multi_complete`'s result as the drip move tests it; live mode: the
/// reactor and the trigger's reactor completion (TriggerDispatch's)
struct Trigger(Completion, Option<(crate::world::HostReactor, kiln_reactor::Completion<bool>)>);

impl DripCompletion for Trigger {
    fn test(&mut self) -> bool {
        self.0.get().is_some()
    }
    fn wait(&mut self, waketime: f64, pause: &mut dyn FnMut(f64) -> f64) {
        // only reached when the toolhead can pause (never in batch mode)
        let Some((r, rc)) = &self.1 else {
            if self.0.get().is_none() {
                pause(waketime);
            }
            return;
        };
        // completion.wait(waketime): returns at the trigger or waketime
        if self.0.get().is_none() {
            rc.wait_pausing(r, waketime, pause);
        }
    }
}

/// homing.py `StepperPosition`
pub struct StepperPosition {
    pub stepper: usize,
    pub endstop_name: String,
    pub stepper_name: String,
    pub start_pos: i64,
    pub start_cmd_pos: f64,
    pub halt_pos: Option<i64>,
    pub trig_pos: Option<i64>,
}

/// HomingMove's `toolhead`: the printer's, or a manual_stepper's
/// "Toolhead wrappers to support homing" (index in `Host::manual`;
/// manual_stepper.rs, stage 7 U1)
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Toolhead {
    Main,
    Manual(usize),
}

/// homing.py `HomingMove`
pub struct HomingMove {
    /// (endstop, name), the ones with steppers
    pub endstops: Vec<(usize, String)>,
    pub toolhead: Toolhead,
    pub stepper_positions: Vec<StepperPosition>,
}

/// A dict keyed by stepper name (one entry per stepper, the last wins)
fn dict_set<T>(d: &mut Vec<(usize, T)>, k: usize, v: T) {
    match d.iter_mut().find(|(s, _)| *s == k) {
        Some(e) => e.1 = v,
        None => d.push((k, v)),
    }
}

impl HomingMove {
    /// `HomingMove.__init__(printer, endstops)`
    pub fn new(h: &Host, endstops: &[(usize, String)]) -> HomingMove {
        HomingMove::with_toolhead(h, endstops, Toolhead::Main)
    }

    /// `HomingMove.__init__(printer, endstops, toolhead)`
    pub fn with_toolhead(h: &Host, endstops: &[(usize, String)], toolhead: Toolhead) -> HomingMove {
        let endstops = endstops.iter().filter(|(e, _)| !h.endstop_steppers(*e).is_empty()).cloned().collect();
        HomingMove { endstops, toolhead, stepper_positions: Vec::new() }
    }

    /// `get_mcu_endstops()`
    pub fn get_mcu_endstops(&self) -> Vec<usize> {
        self.endstops.iter().map(|(e, _)| *e).collect()
    }

    /// `check_no_movement()`: the endstop name of a stepper that didn't
    /// move (never in batch mode: debuginput is set)
    pub fn check_no_movement(&self, h: &Host) -> Option<String> {
        if h.printer.get_start_args().contains_key("debuginput") {
            return None;
        }
        for sp in &self.stepper_positions {
            if Some(sp.start_pos) == sp.trig_pos {
                return Some(sp.endstop_name.clone());
            }
        }
        None
    }
}

/// homing.py `Homing` (the homing_state)
#[derive(Default)]
pub struct Homing {
    pub changed_axes: Vec<usize>,
    /// trigger_mcu_pos: stepper name -> trig_pos
    pub trigger_mcu_pos: Vec<(String, i64)>,
    pub adjust_pos: Vec<(String, f64)>,
}

/// rail.get_homing_info()
#[derive(Clone, Copy)]
struct HomingInfo {
    speed: f64,
    position_endstop: f64,
    retract_speed: f64,
    retract_dist: f64,
    positive_dir: bool,
    second_homing_speed: f64,
}

impl Host {
    fn homing_info(&self, rail: usize) -> HomingInfo {
        let r = &self.rails[rail];
        HomingInfo {
            speed: r.homing_speed,
            position_endstop: r.position_endstop,
            retract_speed: r.homing_retract_speed,
            retract_dist: r.homing_retract_dist,
            positive_dir: r.homing_positive_dir,
            second_homing_speed: r.second_homing_speed,
        }
    }

    /// kin.get_steppers(): the rails' steppers in rail order
    fn kin_steppers(&self) -> Vec<usize> {
        self.rails.iter().flat_map(|r| r.steppers.iter().copied()).collect()
    }

    /// HomingMove's toolhead.get_kinematics().get_steppers()
    fn th_kin_steppers(&self, t: Toolhead) -> Vec<usize> {
        match t {
            Toolhead::Main => self.kin_steppers(),
            Toolhead::Manual(i) => self.manual[i].steppers.clone(),
        }
    }

    /// toolhead.get_position()
    fn th_get_position(&self, t: Toolhead) -> Vec<f64> {
        match t {
            Toolhead::Main => self.mh.th.get_position(),
            Toolhead::Manual(i) => self.ms_get_position(i),
        }
    }

    /// toolhead.get_last_move_time()
    fn th_get_last_move_time(&mut self, t: Toolhead) -> f64 {
        match t {
            Toolhead::Main => self.mh.th.get_last_move_time(),
            Toolhead::Manual(i) => self.ms_get_last_move_time(i),
        }
    }

    /// toolhead.dwell(delay)
    fn th_dwell(&mut self, t: Toolhead, delay: f64) {
        match t {
            Toolhead::Main => toolhead::dwell(self, delay),
            Toolhead::Manual(i) => self.ms_dwell(i, delay),
        }
    }

    /// toolhead.drip_move(newpos, speed, drip_completion)
    fn th_drip_move(&mut self, t: Toolhead, newpos: &[f64], speed: f64, completion: &mut dyn DripCompletion) -> CResult {
        match t {
            Toolhead::Main => toolhead::drip_move(self, newpos, speed, completion),
            Toolhead::Manual(i) => self.ms_drip_move(i, newpos, speed, completion),
        }
    }

    /// toolhead.set_position(newpos) (no homing axes)
    fn th_set_position_of(&mut self, t: Toolhead, newpos: &[f64]) -> CResult {
        match t {
            Toolhead::Main => self.th_set_position(newpos, ""),
            Toolhead::Manual(i) => self.ms_set_position(i, newpos),
        }
    }

    /// klippy's printer.is_shutdown()
    pub fn is_shutdown(&self) -> bool {
        self.printer.in_shutdown_state || self.w.borrow().shutdown_msg.is_some()
    }

    // ---- HomingMove ----

    /// `HomingMove._calc_endstop_rate(mcu_endstop, movepos, speed)`
    fn calc_endstop_rate(&self, t: Toolhead, e: usize, movepos: &[f64], speed: f64) -> f64 {
        let startpos = self.th_get_position(t);
        let axes_d: Vec<f64> = movepos.iter().zip(&startpos).map(|(mp, sp)| mp - sp).collect();
        let move_d = py::sum(&axes_d[..3].iter().map(|d| d * d).collect::<Vec<_>>()).sqrt();
        let move_t = move_d / speed;
        let w = self.w.borrow();
        let sc = |c: &[f64]| [c[0], c[1], c[2]];
        let steps: Vec<f64> = self
            .endstop_steppers(e)
            .iter()
            .map(|&s| {
                let st = &w.steppers[s];
                (st.calc_position_from_coord(sc(&startpos)) - st.calc_position_from_coord(sc(movepos))).abs() / st.step_dist
            })
            .collect();
        let max_steps = py::max_of(&steps);
        if max_steps <= 0. {
            return 0.001;
        }
        move_t / max_steps
    }

    /// `HomingMove.calc_toolhead_pos(kin_spos, offsets)`
    pub fn calc_toolhead_pos(&self, kin_spos: &[(usize, f64)], offsets: &[(usize, i64)]) -> Vec<f64> {
        self.calc_toolhead_pos_of(Toolhead::Main, kin_spos, offsets)
    }

    /// `HomingMove.calc_toolhead_pos(kin_spos, offsets)` with its toolhead
    pub fn calc_toolhead_pos_of(&self, t: Toolhead, kin_spos: &[(usize, f64)], offsets: &[(usize, i64)]) -> Vec<f64> {
        let mut kin_spos = kin_spos.to_vec();
        {
            let w = self.w.borrow();
            for s in self.th_kin_steppers(t) {
                let off = offsets.iter().find(|(k, _)| *k == s).map(|(_, o)| *o).unwrap_or(0);
                let e = kin_spos.iter_mut().find(|(k, _)| *k == s).expect("kin_spos has every stepper");
                e.1 += off as f64 * w.steppers[s].step_dist;
            }
        }
        let thpos = self.th_get_position(t);
        if let Toolhead::Manual(i) = t {
            // ManualStepper.calc_position: [stepper_positions[rail name],
            // 0., 0.] (the rail's name is its first stepper's)
            let s = self.manual[i].steppers[0];
            let x = kin_spos.iter().find(|(k, _)| *k == s).unwrap().1;
            let mut out = vec![x, 0., 0.];
            out.extend_from_slice(&thpos[3..]);
            return out;
        }
        // kin.calc_position(kin_spos): the rails' positions by rail name
        let w = self.w.borrow();
        let mut rail_pos = [0.; 3];
        for (i, r) in self.rails.iter().enumerate().take(3) {
            let s = w.stepper_by_name(&r.name).expect("a rail's stepper has its name");
            rail_pos[i] = kin_spos.iter().find(|(k, _)| *k == s).unwrap().1;
        }
        let cpos = self.mh.th.kin.calc_position(rail_pos);
        let mut out = cpos.to_vec();
        out.extend_from_slice(&thpos[3..]);
        out
    }

    /// `StepperPosition.__init__(stepper, endstop_name)`
    fn stepper_position(&self, s: usize, endstop_name: &str) -> StepperPosition {
        let w = self.w.borrow();
        let st = &w.steppers[s];
        let start_pos = st.get_mcu_position(None);
        StepperPosition {
            stepper: s,
            endstop_name: endstop_name.to_string(),
            stepper_name: st.name.clone(),
            start_pos,
            start_cmd_pos: st.mcu_to_commanded_position(start_pos),
            halt_pos: None,
            trig_pos: None,
        }
    }

    /// `StepperPosition.note_home_end(trigger_time)`
    fn note_home_end(&self, sp: &mut StepperPosition, trigger_time: f64) {
        let w = self.w.borrow();
        let st = &w.steppers[sp.stepper];
        sp.halt_pos = Some(st.get_mcu_position(None));
        // MCU_stepper.get_past_mcu_position(print_time)
        let mcu = w.mcus[st.mcu].mcu.as_ref().expect("MCU connected");
        let clock = mcu.clocksync.print_time_to_clock(trigger_time);
        sp.trig_pos = Some(st.sc.find_past_position(clock as u64));
    }

    /// `StepperPosition.verify_no_probe_skew(haltpos)`
    fn verify_no_probe_skew(&self, sp: &StepperPosition) {
        let w = self.w.borrow();
        let new_start_pos = w.steppers[sp.stepper].get_mcu_position(Some(sp.start_cmd_pos));
        if new_start_pos != sp.start_pos {
            log::warning(&format!(
                "Stepper '{}' position skew after probe: pos {} now {}",
                sp.stepper_name, sp.start_pos, new_start_pos
            ));
        }
    }

    /// toolhead.set_position(newpos) without homing axes
    fn th_set_position(&mut self, newpos: &[f64], homing_axes: &str) -> CResult {
        self.toolhead_set_position([newpos[0], newpos[1], newpos[2]], homing_axes)
    }

    /// `HomingMove.homing_move(movepos, speed, probe_pos, triggered,
    /// check_triggered)`: the trigger position
    pub fn homing_move(
        &mut self,
        hm: &mut HomingMove,
        movepos: &[f64],
        speed: f64,
        probe_pos: bool,
        triggered: bool,
        check_triggered: bool,
    ) -> Result<Vec<f64>, CommandError> {
        let t = hm.toolhead;
        // Notify start of homing/probing move
        self.note_hmove_steppers(&hm.endstops);
        self.send_event("homing:homing_move_begin", &[]).map_err(|e| cerr(e.msg))?;
        // Note start location (a manual_stepper's flush_step_generation is
        // the toolhead's)
        toolhead::flush_step_generation(self)?;
        let kin_spos: Vec<(usize, f64)> = {
            let w = self.w.borrow();
            self.th_kin_steppers(t).into_iter().map(|s| (s, w.steppers[s].get_commanded_position())).collect()
        };
        let mut sps = Vec::new();
        for (e, name) in &hm.endstops {
            for s in self.endstop_steppers(*e) {
                sps.push(self.stepper_position(s, name));
            }
        }
        hm.stepper_positions = sps;
        // Start endstop checking
        let print_time = self.th_get_last_move_time(t);
        let mut endstop_triggers = Vec::new();
        for (e, _) in hm.endstops.clone() {
            let rest_time = self.calc_endstop_rate(t, e, movepos, speed);
            // a BLTouch's endstop is its BLTouchProbe (its home_start)
            let wait = if self.blt_endstop() == Some(e) {
                self.blt_home_start(e, print_time, ENDSTOP_SAMPLE_TIME, ENDSTOP_SAMPLE_COUNT, rest_time, triggered)
            } else {
                self.home_start(e, print_time, ENDSTOP_SAMPLE_TIME, ENDSTOP_SAMPLE_COUNT, rest_time, triggered)
            }
            .map_err(cerr)?;
            endstop_triggers.push(wait);
        }
        // multi_complete(printer, endstop_triggers)
        if endstop_triggers.len() != 1 {
            return Err(cerr("kiln-host: homing with more than one endstop at once (multi_complete) is not ported"));
        }
        let live = match crate::extras::live_m::is_live(self) {
            true => self.trigger_rcomp(hm.endstops[0].0).map(|rc| (self.reactor.clone(), rc)),
            false => None,
        };
        let mut all_endstop_trigger = Trigger(endstop_triggers[0].clone(), live);
        self.th_dwell(t, HOMING_START_DELAY);
        // Issue move
        let mut error = None;
        if let Err(e) = self.th_drip_move(t, movepos, speed, &mut all_endstop_trigger) {
            error = Some(format!("Error during homing move: {}", e.0));
        }
        // Wait for endstops to trigger
        let mut trigger_times: Vec<(String, f64)> = Vec::new();
        let move_end_print_time = self.th_get_last_move_time(t);
        for (e, name) in hm.endstops.clone() {
            let trigger_time = match self.home_wait(e, move_end_print_time) {
                Ok(t) => t,
                Err(m) => {
                    if error.is_none() {
                        error = Some(format!("Error during homing {name}: {m}"));
                    }
                    continue;
                }
            };
            if trigger_time > 0. {
                match trigger_times.iter_mut().find(|(n, _)| *n == name) {
                    Some(t) => t.1 = trigger_time,
                    None => trigger_times.push((name, trigger_time)),
                }
            } else if check_triggered && error.is_none() {
                error = Some(format!("No trigger on {name} after full movement"));
            }
        }
        // Determine stepper halt positions
        toolhead::flush_step_generation(self)?;
        let mut sps = std::mem::take(&mut hm.stepper_positions);
        for sp in sps.iter_mut() {
            let tt = trigger_times.iter().find(|(n, _)| *n == sp.endstop_name).map(|(_, t)| *t).unwrap_or(move_end_print_time);
            self.note_home_end(sp, tt);
        }
        hm.stepper_positions = sps;
        let trigpos;
        if probe_pos {
            let mut halt_steps = Vec::new();
            let mut trig_steps = Vec::new();
            for sp in &hm.stepper_positions {
                dict_set(&mut halt_steps, sp.stepper, sp.halt_pos.unwrap() - sp.start_pos);
                dict_set(&mut trig_steps, sp.stepper, sp.trig_pos.unwrap() - sp.start_pos);
            }
            trigpos = self.calc_toolhead_pos_of(t, &kin_spos, &trig_steps);
            let mut haltpos = trigpos.clone();
            if trig_steps != halt_steps {
                haltpos = self.calc_toolhead_pos_of(t, &kin_spos, &halt_steps);
            }
            self.th_set_position_of(t, &haltpos)?;
            for sp in &hm.stepper_positions {
                self.verify_no_probe_skew(sp);
            }
        } else {
            trigpos = movepos.to_vec();
            let mut haltpos = movepos.to_vec();
            let mut over_steps = Vec::new();
            for sp in &hm.stepper_positions {
                dict_set(&mut over_steps, sp.stepper, sp.halt_pos.unwrap() - sp.trig_pos.unwrap());
            }
            if over_steps.iter().any(|(_, v)| *v != 0) {
                self.th_set_position_of(t, movepos)?;
                let halt_kin_spos: Vec<(usize, f64)> = {
                    let w = self.w.borrow();
                    self.th_kin_steppers(t).into_iter().map(|s| (s, w.steppers[s].get_commanded_position())).collect()
                };
                haltpos = self.calc_toolhead_pos_of(t, &halt_kin_spos, &over_steps);
            }
            self.th_set_position_of(t, &haltpos)?;
        }
        // Signal homing/probing move complete
        self.note_hmove_steppers(&hm.endstops);
        if let Err(e) = self.send_event("homing:homing_move_end", &[])
            && error.is_none()
        {
            error = Some(e.msg);
        }
        if let Some(e) = error {
            return Err(cerr(e));
        }
        Ok(trigpos)
    }

    // ---- Homing ----

    /// `Homing._fill_coord(coord)`
    fn fill_coord(&self, coord: &[Option<f64>]) -> Vec<f64> {
        let mut thcoord = self.mh.th.get_position();
        for (i, c) in coord.iter().enumerate() {
            if let Some(v) = c {
                thcoord[i] = *v;
            }
        }
        thcoord
    }

    /// `Homing.set_homed_position(pos)`
    pub fn set_homed_position(&mut self, pos: &[Option<f64>]) -> CResult {
        let p = self.fill_coord(pos);
        self.th_set_position(&p, "")
    }

    /// `Homing._set_start_position(forcepos)`
    fn set_start_position(&mut self, forcepos: &[Option<f64>]) -> CResult {
        let homing_axes: String = (0..3).filter(|&a| forcepos[a].is_some()).map(|a| ['x', 'y', 'z'][a]).collect();
        let startpos = self.fill_coord(forcepos);
        self.th_set_position(&startpos, &homing_axes)
    }

    /// `Homing._retract_move(homing_info, forcepos, movepos)`
    fn retract_move(&mut self, hi: HomingInfo, forcepos: &[Option<f64>], movepos: &[Option<f64>]) -> Result<Vec<f64>, CommandError> {
        // Determine retract position and move to it
        let startpos = self.fill_coord(forcepos);
        let homepos = self.fill_coord(movepos);
        let axes_d: Vec<f64> = homepos.iter().zip(&startpos).map(|(hp, sp)| hp - sp).collect();
        let move_d = py::sum(&axes_d[..3].iter().map(|d| d * d).collect::<Vec<_>>()).sqrt();
        if move_d == 0. {
            return Err(internal("ZeroDivisionError: division by zero"));
        }
        let retract_r = py::min2(1., hi.retract_dist / move_d);
        let retractpos: Vec<f64> = homepos.iter().zip(&axes_d).map(|(hp, ad)| hp - ad * retract_r).collect();
        toolhead::move_to(self, &retractpos, hi.retract_speed)?;
        // Force new kinematic position
        let startpos: Vec<f64> = retractpos.iter().zip(&axes_d).map(|(rp, ad)| rp - ad * retract_r).collect();
        self.th_set_position(&startpos, "")?;
        Ok(homepos)
    }

    /// `Homing._create_probe_gcmd(attempt_num, probe_speed)`
    fn create_probe_gcmd(attempt_num: i64, probe_speed: f64) -> GCodeCommand {
        Host::create_gcode_command(
            "G28",
            "",
            vec![("HOME_ATTEMPT_NUM", attempt_num.to_string()), ("SAMPLES", "1".to_string()), ("PROBE_SPEED", py::repr(probe_speed))],
        )
    }

    /// `Homing._probing_home(probe_session, attempt_num, probe_speed)`
    fn probing_home(&mut self, attempt_num: i64, probe_speed: f64) -> CResult {
        // Run probe
        let gcmd = Self::create_probe_gcmd(attempt_num, probe_speed);
        self.probe_run(&gcmd)?;
        let ppos = self.probe_pull_results()?[0];
        // Update toolhead position
        let mut curpos = self.mh.th.get_position();
        curpos[2] -= ppos.bed_z;
        self.th_set_position(&curpos, "")
    }

    /// `Homing._do_home_z_via_probe(rails, forcepos, movepos)` (batch hw)
    fn do_home_z_via_probe(&mut self, rails: &[usize], forcepos: &[Option<f64>], movepos: &[Option<f64>]) -> CResult {
        if movepos[0].is_some() || movepos[1].is_some() {
            return Err(cerr("Can only home Z with probe:z_virtual_endstop"));
        }
        let hi = self.homing_info(rails[0]);
        // Create probe session
        if !self.has_probe() {
            return Err(internal("kiln-host: a probe:z_virtual_endstop of a probe that is not [probe]"));
        }
        let gcmd = Self::create_probe_gcmd(1, hi.speed);
        self.probe_start_session(&gcmd)?;
        // Alter kinematics class to think printer is at forcepos
        self.set_start_position(forcepos)?;
        // Perform first home
        self.probing_home(1, hi.speed)?;
        // Perform second home
        if py::truthy(hi.retract_dist) {
            self.retract_move(hi, forcepos, movepos)?;
            // Home again
            self.probing_home(2, hi.second_homing_speed)?;
        }
        self.probe_end_session()
    }

    /// `Homing._do_home_rails(rails, forcepos, movepos)`
    fn do_home_rails(&mut self, hs: &mut Homing, rails: &[usize], forcepos: &[Option<f64>], movepos: &[Option<f64>]) -> CResult {
        // Notify of upcoming homing operation
        // (the rails: their indices, for ad5x_resume)
        let args: Vec<EventArg> = rails.iter().map(|&r| EventArg::Val(kiln_config::PyVal::Int(r as i64))).collect();
        self.send_event("homing:home_rails_begin", &args).map_err(|e| cerr(e.msg))?;
        // Alter kinematics class to think printer is at forcepos
        let mut homepos = self.fill_coord(movepos);
        self.set_start_position(forcepos)?;
        // Perform first home
        let endstops: Vec<(usize, String)> = rails.iter().flat_map(|&r| self.rails[r].endstops.clone()).collect();
        let hi = self.homing_info(rails[0]);
        let mut hmove = HomingMove::new(self, &endstops);
        self.homing_move(&mut hmove, &homepos, hi.speed, false, true, true)?;
        // Perform second home
        if py::truthy(hi.retract_dist) {
            homepos = self.retract_move(hi, forcepos, movepos)?;
            // Home again
            hmove = HomingMove::new(self, &endstops);
            self.homing_move(&mut hmove, &homepos, hi.second_homing_speed, false, true, true)?;
            if let Some(name) = hmove.check_no_movement(self) {
                return Err(cerr(format!("Endstop {name} still triggered after retract")));
            }
        }
        // Signal home operation complete
        toolhead::flush_step_generation(self)?;
        hs.trigger_mcu_pos = hmove.stepper_positions.iter().map(|sp| (sp.stepper_name.clone(), sp.trig_pos.unwrap())).collect();
        hs.adjust_pos = Vec::new();
        self.send_event("homing:home_rails_end", &[]).map_err(|e| cerr(e.msg))?;
        // its handlers: endstop_phase's (stage 15), in their order
        self.endstop_phase_home_rails_end(hs, rails)?;
        if hs.adjust_pos.iter().any(|(_, v)| py::truthy(*v)) {
            // Apply any homing offsets
            let homepos = self.mh.th.get_position();
            let kin_spos = {
                let w = self.w.borrow();
                let mut rail_pos = [0.; 3];
                for (i, r) in self.rails.iter().enumerate().take(3) {
                    let s = w.stepper_by_name(&r.name).expect("a rail's stepper has its name");
                    let adj = hs.adjust_pos.iter().find(|(n, _)| *n == w.steppers[s].name).map(|(_, v)| *v).unwrap_or(0.);
                    rail_pos[i] = w.steppers[s].get_commanded_position() + adj;
                }
                rail_pos
            };
            let newpos = self.mh.th.kin.calc_position(kin_spos);
            let mut homepos = homepos;
            for axis in 0..3 {
                if forcepos[axis].is_some() {
                    homepos[axis] = newpos[axis];
                }
            }
            self.th_set_position(&homepos, "")?;
        }
        Ok(())
    }

    /// `Homing.home_rails(rails, forcepos, movepos)`
    fn home_rails(&mut self, hs: &mut Homing, rails: &[usize], forcepos: &[Option<f64>], movepos: &[Option<f64>]) -> CResult {
        // Check if this is actually a Z home via probe request
        let endstops: Vec<usize> = rails.iter().flat_map(|&r| self.rails[r].endstops.iter().map(|(e, _)| *e)).collect();
        for &e in &endstops {
            if let crate::endstop::Endstop::Other(what) = &self.pkg_m1.endstops[e] {
                return Err(cerr(format!("kiln-host: homing with {what} is not ported")));
            }
        }
        let probe_endstops: Vec<bool> = endstops.iter().map(|&e| matches!(self.pkg_m1.endstops[e], crate::endstop::Endstop::Probe)).collect();
        if probe_endstops.iter().any(|&b| b) {
            // Perform Z home via probe
            if probe_endstops.len() != 1 {
                return Err(cerr("Can't home to mix of probe:z_virtual_endstop rails"));
            }
            self.do_home_z_via_probe(rails, forcepos, movepos)?;
        } else {
            // Perform normal home to endstops
            self.do_home_rails(hs, rails, forcepos, movepos)?;
        }
        let axes = CPyVal::List(hs.changed_axes.iter().map(|&a| CPyVal::Int(a as i64)).collect());
        self.send_event("homing:home_axes", &[EventArg::Val(axes)]).map_err(|e| cerr(e.msg))
    }

    /// corexy.py / cartesian.py `home(homing_state)`
    fn kin_home(&mut self, hs: &mut Homing) -> CResult {
        // Each axis is homed independently and in order
        for axis in hs.changed_axes.clone() {
            // Determine movement
            let (position_min, position_max) = self.rails[axis].get_range();
            let hi = self.homing_info(axis);
            let mut homepos = [None, None, None, None];
            homepos[axis] = Some(hi.position_endstop);
            let mut forcepos = homepos;
            let f = forcepos[axis].unwrap();
            if hi.positive_dir {
                forcepos[axis] = Some(f - 1.5 * (hi.position_endstop - position_min));
            } else {
                forcepos[axis] = Some(f + 1.5 * (position_max - hi.position_endstop));
            }
            // Perform homing
            self.home_rails(hs, &[axis], &forcepos, &homepos)?;
        }
        Ok(())
    }

    // ---- PrinterHoming ----

    /// `PrinterHoming.manual_home(toolhead, endstops, pos, speed,
    /// probe_pos, triggered, check_triggered)` (the main toolhead)
    pub fn manual_home(
        &mut self,
        endstops: &[(usize, String)],
        pos: &[f64],
        speed: f64,
        probe_pos: bool,
        triggered: bool,
        check_triggered: bool,
    ) -> Result<Vec<f64>, CommandError> {
        self.manual_home_with(Toolhead::Main, endstops, pos, speed, probe_pos, triggered, check_triggered)
    }

    /// `PrinterHoming.manual_home(toolhead, ...)` with its toolhead (a
    /// manual_stepper's do_homing_move)
    #[allow(clippy::too_many_arguments)]
    pub fn manual_home_with(
        &mut self,
        toolhead: Toolhead,
        endstops: &[(usize, String)],
        pos: &[f64],
        speed: f64,
        probe_pos: bool,
        triggered: bool,
        check_triggered: bool,
    ) -> Result<Vec<f64>, CommandError> {
        let mut hmove = HomingMove::with_toolhead(self, endstops, toolhead);
        match self.homing_move(&mut hmove, pos, speed, probe_pos, triggered, check_triggered) {
            Ok(epos) => Ok(epos),
            Err(e) if is_command_error(&e) && self.is_shutdown() => Err(cerr("Homing failed due to printer shutdown")),
            Err(e) => Err(e),
        }
    }

    /// `PrinterHoming.probing_move(mcu_probe, pos, speed, check_movement)`
    pub fn probing_move(&mut self, mcu_probe: usize, pos: &[f64], speed: f64, check_movement: bool) -> Result<Vec<f64>, CommandError> {
        let endstops = [(mcu_probe, "probe".to_string())];
        let mut hmove = HomingMove::new(self, &endstops);
        let epos = match self.homing_move(&mut hmove, pos, speed, true, true, true) {
            Ok(epos) => epos,
            Err(e) if is_command_error(&e) && self.is_shutdown() => return Err(cerr("Probing failed due to printer shutdown")),
            Err(e) => return Err(e),
        };
        if check_movement && hmove.check_no_movement(self).is_some() {
            return Err(cerr("Probe triggered prior to movement"));
        }
        Ok(epos)
    }

    /// `PrinterHoming.cmd_G28(gcmd)`
    pub fn cmd_g28(&mut self, gcmd: &GCodeCommand) -> CResult {
        // Move to origin
        let mut axes = Vec::new();
        for (pos, axis) in ["X", "Y", "Z"].iter().enumerate() {
            if gcmd.get_command_parameters().contains_key(axis) {
                axes.push(pos);
            }
        }
        if axes.is_empty() {
            axes = vec![0, 1, 2];
        }
        let mut homing_state = Homing { changed_axes: axes, ..Default::default() };
        match self.kin_home(&mut homing_state) {
            Ok(()) => Ok(()),
            Err(e) if is_command_error(&e) => {
                if self.is_shutdown() {
                    return Err(cerr("Homing failed due to printer shutdown"));
                }
                self.motor_off()?;
                Err(e)
            }
            Err(e) => Err(e),
        }
    }
}

/// a printer.command_error (not another Python exception)
fn is_command_error(e: &CommandError) -> bool {
    !crate::gcode::is_internal(e)
}
