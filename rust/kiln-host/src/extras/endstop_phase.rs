//! extras/endstop_phase.py (stage 15): EndstopPhase (a stepper's endstop
//! trigger adjusted to its TMC phase: homing's set_stepper_adjustment,
//! applied by homing.rs's _do_home_rails), EndstopPhases
//! (ENDSTOP_PHASE_CALIBRATE, the phase statistics of every homed rail
//! stepper, its status) and PhaseCalc. The config is kiln-config's shape
//! (modules/optional.rs); the homing:home_rails_end handlers run in
//! klippy's registration order (Host.opt.endstop_phase.handlers).
//!
//! In batch mode (debugoutput) the TMC phase is unknown (0) and the
//! endstop accuracy is the full phase count, as klippy's.

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::optional::{self as sopt, EndstopPhase as Config, TRINAMIC_DRIVERS};
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::GCodeCommand;
use kiln_motion::py;
use kiln_serial::log;

use super::homing::Homing;
use crate::gcode::{cerr, internal, CResult};
use crate::load;
use crate::printer::Host;
use crate::pyval::PyVal;

/// endstop_phase.PhaseCalc
#[derive(Clone, Debug)]
pub struct PhaseCalc {
    pub name: String,
    pub phases: Option<i64>,
    /// the TMC driver (Host.pkg_t.tmc.drivers index)
    pub tmc_module: Option<usize>,
    pub phase_history: Option<Vec<i64>>,
    pub last_phase: Option<i64>,
    pub last_mcu_position: Option<i64>,
    pub is_primary: bool,
    pub stats_only: bool,
}

impl PhaseCalc {
    #[optimize(size)]
    fn new(name: &str, phases: Option<i64>) -> PhaseCalc {
        PhaseCalc {
            name: name.to_string(),
            phases,
            tmc_module: None,
            phase_history: None,
            last_phase: None,
            last_mcu_position: None,
            is_primary: false,
            stats_only: false,
        }
    }
}

/// A homing:home_rails_end handler in registration order
#[derive(Clone, Copy, Debug)]
pub enum Handler {
    /// EndstopPhase.handle_home_rails_end of section i
    Phase(usize),
    /// EndstopPhases.handle_home_rails_end
    Phases,
}

/// Which PhaseCalc EndstopPhases tracks for a stepper: an EndstopPhase
/// section's own, or one of its own (stats only)
#[derive(Clone, Copy, Debug)]
pub enum PcRef {
    Section(usize),
    Own(usize),
}

/// EndstopPhase sections and the EndstopPhases object (Host.opt.endstop_phase)
#[derive(Default)]
pub struct EndstopPhases {
    pub sections: Vec<(Config, PhaseCalc)>,
    pub own: Vec<PhaseCalc>,
    /// self.tracking: stepper name -> PhaseCalc, in insertion order
    pub tracking: Vec<(String, PcRef)>,
    pub handlers: Vec<Handler>,
}

#[optimize(size)]
fn with_state<R>(p: &Printer, f: impl FnOnce(&mut EndstopPhases) -> R) -> R {
    let m = super::modules(p);
    let mut b = m.borrow_mut();
    f(b.x.opt.endstop_phase.get_or_insert_with(Default::default))
}

// endstop_phase.load_config (EndstopPhases.__init__)
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = sopt::endstop_phases_config(p, config)?;
    load::ported(p, &["ENDSTOP_PHASE_CALIBRATE"])?;
    with_state(p, |st| st.handlers.push(Handler::Phases));
    Ok(Rc::new(o))
}

// endstop_phase.load_config_prefix (EndstopPhase.__init__)
#[optimize(size)]
pub fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    // its home_rails_end handler comes before load_object("endstop_phase")
    // registers the module's
    let i = with_state(p, |st| {
        let i = st.sections.len();
        st.handlers.push(Handler::Phase(i));
        i
    });
    let c = sopt::endstop_phase_config(p, config)?;
    let pc = PhaseCalc::new(&c.name, Some(c.phases));
    with_state(p, |st| st.sections.push((c.clone(), pc)));
    // PhaseCalc.lookup_tmc at klippy:connect
    load::on_with(p, "klippy:connect", move |h, _| {
        let name = h.ep().sections[i].1.name.clone();
        let tmc = h.ep_find_tmc(&name);
        let pc = &mut h.ep().sections[i].1;
        pc.tmc_module = tmc;
        if let Some(n) = pc.phases {
            pc.phase_history = Some(vec![0; n as usize]);
        }
        Ok(())
    });
    Ok(Rc::new(c))
}

impl Host {
    #[optimize(size)]
    fn ep(&mut self) -> &mut EndstopPhases {
        self.opt.endstop_phase.as_mut().expect("[endstop_phase]")
    }

    #[optimize(size)]
    fn ep_pc(&mut self, r: PcRef) -> &mut PhaseCalc {
        let ep = self.ep();
        match r {
            PcRef::Section(i) => &mut ep.sections[i].1,
            PcRef::Own(i) => &mut ep.own[i],
        }
    }

    /// PhaseCalc.lookup_tmc's driver: the first TRINAMIC_DRIVERS type with
    /// a section for the stepper
    #[optimize(size)]
    fn ep_find_tmc(&self, name: &str) -> Option<usize> {
        for driver in TRINAMIC_DRIVERS {
            let section = format!("{driver} {name}");
            if let Some(i) = self.pkg_t.tmc.drivers.iter().position(|t| t.section == section) {
                return Some(i);
            }
        }
        None
    }

    /// tmc.TMCCommandHelper.get_phase_offset
    #[optimize(size)]
    fn ep_phase_offset(&self, t: usize) -> (Option<i64>, i64) {
        let d = &self.pkg_t.tmc.drivers[t];
        (d.mcu_phase_offset, d.get_phases())
    }

    // PhaseCalc.lookup_tmc (EndstopPhases' own trackers)
    #[optimize(size)]
    fn ep_lookup_tmc(&mut self, mut pc: PhaseCalc) -> PhaseCalc {
        if let Some(t) = self.ep_find_tmc(&pc.name) {
            pc.tmc_module = Some(t);
            if pc.phases.is_none() {
                pc.phases = Some(self.ep_phase_offset(t).1);
            }
        }
        if let Some(n) = pc.phases {
            pc.phase_history = Some(vec![0; n.max(0) as usize]);
        }
        pc
    }

    // PhaseCalc.calc_phase(stepper, trig_mcu_pos)
    #[optimize(size)]
    fn ep_calc_phase(&mut self, r: PcRef, trig_mcu_pos: i64) -> Result<i64, kiln_motion::CommandError> {
        let (tmc, name) = {
            let pc = self.ep_pc(r);
            (pc.tmc_module, pc.name.clone())
        };
        let mut mcu_phase_offset = 0;
        if let Some(t) = tmc {
            match self.ep_phase_offset(t).0 {
                Some(o) => mcu_phase_offset = o,
                None => {
                    if !self.printer.get_start_args().contains_key("debugoutput") {
                        return Err(cerr(format!("Stepper {name} phase unknown")));
                    }
                }
            }
        }
        let pc = self.ep_pc(r);
        let phases = pc.phases.unwrap_or(0);
        if phases == 0 {
            return Err(internal("ZeroDivisionError: division by zero"));
        }
        let phase = (trig_mcu_pos + mcu_phase_offset).rem_euclid(phases);
        if let Some(h) = pc.phase_history.as_mut() {
            h[phase as usize] += 1;
        }
        pc.last_phase = Some(phase);
        pc.last_mcu_position = Some(trig_mcu_pos);
        Ok(phase)
    }

    // EndstopPhase.align_endstop(rail)
    #[optimize(size)]
    fn ep_align_endstop(&self, c: &Config, rail: usize) -> f64 {
        let Some(endstop_phase) = c.endstop_phase.filter(|_| c.endstop_align_zero) else { return 0. };
        // Adjust the endstop position so 0.0 is always at a full step
        let microsteps = c.phases.div_euclid(4);
        let half_microsteps = microsteps.div_euclid(2);
        let phase_offset = ((endstop_phase + half_microsteps).rem_euclid(microsteps) - half_microsteps) as f64 * c.step_dist;
        let full_step = microsteps as f64 * c.step_dist;
        let pe = self.rails[rail].position_endstop;
        // int(pe / full_step + .5) * full_step - pe + phase_offset
        ((pe / full_step + 0.5).trunc() * full_step - pe) + phase_offset
    }

    // EndstopPhase.get_homed_offset(stepper, trig_mcu_pos)
    #[optimize(size)]
    fn ep_get_homed_offset(&mut self, i: usize, trig_mcu_pos: i64) -> Result<f64, kiln_motion::CommandError> {
        let phase = self.ep_calc_phase(PcRef::Section(i), trig_mcu_pos)?;
        let c = &mut self.ep().sections[i].0;
        let Some(endstop_phase) = c.endstop_phase else {
            log::info(&format!("Setting {} endstop phase to {phase}", c.name));
            c.endstop_phase = Some(phase);
            return Ok(0.);
        };
        let mut delta = (phase - endstop_phase).rem_euclid(c.phases);
        if delta >= c.phases - c.endstop_phase_accuracy {
            delta -= c.phases;
        } else if delta > c.endstop_phase_accuracy {
            return Err(cerr(format!("Endstop {} incorrect phase (got {phase} vs {endstop_phase})", c.name)));
        }
        Ok(delta as f64 * c.step_dist)
    }

    // EndstopPhase.handle_home_rails_end(homing_state, rails)
    #[optimize(size)]
    fn ep_phase_home_rails_end(&mut self, i: usize, hs: &mut Homing, rails: &[usize]) -> CResult {
        for &rail in rails {
            // rail.get_endstops()[0][0].get_steppers()[0]: the rail's first
            // stepper (its endstop's steppers start with the rail's own)
            let stepper = self.rails[rail].steppers[0];
            let sname = self.w.borrow().steppers[stepper].name.clone();
            let c = self.ep().sections[i].0.clone();
            if sname == c.name {
                let trig_mcu_pos = trigger_position(hs, &c.name)?;
                let align = self.ep_align_endstop(&c, rail);
                let offset = self.ep_get_homed_offset(i, trig_mcu_pos)?;
                // homing_state.set_stepper_adjustment(name, align + offset)
                set_adjustment(hs, &c.name, align + offset);
                return Ok(());
            }
        }
        Ok(())
    }

    // EndstopPhases.update_stepper(stepper, trig_mcu_pos, is_primary)
    #[optimize(size)]
    fn ep_update_stepper(&mut self, stepper_name: &str, trig_mcu_pos: i64, is_primary: bool) -> CResult {
        let found = self.ep().tracking.iter().find(|(n, _)| n == stepper_name).map(|(_, r)| *r);
        let r = match found {
            Some(r) => r,
            None => {
                // Check if stepper has an endstop_phase config section defined
                let sec = self.ep().sections.iter().position(|(c, _)| c.name == stepper_name);
                let r = match sec {
                    Some(i) => PcRef::Section(i),
                    None => {
                        // Create new PhaseCalc tracker
                        let mut pc = PhaseCalc::new(stepper_name, None);
                        pc.stats_only = true;
                        let pc = self.ep_lookup_tmc(pc);
                        let ep = self.ep();
                        ep.own.push(pc);
                        PcRef::Own(ep.own.len() - 1)
                    }
                };
                self.ep().tracking.push((stepper_name.to_string(), r));
                r
            }
        };
        let pc = self.ep_pc(r);
        if pc.phase_history.is_none() {
            return Ok(());
        }
        if is_primary {
            pc.is_primary = true;
        }
        if pc.stats_only {
            self.ep_calc_phase(r, trig_mcu_pos)?;
        }
        Ok(())
    }

    // EndstopPhases.handle_home_rails_end(homing_state, rails)
    #[optimize(size)]
    fn ep_phases_home_rails_end(&mut self, hs: &mut Homing, rails: &[usize]) -> CResult {
        for &rail in rails {
            let mut is_primary = true;
            for s in self.rails[rail].steppers.clone() {
                let sname = self.w.borrow().steppers[s].name.clone();
                let trig_mcu_pos = trigger_position(hs, &sname)?;
                self.ep_update_stepper(&sname, trig_mcu_pos, is_primary)?;
                is_primary = false;
            }
        }
        Ok(())
    }

    /// The homing:home_rails_end handlers of endstop_phase, in klippy's
    /// order (homing.rs's _do_home_rails; a no-op without the module)
    #[optimize(size)]
    pub fn endstop_phase_home_rails_end(&mut self, hs: &mut Homing, rails: &[usize]) -> CResult {
        let Some(ep) = self.opt.endstop_phase.as_ref() else { return Ok(()) };
        for h in ep.handlers.clone() {
            match h {
                Handler::Phase(i) => self.ep_phase_home_rails_end(i, hs, rails)?,
                Handler::Phases => self.ep_phases_home_rails_end(hs, rails)?,
            }
        }
        Ok(())
    }

    // EndstopPhases.cmd_ENDSTOP_PHASE_CALIBRATE
    #[optimize(size)]
    fn ep_cmd_calibrate(&mut self, gcmd: &GCodeCommand) -> CResult {
        let Some(stepper_name) = gcmd.params.get("STEPPER").cloned() else {
            return self.ep_report_stats();
        };
        let r = self.ep().tracking.iter().find(|(n, _)| *n == stepper_name).map(|(_, r)| *r);
        let Some(r) = r.filter(|&r| self.ep_pc(r).phase_history.is_some()) else {
            return Err(cerr(format!("Stats not available for stepper {stepper_name}")));
        };
        let (endstop_phase, phases) = self.ep_generate_stats(&stepper_name, r)?;
        if !self.ep_pc(r).is_primary {
            return Ok(());
        }
        let section = format!("endstop_phase {stepper_name}");
        self.printer.configfile().borrow_mut().remove_section(&section);
        self.configfile_set(&section, "trigger_phase", &format!("{endstop_phase}/{phases}"));
        self.respond_info("The SAVE_CONFIG command will update the printer config\nfile with these parameters and restart the printer.", true);
        Ok(())
    }

    // EndstopPhases.generate_stats(stepper_name, phase_calc)
    #[optimize(size)]
    fn ep_generate_stats(&mut self, stepper_name: &str, r: PcRef) -> Result<(i64, i64), kiln_motion::CommandError> {
        let phase_history = self.ep_pc(r).phase_history.clone().unwrap_or_default();
        let wph: Vec<i64> = phase_history.iter().chain(phase_history.iter()).copied().collect();
        let phases = phase_history.len() as i64;
        let half_phases = phases.div_euclid(2);
        // res.sort(); best = res[0][1]: the smallest (cost, phase) (a scan,
        // not a sort: no sort of its own in the binary)
        let mut res: Option<(i64, i64)> = None;
        for i in 0..phases {
            let phase = i + half_phases;
            let cost: i64 = (i..i + phases).map(|j| wph[j as usize] * (j - phase).abs()).sum();
            if res.is_none_or(|r| (cost, phase) < r) {
                res = Some((cost, phase));
            }
        }
        let Some((_, best)) = res else {
            return Err(internal("IndexError: list index out of range"));
        };
        // (best is half_phases .. phases + half_phases: j indexes wph)
        let found: Vec<i64> = (best - half_phases..best + half_phases).filter(|&j| wph[j as usize] != 0).collect();
        let best_phase = best.rem_euclid(phases);
        let (Some(&lo), Some(&hi)) = (found.first(), found.last()) else {
            return Err(internal("IndexError: list index out of range"));
        };
        let (lo, hi) = (lo.rem_euclid(phases), hi.rem_euclid(phases));
        self.respond_info(&format!("{stepper_name}: trigger_phase={best_phase}/{phases} (range {lo} to {hi})"), true);
        Ok((best_phase, phases))
    }

    // EndstopPhases.report_stats
    #[optimize(size)]
    fn ep_report_stats(&mut self) -> CResult {
        if self.ep().tracking.is_empty() {
            self.respond_info("No steppers found. (Be sure to home at least once.)", true);
            return Ok(());
        }
        // sorted(self.tracking.keys()) (the names are unique)
        let tracking = self.ep().tracking.clone();
        let mut names: Vec<String> = tracking.iter().map(|(n, _)| n.clone()).collect();
        kiln_py::sort(&mut names);
        for stepper_name in names {
            let r = tracking.iter().find(|(n, _)| *n == stepper_name).map(|(_, r)| *r).expect("a tracked stepper");
            if !self.ep_pc(r).is_primary {
                continue;
            }
            self.ep_generate_stats(&stepper_name, r)?;
        }
        Ok(())
    }

    /// EndstopPhases.get_status; None: not the module's object
    #[optimize(size)]
    pub fn endstop_phase_status(&self, name: &str) -> Option<PyVal> {
        if name != "endstop_phase" {
            return None;
        }
        let ep = self.opt.endstop_phase.as_ref()?;
        let mut lh = Vec::new();
        for (n, r) in &ep.tracking {
            let pc = match *r {
                PcRef::Section(i) => &ep.sections[i].1,
                PcRef::Own(i) => &ep.own[i],
            };
            if pc.phase_history.is_none() {
                continue;
            }
            let opt = |v: Option<i64>| v.map(|v| PyVal::Int(v as i128)).unwrap_or(PyVal::None);
            let d = PyVal::dict(vec![("phase", opt(pc.last_phase)), ("phases", opt(pc.phases)), ("mcu_position", opt(pc.last_mcu_position))]);
            lh.push((PyVal::Str(n.clone()), d));
        }
        Some(PyVal::dict(vec![("last_home", PyVal::Dict(lh))]))
    }

    #[optimize(size)]
    pub fn endstop_phase_command(&mut self, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
        self.opt.endstop_phase.as_ref()?;
        Some(match name {
            "ENDSTOP_PHASE_CALIBRATE" => self.ep_cmd_calibrate(gcmd),
            _ => return None,
        })
    }
}

/// Homing.get_trigger_position(stepper_name) (a KeyError for a stepper
/// the homing move didn't track)
#[optimize(size)]
fn trigger_position(hs: &Homing, name: &str) -> Result<i64, kiln_motion::CommandError> {
    hs.trigger_mcu_pos
        .iter()
        .find(|(n, _)| n == name)
        .map(|(_, v)| *v)
        .ok_or_else(|| internal(format!("KeyError: {}", py::repr_str(name))))
}

/// Homing.set_stepper_adjustment(stepper_name, adjustment)
#[optimize(size)]
fn set_adjustment(hs: &mut Homing, name: &str, adjustment: f64) {
    match hs.adjust_pos.iter_mut().find(|(n, _)| n == name) {
        Some(e) => e.1 = adjustment,
        None => hs.adjust_pos.push((name.to_string(), adjustment)),
    }
}
