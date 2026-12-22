//! The optional upstream modules an AD5X can switch on without new
//! hardware (stage 9's module list, docs/bleeding-edge.md "Stage 9: print
//! path"), their runtime; the config shapes are kiln-config's
//! (modules/optional.rs):
//! - extras/sdcard_loop.py: SDCARD_LOOP_BEGIN/END/DESIST
//! - extras/homing_heaters.py: heaters off during homing moves
//! - extras/board_pins.py: pin aliases (config only)
//! - extras/skew_correction.py: the skew transform, its four commands

use std::cell::RefCell;
use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::optional as sopt;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::gcode_move::MoveTransform;
use kiln_motion::py;
use kiln_motion::toolhead::{ThHost, ToolHead};
use kiln_motion::CommandError;
use kiln_serial::log;

use crate::gcode::{cerr, CResult};
use crate::load;
use crate::printer::Host;

/// The modules' runtime state (Host.opt)
#[derive(Default)]
pub struct State {
    /// sdcard_loop's loop_stack: (count, file position)
    pub loop_stack: Option<Vec<(i64, i128)>>,
    pub homing_heaters: Option<HomingHeaters>,
    pub skew: Option<Rc<RefCell<Skew>>>,
    /// stage 12: bed_screws.BedScrews
    pub bed_screws: Option<super::bed_screws::BedScrews>,
    /// stage 15: axis_twist_compensation.AxisTwistCompensation
    pub axis_twist: Option<super::axis_twist_compensation::AxisTwist>,
    /// stage 15: endstop_phase.EndstopPhase sections and EndstopPhases
    pub endstop_phase: Option<super::endstop_phase::EndstopPhases>,
    /// stage 15: buttons.PrinterButtons and the gcode_buttons
    pub buttons: Option<super::buttons::Buttons>,
    /// the steppers of the homing move being started or ended (its
    /// endstops' get_steppers(), names), for homing_heaters' check
    pub hmove_steppers: Vec<String>,
    /// batch hw: the homing move's endstops (hmove.get_mcu_endstops(),
    /// for the TMC virtual endstops, tmc_vpin.rs)
    pub hmove_endstops: Vec<usize>,
}

pub struct HomingHeaters {
    pub disable_heaters: Option<Vec<String>>,
    pub flaky_steppers: Option<Vec<String>>,
    /// target_save, by heater name (dict order)
    pub target_save: Vec<(String, f64)>,
}

/// skew_correction.PrinterSkew's runtime
pub struct Skew {
    pub name: String,
    pub current_profile_name: String,
    pub xy_factor: f64,
    pub xz_factor: f64,
    pub yz_factor: f64,
    pub profiles: Vec<(String, f64, f64, f64)>,
    /// next_transform (None: bed_mesh's base transform or the toolhead)
    pub next: Option<Rc<dyn MoveTransform>>,
}

// ---- sdcard_loop.py ----

// sdcard_loop.SDCardLoop.__init__
pub fn sdcard_loop_load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = sopt::sdcard_loop_config(p, config)?;
    load::ported(p, &["SDCARD_LOOP_BEGIN", "SDCARD_LOOP_END", "SDCARD_LOOP_DESIST"])?;
    super::modules(p).borrow_mut().x.opt.loop_stack = Some(Vec::new());
    Ok(Rc::new(c))
}

// ---- homing_heaters.py ----

// homing_heaters.HomingHeaters.__init__
pub fn homing_heaters_load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = sopt::homing_heaters_config(p, config)?;
    super::modules(p).borrow_mut().x.opt.homing_heaters =
        Some(HomingHeaters { disable_heaters: c.heaters.clone(), flaky_steppers: c.steppers.clone(), target_save: Vec::new() });
    load::on(p, "klippy:connect", |h, _| h.homing_heaters_connect());
    load::on(p, "homing:homing_move_begin", |h, _| {
        h.homing_heaters_move(true);
        Ok(())
    });
    load::on(p, "homing:homing_move_end", |h, _| {
        h.homing_heaters_move(false);
        Ok(())
    });
    Ok(Rc::new(c))
}

// ---- board_pins.py: config only (kiln-config) ----

// ---- skew_correction.py ----

// skew_correction.PrinterSkew.__init__
pub fn skew_correction_load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = sopt::skew_correction_config(p, config)?;
    load::ported(p, &["GET_CURRENT_SKEW", "CALC_MEASURED_SKEW", "SET_SKEW", "SKEW_PROFILE"])?;
    super::modules(p).borrow_mut().x.opt.skew = Some(Rc::new(RefCell::new(Skew {
        name: c.name.clone(),
        current_profile_name: String::new(),
        xy_factor: 0.,
        xz_factor: 0.,
        yz_factor: 0.,
        profiles: c.profiles.clone(),
        next: None,
    })));
    // _handle_connect: the transform at the head of gcode_move's chain
    load::on(p, "klippy:connect", |h, _| {
        let sk = h.opt.skew.clone().unwrap();
        let prev = h.mh.gm.set_move_transform(Some(Rc::new(SkewTransform(sk.clone()))));
        sk.borrow_mut().next = prev;
        Ok(())
    });
    Ok(Rc::new(c))
}

// skew_correction.calc_skew_factor (math.sqrt and math.acos raise
// ValueError outside their domain, the division ZeroDivisionError:
// internal errors, as in Python)
fn calc_skew_factor(ac: f64, bd: f64, ad: f64) -> Result<f64, CommandError> {
    let domain = || crate::gcode::internal("ValueError: math domain error");
    let s2 = 2. * ac * ac + 2. * bd * bd - 4. * ad * ad;
    if s2 < 0. {
        return Err(domain());
    }
    let side = s2.sqrt() / 2.;
    let den = 2. * side * ad;
    if den == 0. {
        return Err(crate::gcode::internal("ZeroDivisionError: division by zero"));
    }
    let c = (ac * ac - side * side - ad * ad) / den;
    if !(-1.0..=1.0).contains(&c) {
        return Err(domain());
    }
    Ok((std::f64::consts::PI / 2. - c.acos()).tan())
}

/// math.degrees(x): x * (180.0 / pi)
fn degrees(x: f64) -> f64 {
    x * (180.0 / std::f64::consts::PI)
}

impl Skew {
    // PrinterSkew.calc_skew
    fn calc_skew(&self, pos: &[f64]) -> Vec<f64> {
        let skewed_x = pos[0] - pos[1] * self.xy_factor - pos[2] * (self.xz_factor - (self.xy_factor * self.yz_factor));
        let skewed_y = pos[1] - pos[2] * self.yz_factor;
        let mut v = vec![skewed_x, skewed_y];
        v.extend_from_slice(&pos[2..]);
        v
    }
    // PrinterSkew.calc_unskew
    fn calc_unskew(&self, pos: &[f64]) -> Vec<f64> {
        let skewed_x = pos[0] + pos[1] * self.xy_factor + pos[2] * self.xz_factor;
        let skewed_y = pos[1] + pos[2] * self.yz_factor;
        let mut v = vec![skewed_x, skewed_y];
        v.extend_from_slice(&pos[2..]);
        v
    }
}

struct SkewTransform(Rc<RefCell<Skew>>);

impl MoveTransform for SkewTransform {
    // PrinterSkew.move
    fn move_to(&self, h: &mut dyn ThHost, newpos: &[f64], speed: f64) -> Result<(), CommandError> {
        let (corrected, next) = {
            let s = self.0.borrow();
            (s.calc_skew(newpos), s.next.clone())
        };
        match next {
            Some(t) => t.move_to(h, &corrected, speed),
            None => kiln_motion::toolhead::move_to(h, &corrected, speed),
        }
    }
    // PrinterSkew.get_position
    fn get_position(&self, th: &ToolHead) -> Vec<f64> {
        let next = self.0.borrow().next.clone();
        let pos = match next {
            Some(t) => t.get_position(th),
            None => th.get_position(),
        };
        self.0.borrow().calc_unskew(&pos)
    }
}

impl Host {
    // ---- sdcard_loop ----

    // SDCardLoop.cmd_SDCARD_LOOP_BEGIN
    fn cmd_sdcard_loop_begin(&mut self, gcmd: &GCodeCommand) -> CResult {
        let count = py::int_to_i64(gcmd.get_int("COUNT", None, Check { minval: Some(kiln_motion::gcode::Num::I(0)), ..Check::NONE })?.unwrap());
        // loop_begin
        if !self.vsd_cmd_from_sd() {
            return Err(cerr("Only permitted in SD file."));
        }
        let pos = self.vsd().next_file_position;
        self.opt.loop_stack.as_mut().unwrap().push((count, pos));
        Ok(())
    }

    // SDCardLoop.cmd_SDCARD_LOOP_END
    fn cmd_sdcard_loop_end(&mut self) -> CResult {
        // loop_end
        if !self.vsd_cmd_from_sd() {
            return Err(cerr("Only permitted in SD file."));
        }
        let stack = self.opt.loop_stack.as_mut().unwrap();
        // If the stack is empty, no need to skip back
        let Some((count, position)) = stack.pop() else { return Ok(()) };
        if count == 0 {
            // Infinite loop
            stack.push((0, position));
            self.vsd().next_file_position = position;
        } else if count == 1 {
            // Last repeat
        } else {
            // At the next opportunity, seek back to the start of the loop
            stack.push((count - 1, position));
            self.vsd().next_file_position = position;
        }
        Ok(())
    }

    // SDCardLoop.cmd_SDCARD_LOOP_DESIST
    fn cmd_sdcard_loop_desist(&mut self) -> CResult {
        if self.vsd_cmd_from_sd() {
            return Err(cerr("Only permitted outside of a SD file."));
        }
        log::info("Desisting existing SD loops");
        self.opt.loop_stack.as_mut().unwrap().clear();
        Ok(())
    }

    /// virtual_sdcard.is_cmd_from_sd()
    fn vsd_cmd_from_sd(&mut self) -> bool {
        self.vsd.is_some() && self.vsd().cmd_from_sd
    }

    // ---- homing_heaters ----

    // HomingHeaters.handle_connect: the default heater list (its checks
    // are the config shape's connect handler, kiln-config optional.rs)
    fn homing_heaters_connect(&mut self) -> kiln_config::Result<()> {
        let all_heaters: Vec<String> = match self.printer.lookup::<kiln_config::modules::heaters::Heaters>("heaters") {
            Ok(ph) => ph.borrow().available_heaters.clone(),
            Err(_) => Vec::new(),
        };
        let hh = self.opt.homing_heaters.as_mut().unwrap();
        if hh.disable_heaters.is_none() {
            hh.disable_heaters = Some(all_heaters);
        }
        // the homing moves look each name up with lookup_heater (short
        // names): a heater_generic's object name ("heater_generic
        // chamber", in the default list) raises klippy's "Unknown heater"
        // at the first homing move (stage 17: not ported, refused here)
        let names = hh.disable_heaters.clone().unwrap_or_default();
        for n in names {
            if self.pkg_h.heater_index(&n).is_none() {
                return Err(crate::load::not_ported(format!("homing_heaters with heater '{n}' (klippy's Unknown heater error at homing)")));
            }
        }
        Ok(())
    }

    /// The homing move's steppers for homing_heaters (homing.rs calls it
    /// before homing:homing_move_begin)
    pub fn note_hmove_steppers(&mut self, endstops: &[(usize, String)]) {
        self.opt.hmove_endstops.clear();
        self.opt.hmove_endstops.extend(endstops.iter().map(|(e, _)| *e));
        if self.opt.homing_heaters.is_none() {
            return;
        }
        let mut names = Vec::new();
        let w = self.w.borrow();
        for (e, _) in endstops {
            if let crate::endstop::Endstop::Mcu(es) = &self.pkg_m1.endstops[*e] {
                for s in es.dispatch.get_steppers() {
                    names.push(w.steppers[s].name.clone());
                }
            }
        }
        drop(w);
        self.opt.hmove_steppers = names;
    }

    // HomingHeaters.handle_homing_move_begin / _end
    fn homing_heaters_move(&mut self, begin: bool) {
        let hh = self.opt.homing_heaters.as_ref().unwrap();
        // check_eligible
        if let Some(f) = &hh.flaky_steppers
            && !self.opt.hmove_steppers.iter().any(|x| f.contains(x))
        {
            return;
        }
        let heaters = hh.disable_heaters.clone().unwrap_or_default();
        for name in heaters {
            let Some(i) = self.pkg_h.heater_by_name(&name) else { continue };
            if begin {
                let target = self.pkg_h.heaters[i].get_temp(0.).1;
                let ts = &mut self.opt.homing_heaters.as_mut().unwrap().target_save;
                match ts.iter_mut().find(|(n, _)| *n == name) {
                    Some(e) => e.1 = target,
                    None => ts.push((name.clone(), target)),
                }
                let _ = self.pkg_h.heaters[i].set_temp(0.);
            } else {
                let t = self.opt.homing_heaters.as_ref().unwrap().target_save.iter().find(|(n, _)| *n == name).map(|e| e.1);
                if let Some(t) = t {
                    let _ = self.pkg_h.heaters[i].set_temp(t);
                }
            }
        }
    }

    // ---- skew_correction ----

    fn skew(&self) -> Rc<RefCell<Skew>> {
        self.opt.skew.clone().unwrap()
    }

    // PrinterSkew._update_skew
    fn skew_update(&mut self, xy: f64, xz: f64, yz: f64) {
        {
            let sk = self.skew();
            let mut s = sk.borrow_mut();
            s.xy_factor = xy;
            s.xz_factor = xz;
            s.yz_factor = yz;
        }
        self.mh.gm.reset_last_position(&self.mh.th);
    }

    // PrinterSkew.cmd_GET_CURRENT_SKEW
    fn cmd_get_current_skew(&mut self) -> CResult {
        let (xy, xz, yz) = {
            let sk = self.skew();
            let s = sk.borrow();
            (s.xy_factor, s.xz_factor, s.yz_factor)
        };
        let mut out = String::from("Current Printer Skew:");
        for (plane, fac) in [("XY", xy), ("XZ", xz), ("YZ", yz)] {
            out.push('\n');
            out.push_str(plane);
            out.push_str(&format!(" Skew: {} radians, {} degrees", py::fmt_f(fac, 6), py::fmt_f(degrees(fac), 2)));
        }
        self.respond_info(&out, true);
        Ok(())
    }

    // PrinterSkew.cmd_CALC_MEASURED_SKEW
    fn cmd_calc_measured_skew(&mut self, gcmd: &GCodeCommand) -> CResult {
        let ac = gcmd.get_float("AC", None, Check::above(0.))?.unwrap();
        let bd = gcmd.get_float("BD", None, Check::above(0.))?.unwrap();
        let ad = gcmd.get_float("AD", None, Check::above(0.))?.unwrap();
        let factor = calc_skew_factor(ac, bd, ad)?;
        self.respond_info(
            &format!("Calculated Skew: {} radians, {} degrees", py::fmt_f(factor, 6), py::fmt_f(degrees(factor), 2)),
            true,
        );
        Ok(())
    }

    // PrinterSkew.cmd_SET_SKEW
    fn cmd_set_skew(&mut self, gcmd: &GCodeCommand) -> CResult {
        if gcmd.get_int("CLEAR", Some(Some(0)), Check::NONE)?.unwrap() != 0 {
            self.skew_update(0., 0., 0.);
            return Ok(());
        }
        for plane in ["XY", "XZ", "YZ"] {
            let Some(lengths) = gcmd.get_command_parameters().get(plane).cloned() else {
                continue;
            };
            let bad = || {
                cerr(format!(
                    "skew_correction: improperly formatted entry for plane [{plane}]\n{}",
                    gcmd.commandline
                ))
            };
            // lengths.strip().split(",", 2), each float(l.strip())
            let parts: Vec<&str> = py::strip(&lengths).splitn(3, ',').collect();
            let mut v = Vec::new();
            for l in parts {
                v.push(py::parse_float(py::strip(l)).map_err(|_| bad())?);
            }
            if v.len() != 3 {
                return Err(bad());
            }
            let f = calc_skew_factor(v[0], v[1], v[2])?;
            let sk = self.skew();
            let mut s = sk.borrow_mut();
            match plane {
                "XY" => s.xy_factor = f,
                "XZ" => s.xz_factor = f,
                _ => s.yz_factor = f,
            }
        }
        Ok(())
    }

    // PrinterSkew.cmd_SKEW_PROFILE
    fn cmd_skew_profile(&mut self, gcmd: &GCodeCommand) -> CResult {
        let has = |k: &str| gcmd.get_command_parameters().contains_key(k);
        let sk = self.skew();
        if has("LOAD") {
            let name = gcmd.get("LOAD", None)?.unwrap();
            sk.borrow_mut().current_profile_name = name.clone();
            let prof = sk.borrow().profiles.iter().find(|p| p.0 == name).cloned();
            let Some((_, xy, xz, yz)) = prof else {
                self.respond_info(&format!("skew_correction:  Load failed, unknown profile [{name}]"), true);
                return Ok(());
            };
            self.skew_update(xy, xz, yz);
        } else if has("SAVE") {
            let name = gcmd.get("SAVE", None)?.unwrap();
            let (sname, xy, xz, yz) = {
                let s = sk.borrow();
                (s.name.clone(), s.xy_factor, s.xz_factor, s.yz_factor)
            };
            let cfg_name = format!("{sname} {name}");
            self.configfile_set(&cfg_name, "xy_skew", &py::repr(xy));
            self.configfile_set(&cfg_name, "xz_skew", &py::repr(xz));
            self.configfile_set(&cfg_name, "yz_skew", &py::repr(yz));
            // Copy to local storage
            {
                let mut s = sk.borrow_mut();
                match s.profiles.iter_mut().find(|p| p.0 == name) {
                    Some(p) => *p = (name.clone(), xy, xz, yz),
                    None => s.profiles.push((name.clone(), xy, xz, yz)),
                }
            }
            self.respond_info(
                &format!(
                    "Skew Correction state has been saved to profile [{name}]\nfor the current session.  The SAVE_CONFIG command will\nupdate the printer config file and restart the printer."
                ),
                true,
            );
        } else if has("REMOVE") {
            let name = gcmd.get("REMOVE", None)?.unwrap();
            let i = sk.borrow().profiles.iter().position(|p| p.0 == name);
            if let Some(i) = i {
                self.printer.configfile().borrow_mut().remove_section(&format!("skew_correction {name}"));
                sk.borrow_mut().profiles.remove(i);
                self.respond_info(
                    &format!(
                        "Profile [{name}] removed from storage for this session.\nThe SAVE_CONFIG command will update the printer\nconfiguration and restart the printer"
                    ),
                    true,
                );
            } else {
                self.respond_info(&format!("skew_correction: No profile named [{name}] to remove"), true);
            }
        }
        Ok(())
    }

    /// The modules' commands (extras/mod.rs module_command)
    pub fn optional_command(&mut self, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
        Some(match name {
            "SDCARD_LOOP_BEGIN" => self.cmd_sdcard_loop_begin(gcmd),
            "SDCARD_LOOP_END" => self.cmd_sdcard_loop_end(),
            "SDCARD_LOOP_DESIST" => self.cmd_sdcard_loop_desist(),
            "GET_CURRENT_SKEW" => self.cmd_get_current_skew(),
            "CALC_MEASURED_SKEW" => self.cmd_calc_measured_skew(gcmd),
            "SET_SKEW" => self.cmd_set_skew(gcmd),
            "SKEW_PROFILE" => self.cmd_skew_profile(gcmd),
            _ => {
                if let Some(r) = self.bed_screws_command(name, gcmd) {
                    return Some(r);
                }
                if let Some(r) = self.axis_twist_command(name, gcmd) {
                    return Some(r);
                }
                if let Some(r) = self.endstop_phase_command(name, gcmd) {
                    return Some(r);
                }
                if name == "QUERY_BUTTON" {
                    return Some(self.cmd_query_button(gcmd));
                }
                return None;
            }
        })
    }

    /// The modules' status (extras/mod.rs)
    pub fn optional_status(&self, name: &str) -> Option<crate::pyval::PyVal> {
        match name {
            "skew_correction" if self.opt.skew.is_some() => Some(crate::pyval::PyVal::dict(vec![(
                "current_profile_name",
                crate::pyval::PyVal::Str(self.opt.skew.as_ref().unwrap().borrow().current_profile_name.clone()),
            )])),
            "bed_screws" => self.bed_screws_status(),
            "endstop_phase" => self.endstop_phase_status(name),
            _ => None,
        }
    }
}
