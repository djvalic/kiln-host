//! extras/bed_screws.py (stage 12): BED_SCREWS_ADJUST, the paper test at
//! each bed screw, with ACCEPT, ADJUSTED and ABORT registered while the
//! tool runs (as manual_probe's helper registers its commands). The config
//! is kiln-config's shape (modules/optional.rs). bed_tilt (the same file
//! of the shapes) needs no runtime on an AD5X: next to Kiln's [bed_mesh]
//! klippy refuses it; kiln-host refuses a config where it would load.

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::optional::{self as sopt, BedScrews as Config};
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::GCodeCommand;

use crate::gcode::{cerr, internal, CResult};
use crate::load;
use crate::printer::Host;
use crate::pyval::PyVal;

/// bed_screws.BedScrews's runtime (Host.opt.bed_screws)
pub struct BedScrews {
    pub c: Config,
    /// None, "adjust" or "fine"
    pub state: Option<&'static str>,
    pub current_screw: usize,
    pub accepted_screws: i64,
    pub number_of_screws: i64,
}

const HELPER_COMMANDS: [(&str, &str); 3] = [
    ("ACCEPT", "Accept bed screw position"),
    ("ADJUSTED", "Accept bed screw position after notable adjustment"),
    ("ABORT", "Abort bed screws tool"),
];

// bed_screws.load_config (BedScrews.__init__)
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = sopt::bed_screws_config(p, config)?;
    load::ported(p, &["BED_SCREWS_ADJUST"])?;
    let n = c.adjust.len() as i64;
    let rt = BedScrews { c, state: None, current_screw: 0, accepted_screws: 0, number_of_screws: n };
    super::modules(p).borrow_mut().x.opt.bed_screws = Some(rt);
    Ok(Rc::new(sopt::Plain("bed_screws")))
}

// bed_tilt.load_config: the shape raises klippy's transform error next to
// [bed_mesh]; without it bed_tilt would load, which kiln-host refuses
pub fn bed_tilt_load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = sopt::bed_tilt_config(p, config)?;
    load::build(p).borrow_mut().limits.push("bed_tilt without bed_mesh (its move transform)".into());
    Ok(Rc::new(c))
}

impl Host {
    fn bs(&mut self) -> &mut BedScrews {
        self.opt.bed_screws.as_mut().expect("[bed_screws]")
    }

    // BedScrews.reset
    fn bs_reset(&mut self) {
        let b = self.bs();
        b.state = None;
        b.current_screw = 0;
        b.accepted_screws = 0;
    }

    // BedScrews.move: a command error unregisters the commands and resets
    fn bs_move(&mut self, coord: &[Option<f64>], speed: f64) -> CResult {
        if let Err(e) = self.toolhead_manual_move(coord, speed) {
            self.bs_unregister_commands();
            self.bs_reset();
            return Err(e);
        }
        Ok(())
    }

    // BedScrews.move_to_screw
    fn bs_move_to_screw(&mut self, state: &'static str, screw: usize) -> CResult {
        // Move up, over, and then down
        let (hz, lift, speed, pz) = {
            let c = &self.bs().c;
            (c.horizontal_move_z, c.lift_speed, c.speed, c.probe_z)
        };
        self.bs_move(&[None, None, Some(hz)], lift)?;
        let (coord, name) = {
            let c = &self.bs().c;
            let list = if state == "adjust" { &c.adjust } else { &c.fine };
            list[screw].clone()
        };
        self.bs_move(&[Some(coord[0]), Some(coord[1]), Some(hz)], speed)?;
        self.bs_move(&[Some(coord[0]), Some(coord[1]), Some(pz)], lift)?;
        // Update state
        let b = self.bs();
        b.state = Some(state);
        b.current_screw = screw;
        // Register commands
        self.respond_info(&format!("Adjust {name}. Then run ACCEPT, ADJUSTED, or ABORT\nUse ADJUSTED if a significant screw adjustment is made"), true);
        let sh = self.printer.shared.clone();
        for (cmd, desc) in HELPER_COMMANDS {
            self.printer.gcode.register_command(&sh, cmd, false, false).map_err(|e| internal(e.msg))?;
            self.printer.gcode.set_handler(cmd, Cmd::Ported(cmd)).map_err(|e| internal(e.msg))?;
            self.printer.gcode.set_help(cmd, desc);
        }
        Ok(())
    }

    // BedScrews.unregister_commands
    fn bs_unregister_commands(&mut self) {
        let sh = self.printer.shared.clone();
        for (cmd, _) in HELPER_COMMANDS {
            let _ = self.printer.gcode.register_command(&sh, cmd, true, false);
        }
    }

    // BedScrews.cmd_BED_SCREWS_ADJUST
    fn bs_cmd_adjust(&mut self) -> CResult {
        if self.bs().state.is_some() {
            return Err(cerr("Already in bed_screws helper; use ABORT to exit"));
        }
        // reset accepted screws
        self.bs().accepted_screws = 0;
        let (hz, speed) = (self.bs().c.horizontal_move_z, self.bs().c.speed);
        self.bs_move(&[None, None, Some(hz)], speed)?;
        self.bs_move_to_screw("adjust", 0)
    }

    // BedScrews.cmd_ACCEPT
    fn bs_cmd_accept(&mut self) -> CResult {
        self.bs_unregister_commands();
        let (state, n, current, accepted, number, has_fine) = {
            let b = self.bs();
            b.accepted_screws += 1;
            let state = b.state.unwrap_or("adjust");
            let n = if state == "adjust" { b.c.adjust.len() } else { b.c.fine.len() };
            (state, n, b.current_screw, b.accepted_screws, b.number_of_screws, !b.c.fine.is_empty())
        };
        if current + 1 < n && accepted < number {
            // Continue with next screw
            return self.bs_move_to_screw(state, current + 1);
        }
        if accepted < number {
            // Retry coarse adjustments
            return self.bs_move_to_screw("adjust", 0);
        }
        if state == "adjust" && has_fine {
            // Reset accepted screws for fine adjustment
            self.bs().accepted_screws = 0;
            // Perform fine screw adjustments
            return self.bs_move_to_screw("fine", 0);
        }
        // Done
        self.bs_reset();
        let (hz, lift) = (self.bs().c.horizontal_move_z, self.bs().c.lift_speed);
        self.bs_move(&[None, None, Some(hz)], lift)?;
        self.respond_info("Bed screws tool completed successfully", true);
        Ok(())
    }

    // BedScrews.cmd_ADJUSTED
    fn bs_cmd_adjusted(&mut self) -> CResult {
        self.bs_unregister_commands();
        self.bs().accepted_screws = -1;
        self.bs_cmd_accept()
    }

    // BedScrews.cmd_ABORT
    fn bs_cmd_abort(&mut self) -> CResult {
        self.bs_unregister_commands();
        self.bs_reset();
        Ok(())
    }

    /// bed_screws' commands (optional.rs's dispatch); None: not one of them
    pub fn bed_screws_command(&mut self, name: &str, _gcmd: &mut GCodeCommand) -> Option<CResult> {
        self.opt.bed_screws.as_ref()?;
        Some(match name {
            "BED_SCREWS_ADJUST" => self.bs_cmd_adjust(),
            // the helper's commands while the tool runs
            "ACCEPT" if self.bs().state.is_some() => self.bs_cmd_accept(),
            "ADJUSTED" if self.bs().state.is_some() => self.bs_cmd_adjusted(),
            "ABORT" if self.bs().state.is_some() => self.bs_cmd_abort(),
            _ => return None,
        })
    }

    /// BedScrews.get_status
    pub fn bed_screws_status(&self) -> Option<PyVal> {
        let b = self.opt.bed_screws.as_ref()?;
        Some(PyVal::dict(vec![
            ("is_active", PyVal::Bool(b.state.is_some())),
            ("state", b.state.map(PyVal::str).unwrap_or(PyVal::None)),
            ("current_screw", PyVal::Int(b.current_screw as i128)),
            ("accepted_screws", PyVal::Int(b.accepted_screws as i128)),
        ]))
    }
}
