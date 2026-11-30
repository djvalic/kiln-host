//! Wave 2 package T: its G-code commands, status objects and runtime
//! state (docs/bleeding-edge.md, "Stage 4 S0"). Only package T edits this
//! file; its modules go in their own files, declared in mod.rs's "T" block.
//!
//! Package T: the TMC2209 (tmc2209.rs, tmc.rs, tmc_uart.rs) and
//! stepper_enable's status (h04 reads it).

use kiln_motion::gcode::GCodeCommand;

use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;

/// The package's runtime state (Host.pkg_t; Modules.pkg_t while the
/// config loads)
#[derive(Default)]
pub struct State {
    /// the TMC drivers and their uarts
    pub tmc: super::tmc::Tmcs,
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    match name {
        "SET_TMC_FIELD" | "INIT_TMC" | "SET_TMC_CURRENT" | "DUMP_TMC" => Some(h.tmc_command(name, gcmd)),
        _ => None,
    }
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    let _ = eventtime;
    match name {
        "stepper_enable" => Some(Ok(stepper_enable_status(h))),
        _ => h.tmc_status(name).map(Ok),
    }
}

// stepper_enable.PrinterStepperEnable.get_status
fn stepper_enable_status(h: &Host) -> PyVal {
    let w = h.w.borrow();
    let steppers = w.enable_lines.iter().map(|e| (PyVal::str(&w.steppers[e.stepper].name), PyVal::Bool(e.is_enabled))).collect();
    PyVal::dict(vec![("steppers", PyVal::Dict(steppers))])
}
