//! Stage 8 package N1: its G-code commands, status object and runtime
//! state (the layout of the stage 7 packages: docs/bleeding-edge.md,
//! "Stage 7 K0"). Only package N1 edits this file; its module is
//! spoolman_slots.rs, declared in mod.rs's "N1" block.
//!
//! Package N1: the spoolman plugin's spoolman_slots (native: mapped by
//! kiln-config's kiln_plugins loader through Registry::override_plugin
//! while the plugin's file has the sha256 of NATIVE_SHA256).

use kiln_motion::gcode::GCodeCommand;

use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;

/// The package's runtime state (Host.pkg_n1; Modules.pkg_n1 while the
/// config loads)
#[derive(Default)]
pub struct State {
    /// [spoolman_slots] (the spoolman plugin)
    pub slots: Option<super::spoolman_slots::Slots>,
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    super::spoolman_slots::command(h, name, gcmd)
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
#[optimize(size)]
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    match name {
        "spoolman_slots" => super::spoolman_slots::get_status(h, eventtime).map(Ok),
        _ => None,
    }
}
