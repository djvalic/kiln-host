//! Stage 7 package S: its G-code commands, status objects, runtime
//! state and the stage 7 hooks (docs/bleeding-edge.md, "Stage 7 K0", in
//! the layout of "Stage 4 S0"). Only package S edits this file; its
//! modules go in their own files, declared in mod.rs's "S" block.
//!
//! Package S: ad5x_setup, the wizard (ad5x_setup.rs: its steps, the
//! ad5x_setup/control endpoint, its SAVE_CONFIG over configfile's).

use kiln_motion::gcode::GCodeCommand;

use super::pkg_w::ReqState;
use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;
use crate::webhooks::request::WebRequest;
use crate::webhooks::WebErr;
use kiln_config::gcode_commands::Entry;

/// The package's runtime state (Host.pkg_s; Modules.pkg_s while the
/// config loads)
#[derive(Default)]
pub struct State {
    /// [ad5x_setup]
    pub setup: Option<Box<super::ad5x_setup::Setup>>,
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    super::ad5x_setup::command(h, name, gcmd)
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
#[optimize(size)]
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    match name {
        // printer.kiln_setup: Kiln's name of the same object (Kiln 28457542)
        "ad5x_setup" | "kiln_setup" if h.pkg_s.setup.is_some() => Some(Ok(super::ad5x_setup::get_status(h, eventtime))),
        _ => None,
    }
}

/// The package's `printer.invoke_shutdown` wrappers (a module that sets
/// `printer.invoke_shutdown = self._wrapper` at load): run first, before
/// "Transition to shutdown state", on every invoke_shutdown; check
/// `h.printer.in_shutdown_state` as the wrapper does
#[optimize(size)]
pub fn shutdown_first(h: &mut Host, msg: &str) {
    let _ = (h, msg);
}

/// The package's webhooks endpoints (`webhooks.register_endpoint(path,
/// cb)` in a module; kiln-config's register_endpoint at load): None, not
/// one of them
#[optimize(size)]
pub fn endpoint(h: &mut Host, path: &str, req: &mut WebRequest, set: &dyn Fn(ReqState)) -> Option<Result<(), WebErr>> {
    let _ = set;
    super::ad5x_setup::endpoint(h, path, req)
}

/// The package's runtime command wrappers (`GCodeCommands::wrap(cmd,
/// by)`): `by` the wrapper's name, `prev` the handler it wraps (run it
/// with `h.call(prev, gcmd)`); None: not one of them
#[optimize(size)]
pub fn wrapped(h: &mut Host, by: &str, prev: &Entry, gcmd: &mut GCodeCommand) -> Option<CResult> {
    super::ad5x_setup::wrapped(h, by, prev, gcmd)
}
