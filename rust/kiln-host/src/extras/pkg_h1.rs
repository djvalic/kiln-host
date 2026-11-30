//! Stage 8 package H1: its G-code commands, status objects, runtime
//! state and the stage 7 hooks (docs/bleeding-edge.md, "Stage 7 K0", in
//! the layout of "Stage 4 S0"; the block made by stage 8 S0). Only
//! package H1 edits this file; its modules go in their own files,
//! declared in mod.rs's "H1" block.
//!
//! Package H1: host selection (stage 8 plan, H1): kiln-host's side of it, the
//! `printer.ad5x_plugins` host fields and the refusal kept as a backstop
//! (the choice itself is the Python CLI's, decision D4). Its code is in
//! ad5x_plugins' own files (kiln-config modules/kiln_plugins.rs's H1
//! block: the record, `hosts`, kiln_host_problem, the native-port table's
//! JSON; extras/ad5x_plugins.rs: the status fields, ENABLE_PLUGIN's
//! warning) and main.rs (`--native-ports`); nothing runs from here.

use kiln_motion::gcode::GCodeCommand;

use super::pkg_w::ReqState;
use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;
use crate::webhooks::request::WebRequest;
use crate::webhooks::WebErr;
use kiln_config::gcode_commands::Entry;

/// The package's runtime state (Host.pkg_h1; Modules.pkg_h1 while the
/// config loads)
#[derive(Default)]
pub struct State {}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    let _ = (h, name, gcmd);
    None
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
#[optimize(size)]
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    let _ = (h, name, eventtime);
    None
}

/// The package's `printer.invoke_shutdown` wrappers: run first, before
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
    let _ = (h, path, req, set);
    None
}

/// The package's runtime command wrappers (`GCodeCommands::wrap(cmd,
/// by)`): `by` the wrapper's name, `prev` the handler it wraps (run it
/// with `h.call(prev, gcmd)`); None: not one of them
#[optimize(size)]
pub fn wrapped(h: &mut Host, by: &str, prev: &Entry, gcmd: &mut GCodeCommand) -> Option<CResult> {
    let _ = (h, by, prev, gcmd);
    None
}
