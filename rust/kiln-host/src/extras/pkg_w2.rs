//! Stage 7 package W2: its G-code commands, status objects, runtime
//! state and the stage 7 hooks (docs/bleeding-edge.md, "Stage 7 K0", in
//! the layout of "Stage 4 S0"). Only package W2 edits this file; its
//! modules go in their own files, declared in mod.rs's "W2" block.
//!
//! Package W2: ad5x_zestimate (ad5x_zestimate.rs) and the nozzle guard
//! (plugins/nozzle-guard, native: ad5x_nozzle_guard.rs, mapped by
//! kiln-config's kiln_plugins loader through Registry::override_plugin);
//! ad5x_envelope (ad5x_envelope.rs, Kiln v1.2.2: the manual-move safe
//! area).

use kiln_motion::gcode::GCodeCommand;

use super::pkg_w::ReqState;
use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;
use crate::webhooks::request::WebRequest;
use crate::webhooks::WebErr;
use kiln_config::gcode_commands::Entry;

/// The package's runtime state (Host.pkg_w2; Modules.pkg_w2 while the
/// config loads)
#[derive(Default)]
pub struct State {
    /// [ad5x_zestimate]
    pub zest: Option<super::ad5x_zestimate::ZEstimate>,
    /// [ad5x_nozzle_guard] (the nozzle-guard plugin)
    pub guard: Option<super::ad5x_nozzle_guard::Guard>,
    /// [ad5x_envelope]
    pub envelope: Option<super::ad5x_envelope::Envelope>,
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    if let Some(r) = super::ad5x_zestimate::command(h, name, gcmd) {
        return Some(r);
    }
    if let Some(r) = super::ad5x_envelope::command(h, name, gcmd) {
        return Some(r);
    }
    super::ad5x_nozzle_guard::command(h, name, gcmd)
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
#[optimize(size)]
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    match name {
        "ad5x_zestimate" => super::ad5x_zestimate::get_status(h, eventtime).map(Ok),
        "ad5x_nozzle_guard" => super::ad5x_nozzle_guard::get_status(h, eventtime).map(Ok),
        "ad5x_envelope" => super::ad5x_envelope::get_status(h, eventtime).map(Ok),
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
