//! Stage 7 package KM1: its G-code commands, status objects, runtime
//! state and the stage 7 hooks (docs/bleeding-edge.md, "Stage 7 K0", in
//! the layout of "Stage 4 S0"). Only package KM1 edits this file; its
//! modules go in their own files, declared in mod.rs's "KM1" block.
//!
//! Package KM1: ad5x_mlock and ad5x_log (the invoke_shutdown chain, the
//! statistics timer takeover); stage 7's package M1 (block KM1: M1 is
//! stage 4's).

use kiln_motion::gcode::GCodeCommand;

use super::pkg_w::ReqState;
use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;
use crate::webhooks::request::WebRequest;
use crate::webhooks::WebErr;
use kiln_config::gcode_commands::Entry;

/// The package's runtime state (Host.pkg_km1; Modules.pkg_km1 while the
/// config loads)
#[derive(Default)]
pub struct State {
    /// ad5x_mlock's result (MemoryLock.result)
    pub mlock: Option<super::ad5x_mlock::LockResult>,
    /// [ad5x_log]
    pub log: Option<super::ad5x_log::LogMode>,
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    match name {
        "LOG_MODE" => Some(super::ad5x_log::cmd_log_mode(h, gcmd)),
        _ => None,
    }
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
#[optimize(size)]
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    let _ = eventtime;
    match name {
        "ad5x_log" => h.pkg_km1.log.as_ref().map(|l| Ok(super::ad5x_log::get_status(l))),
        "ad5x_mlock" => h.pkg_km1.mlock.as_ref().map(|r| Ok(super::ad5x_mlock::get_status(r))),
        _ => None,
    }
}

/// The package's `printer.invoke_shutdown` wrappers (a module that sets
/// `printer.invoke_shutdown = self._wrapper` at load): run first, before
/// "Transition to shutdown state", on every invoke_shutdown; check
/// `h.printer.in_shutdown_state` as the wrapper does
#[optimize(size)]
pub fn shutdown_first(h: &mut Host, msg: &str) {
    let _ = msg;
    // ad5x_log.LogMode._shutdown_first
    super::ad5x_log::shutdown_first(h);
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
