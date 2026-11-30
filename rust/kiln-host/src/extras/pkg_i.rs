//! Stage 7 package I: its G-code commands, status objects, runtime
//! state and the stage 7 hooks (docs/bleeding-edge.md, "Stage 7 K0", in
//! the layout of "Stage 4 S0"). Only package I (I0 to I3b, each inside
//! its own sub-block) edits this file; its modules go in their own
//! files, declared in mod.rs's "I" block.
//!
//! Package I: the IFS (ifs.py, ifs_materials): I0 the core (constants,
//! parsers, state, status, the commands that don't move, the Backend
//! trait), I1 the MCU backend, I2 the stock backend (F-codes on
//! dev::tty), I3a the operations, I3b find and tune; one sub-block per
//! package in each function below.

use kiln_motion::gcode::GCodeCommand;

use super::pkg_w::ReqState;
use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;
use crate::webhooks::request::WebRequest;
use crate::webhooks::WebErr;
use kiln_config::gcode_commands::Entry;

/// The package's runtime state (Host.pkg_i; Modules.pkg_i while the
/// config loads)
#[derive(Default)]
pub struct State {
    // ---- I0 ----
    /// [ifs] (ifs.py's IFS object), None without it or with enable: False
    pub ifs: Option<Box<super::ifs::state::Ifs>>,
    // ---- I0 end ----
    // ---- I1 ----
    // ---- I1 end ----
    // ---- I2 ----
    /// the stock firmware's serial link (ifs.py's fd, rx_buf, rx_lines)
    pub link: super::ifs::serial::Link,
    // ---- I2 end ----
    // ---- I3a ----
    // ---- I3a end ----
    // ---- I3b ----
    // ---- I3b end ----
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    // ---- I0 ----
    if let Some(r) = super::ifs::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- I0 end ----
    // ---- I1 ----
    if let Some(r) = super::ifs::prim::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- I1 end ----
    // ---- I2 ----
    if let Some(r) = super::ifs::serial::dispatch(h, name, gcmd) {
        return Some(r);
    }
    // ---- I2 end ----
    // ---- I3a ----
    if let Some(r) = super::ifs::ops::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- I3a end ----
    // ---- I3b ----
    if let Some(r) = super::ifs::find::command(h, name, gcmd) {
        return Some(r);
    }
    if let Some(r) = super::ifs::tune::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- I3b end ----
    let _ = (h, name, gcmd);
    None
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
#[optimize(size)]
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    // ---- I0 ----
    if let Some(r) = super::ifs::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- I0 end ----
    // ---- I1 ----
    // ---- I1 end ----
    // ---- I2 ----
    // ---- I2 end ----
    // ---- I3a ----
    // ---- I3a end ----
    // ---- I3b ----
    // ---- I3b end ----
    let _ = (h, name, eventtime);
    None
}

/// The package's `printer.invoke_shutdown` wrappers (a module that sets
/// `printer.invoke_shutdown = self._wrapper` at load): run first, before
/// "Transition to shutdown state", on every invoke_shutdown; check
/// `h.printer.in_shutdown_state` as the wrapper does
#[optimize(size)]
pub fn shutdown_first(h: &mut Host, msg: &str) {
    // ---- I0 ----
    // ---- I0 end ----
    // ---- I1 ----
    // ---- I1 end ----
    // ---- I2 ----
    // ---- I2 end ----
    // ---- I3a ----
    // ---- I3a end ----
    // ---- I3b ----
    // ---- I3b end ----
    let _ = (h, msg);
}

/// The package's webhooks endpoints (`webhooks.register_endpoint(path,
/// cb)` in a module; kiln-config's register_endpoint at load): None, not
/// one of them
#[optimize(size)]
pub fn endpoint(h: &mut Host, path: &str, req: &mut WebRequest, set: &dyn Fn(ReqState)) -> Option<Result<(), WebErr>> {
    // ---- I0 ----
    // ---- I0 end ----
    // ---- I1 ----
    // ---- I1 end ----
    // ---- I2 ----
    // ---- I2 end ----
    // ---- I3a ----
    // ---- I3a end ----
    // ---- I3b ----
    // ---- I3b end ----
    let _ = (h, path, req, set);
    None
}

/// The package's runtime command wrappers (`GCodeCommands::wrap(cmd,
/// by)`): `by` the wrapper's name, `prev` the handler it wraps (run it
/// with `h.call(prev, gcmd)`); None: not one of them
#[optimize(size)]
pub fn wrapped(h: &mut Host, by: &str, prev: &Entry, gcmd: &mut GCodeCommand) -> Option<CResult> {
    // ---- I0 ----
    // ---- I0 end ----
    // ---- I1 ----
    // ---- I1 end ----
    // ---- I2 ----
    // ---- I2 end ----
    // ---- I3a ----
    // ---- I3a end ----
    // ---- I3b ----
    // ---- I3b end ----
    let _ = (h, by, prev, gcmd);
    None
}
