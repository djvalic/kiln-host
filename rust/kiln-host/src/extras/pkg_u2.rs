//! Stage 7 package U2: its G-code commands, status objects, runtime
//! state and the stage 7 hooks (docs/bleeding-edge.md, "Stage 7 K0", in
//! the layout of "Stage 4 S0"). Only package U2 edits this file; its
//! modules go in their own files, declared in mod.rs's "U2" block.
//!
//! Package U2: manual_probe (MANUAL_PROBE, TESTZ, ACCEPT, ABORT,
//! PROBE_CALIBRATE, Z_ENDSTOP_CALIBRATE; takes over probe.rs's
//! manual_probe status) and pid_calibrate.

use kiln_motion::gcode::GCodeCommand;

use super::pkg_w::ReqState;
use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;
use crate::webhooks::request::WebRequest;
use crate::webhooks::WebErr;
use kiln_config::gcode_commands::Entry;

/// The package's runtime state (Host.pkg_u2; Modules.pkg_u2 while the
/// config loads)
#[derive(Default)]
pub struct State {
    /// ManualProbe.status
    pub status: super::manual_probe::Status,
    /// the ManualProbeHelper running (its commands registered)
    pub helper: Option<super::manual_probe::Helper>,
    /// ProbePointsHelper's manual probing (the last one started)
    pub points: Option<super::manual_probe::Points>,
    /// batch hw: the AutoProbeHelper of MANUAL_METHOD=tap
    pub auto: Option<super::manual_probe::AutoProbe>,
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    if name == "PID_CALIBRATE" {
        return Some(super::pid_calibrate::cmd_pid_calibrate(h, gcmd));
    }
    super::manual_probe::command(h, name, gcmd)
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    let _ = eventtime;
    match name {
        "manual_probe" if h.printer.has_object("manual_probe") => Some(Ok(super::manual_probe::status(&h.pkg_u2.status))),
        _ => None,
    }
}

/// The package's `printer.invoke_shutdown` wrappers (a module that sets
/// `printer.invoke_shutdown = self._wrapper` at load): run first, before
/// "Transition to shutdown state", on every invoke_shutdown; check
/// `h.printer.in_shutdown_state` as the wrapper does
pub fn shutdown_first(h: &mut Host, msg: &str) {
    let _ = (h, msg);
}

/// The package's webhooks endpoints (`webhooks.register_endpoint(path,
/// cb)` in a module; kiln-config's register_endpoint at load): None, not
/// one of them
pub fn endpoint(h: &mut Host, path: &str, req: &mut WebRequest, set: &dyn Fn(ReqState)) -> Option<Result<(), WebErr>> {
    let _ = (h, path, req, set);
    None
}

/// The package's runtime command wrappers (`GCodeCommands::wrap(cmd,
/// by)`): `by` the wrapper's name, `prev` the handler it wraps (run it
/// with `h.call(prev, gcmd)`); None: not one of them
pub fn wrapped(h: &mut Host, by: &str, prev: &Entry, gcmd: &mut GCodeCommand) -> Option<CResult> {
    let _ = (h, by, prev, gcmd);
    None
}
