//! Stage 7 package V: its G-code commands, status objects, runtime
//! state and the stage 7 hooks (docs/bleeding-edge.md, "Stage 7 K0", in
//! the layout of "Stage 4 S0"). Only package V edits this file; its
//! modules go in their own files, declared in mod.rs's "V" block.
//!
//! Package V: SHAPER_CALIBRATE, TEST_RESONANCES, MEASURE_AXES_NOISE
//! (shaper_calibrate.py, resonance_tester.py's tests): the modules are
//! extras/shaper_calibrate.rs (the maths, the CSV files, kiln-host
//! --shaper-calibrate), extras/resonance_tester.rs (the commands, the
//! test moves) and extras/edge_v.rs (the oracle's test accelerometer).

use kiln_motion::gcode::GCodeCommand;

use super::pkg_w::ReqState;
use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;
use crate::webhooks::request::WebRequest;
use crate::webhooks::WebErr;
use kiln_config::gcode_commands::Entry;

/// The package's runtime state (Host.pkg_v; Modules.pkg_v while the
/// config loads)
#[derive(Default)]
pub struct State {
    /// [edge_v], the oracle's test accelerometer (edge_v.rs)
    pub edge: Option<super::edge_v::EdgeV>,
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    // (MEASURE_AXES_NOISE: package E's arm, the same resonance_tester.rs)
    Some(match name {
        "TEST_RESONANCES" => h.cmd_test_resonances(gcmd),
        "SHAPER_CALIBRATE" => h.cmd_shaper_calibrate(gcmd),
        _ => return None,
    })
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    let _ = (h, name, eventtime);
    None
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
