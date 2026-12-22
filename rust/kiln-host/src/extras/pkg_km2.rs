//! Stage 7 package KM2: its G-code commands, status objects, runtime
//! state and the stage 7 hooks (docs/bleeding-edge.md, "Stage 7 K0", in
//! the layout of "Stage 4 S0"). Only package KM2 edits this file; its
//! modules go in their own files, declared in mod.rs's "KM2" block.
//!
//! Package KM2: ad5x_sound (dev::spawn), ad5x_config (its runtime
//! command wrappers), ad5x_nozzle, pcb_fan_watch; stage 7's package M2
//! (block KM2).

use kiln_motion::gcode::GCodeCommand;

use super::pkg_w::ReqState;
use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;
use crate::webhooks::request::WebRequest;
use crate::webhooks::WebErr;
use kiln_config::gcode_commands::Entry;

/// The package's runtime state (Host.pkg_km2; Modules.pkg_km2 while the
/// config loads)
#[derive(Default)]
pub struct State {
    /// [ad5x_sound]
    pub sound: Option<super::ad5x_sound::Sound>,
    /// [ad5x_config]
    pub config: Option<super::ad5x_config::AdConfig>,
    /// [ad5x_nozzle]
    pub nozzle: Option<super::ad5x_nozzle::Nozzle>,
    /// [pcb_fan_watch]
    pub pcb: Option<super::pcb_fan_watch::Watch>,
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    match name {
        "CONFIG_BACKUPS" => Some(super::ad5x_config::cmd_config_backups(h, gcmd)),
        "SET_NOZZLE_SIZE" => Some(super::ad5x_nozzle::cmd_set_nozzle_size(h, gcmd)),
        _ => super::ad5x_sound::command(h, name, gcmd),
    }
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
#[optimize(size)]
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    let _ = eventtime;
    match name {
        // printer.kiln_sound, kiln_nozzle: Kiln's names of the same objects
        // (Kiln 28457542, 240fc9fc)
        "ad5x_sound" | "kiln_sound" => h.pkg_km2.sound.as_mut().map(|s| Ok(super::ad5x_sound::get_status(s))),
        "ad5x_config" => h.pkg_km2.config.as_ref().map(|c| Ok(super::ad5x_config::get_status(c))),
        "ad5x_nozzle" | "kiln_nozzle" => super::ad5x_nozzle::get_status(h).map(Ok),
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
    match by {
        // AD5XConfig._guarded's handler
        super::ad5x_config::WRAPPER => Some(super::ad5x_config::guarded(h, prev, gcmd)),
        _ => None,
    }
}
