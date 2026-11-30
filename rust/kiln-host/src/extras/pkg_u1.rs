//! Stage 7 package U1: its G-code commands, status objects, runtime
//! state and the stage 7 hooks (docs/bleeding-edge.md, "Stage 7 K0", in
//! the layout of "Stage 4 S0"). Only package U1 edits this file; its
//! modules go in their own files, declared in mod.rs's "U1" block.
//!
//! Package U1: manual_stepper homing (STOP_ON_ENDSTOP: home, try_home,
//! inverted) and SYNC (extras/manual_stepper.rs), query_adc
//! (extras/query_adc.rs), the mcu status in batch mode (here), and the
//! oracle's test module [edge_u1] (extras/edge_u1.rs).

use std::sync::Arc;

use kiln_motion::gcode::GCodeCommand;
use kiln_serial::mcu::Mcu;

use super::pkg_w::from_json;

use super::pkg_w::ReqState;
use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;
use crate::webhooks::request::WebRequest;
use crate::webhooks::WebErr;
use kiln_config::gcode_commands::Entry;

/// The package's runtime state (Host.pkg_u1; Modules.pkg_u1 while the
/// config loads)
#[derive(Default)]
pub struct State {}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    match name {
        "QUERY_ADC" => Some(super::query_adc::cmd_query_adc(h, gcmd)),
        "EDGE_MCU_STATS" => Some(super::edge_u1::cmd_edge_mcu_stats(h, gcmd)),
        _ => None,
    }
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    if h.pkg_l.live.is_some() {
        // live mode: pkg_l's (live/mcu.rs)
        return None;
    }
    mcu_status(h, name, eventtime).map(Ok)
}

/// The batch MCU of a printer object name ("mcu", "mcu NAME")
fn batch_mcu(h: &Host, name: &str) -> Option<Arc<Mcu>> {
    let short = if name == "mcu" { "mcu" } else { name.strip_prefix("mcu ")? };
    let w = h.w.borrow();
    w.mcus.iter().find(|m| m.name == short).and_then(|m| m.mcu.clone())
}

/// mcu.py `MCUStatsHelper.get_status` in batch mode: dict(_get_status_info),
/// filled by _mcu_identify (the data dictionary's version, build versions,
/// constants and kconfig) and by stats() (last_stats; only a caller of
/// stats makes one: statistics' timer doesn't run in batch mode)
pub fn mcu_status(h: &Host, name: &str, _eventtime: f64) -> Option<PyVal> {
    let m = batch_mcu(h, name)?;
    let mp = m.serial.get_msgparser();
    let (version, build_versions) = mp.get_version_info();
    let consts: Vec<(PyVal, PyVal)> = mp.config.iter().map(|(k, v)| (PyVal::str(k), from_json(v))).collect();
    let kconfig = mp.kconfig.as_ref().map(from_json).unwrap_or(PyVal::None);
    let mut items = vec![
        (PyVal::str("mcu_version"), PyVal::str(version)),
        (PyVal::str("mcu_build_versions"), PyVal::str(build_versions)),
        (PyVal::str("mcu_constants"), PyVal::Dict(consts)),
        (PyVal::str("mcu_kconfig"), kconfig),
    ];
    let last = m.last_stats.lock().unwrap().clone();
    if !last.is_empty() {
        items.push((PyVal::str("last_stats"), PyVal::Dict(last.iter().map(|(k, v)| (PyVal::str(k), from_json(v))).collect())));
    }
    Some(PyVal::Dict(items))
}

/// MCUStatsHelper.stats(eventtime)'s text ("NAME: ..."), last_stats
/// updated; None: not a batch MCU
pub fn mcu_stats(h: &Host, name: &str) -> Option<String> {
    Some(batch_mcu(h, name)?.stats())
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
