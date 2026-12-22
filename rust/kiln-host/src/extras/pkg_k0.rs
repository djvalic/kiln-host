//! Stage 7 package K0 (the anchors): its G-code commands, status
//! objects, runtime state and the stage 7 hooks (docs/bleeding-edge.md,
//! "Stage 7 K0", in the layout of "Stage 4 S0"). Only package K0 edits
//! this file.
//!
//! Package K0: the oracle's test module [edge_hooks]
//! (tools/edge-oracle/kiln/edge_hooks.py; edge_hooks.rs), one user of each
//! hook the later packages get.

use kiln_config::gcode_commands::Entry;
use kiln_motion::gcode::{Check, GCodeCommand};

use super::edge_hooks::{self, COUNT_NAMES};
use super::pkg_w::ReqState;
use crate::gcode::{cerr, CResult};
use crate::printer::Host;
use crate::pyval::PyVal;
use crate::webhooks::request::WebRequest;
use crate::webhooks::WebErr;

/// The package's runtime state (Host.pkg_k0; Modules.pkg_k0 while the
/// config loads)
#[derive(Default)]
pub struct State {
    /// [edge_hooks]
    pub hooks: Option<edge_hooks::EdgeHooks>,
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    match name {
        "EDGE_HOOKS" => Some(cmd_edge_hooks(h, gcmd)),
        _ => None,
    }
}

// EdgeHooks._sound_idle (Kiln f77f931f): ad5x_sound's worker has done
// what it was handed, then a 50 ms pause for its log line
fn sound_idle(h: &mut Host) -> CResult {
    let Some(s) = h.pkg_km2.sound.as_ref() else { return Ok(()) };
    if !s.worker.idle(5.) {
        return Err(cerr("EDGE_HOOKS: the sound worker is still busy"));
    }
    let now = h.monotonic();
    h.pause(now + 0.05);
    Ok(())
}

// EdgeHooks.cmd_EDGE_HOOKS
fn cmd_edge_hooks(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let ev_err = |e: kiln_config::Error| cerr(e.msg);
    if let Some(lines) = gcmd.get_int("SOUND_LINES", Some(None), Check::NONE)? {
        // the fake player's lines (wall clock, at most 5 s)
        let end = std::time::Instant::now() + std::time::Duration::from_secs(5);
        loop {
            let n = std::fs::read_to_string("/tmp/ad5x-sound.log").map(|t| t.lines().count()).unwrap_or(0);
            if n as i128 >= lines {
                return sound_idle(h);
            }
            if std::time::Instant::now() > end {
                return Err(cerr(format!("EDGE_HOOKS: {lines} sound lines not written")));
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
    }
    if gcmd.get_int("SOUND_IDLE", Some(Some(0)), Check::NONE)?.unwrap() != 0 {
        return sound_idle(h);
    }
    match gcmd.get("SEND", Some(""))?.filter(|s| !s.is_empty()).as_deref() {
        Some("weight") => {
            let eventtime = gcmd.get_float("EVENTTIME", None, Check::NONE)?.unwrap();
            let raw = gcmd.get_int("RAW", None, Check::NONE)?.unwrap();
            let force = gcmd.get_float("FORCE", None, Check::NONE)?.unwrap();
            crate::events::send_weight_sample(h, eventtime, raw as i64, force).map_err(ev_err)
        }
        Some("loaded") => {
            let chan = gcmd.get_int("CHAN", None, Check::NONE)?.unwrap();
            crate::events::send_ifs_loaded(h, chan as i64).map_err(ev_err)
        }
        Some(_) => Err(cerr("EDGE_HOOKS: SEND is weight or loaded")),
        None => {
            let c = edge_hooks::hooks(h).counts;
            let text: Vec<String> = COUNT_NAMES.iter().zip(c).map(|(n, v)| format!("{n}={v}")).collect();
            h.respond_info(&format!("edge_hooks: {}", text.join(" ")), true);
            Ok(())
        }
    }
}

fn counts(c: &[i64; 4]) -> PyVal {
    PyVal::dict(COUNT_NAMES.iter().zip(c).map(|(n, v)| (*n, PyVal::Int(*v as i128))).collect())
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    let _ = eventtime;
    if name != "edge_hooks" {
        return None;
    }
    let e = h.pkg_k0.hooks.as_ref()?;
    let samples = e.samples.iter().map(|&(t, r, f)| PyVal::List(vec![PyVal::Float(t), PyVal::Int(r as i128), PyVal::Float(f)])).collect();
    Some(Ok(PyVal::dict(vec![
        ("counts", counts(&e.counts)),
        ("samples", PyVal::List(samples)),
        ("loaded", PyVal::List(e.loaded.iter().map(|c| PyVal::Int(*c as i128)).collect())),
        ("wrapped", PyVal::List(e.wrapped.iter().map(|c| PyVal::str(c)).collect())),
        ("stats_waketime", e.stats_waketime.map_or(PyVal::None, PyVal::Float)),
    ])))
}

/// The package's `printer.invoke_shutdown` wrappers: EdgeHooks._shutdown_first
pub fn shutdown_first(h: &mut Host, msg: &str) {
    if h.pkg_k0.hooks.is_none() {
        return;
    }
    let b = if h.printer.in_shutdown_state { "True" } else { "False" };
    kiln_serial::log::info(&format!("edge_hooks: before shutdown: {msg} (in shutdown: {b})"));
}

/// The package's webhooks endpoints: EdgeHooks._handle_echo
pub fn endpoint(h: &mut Host, path: &str, req: &mut WebRequest, set: &dyn Fn(ReqState)) -> Option<Result<(), WebErr>> {
    let _ = set;
    if path != "edge_hooks/echo" {
        return None;
    }
    Some((|| {
        let value = req.get_str("value", None)?;
        let c = edge_hooks::hooks(h).counts;
        req.send(PyVal::dict(vec![("echo", value), ("homing", counts(&c))]))
    })())
}

/// The package's runtime command wrappers: EdgeHooks._wrapper's handler
pub fn wrapped(h: &mut Host, by: &str, prev: &Entry, gcmd: &mut GCodeCommand) -> Option<CResult> {
    if by != "edge_hooks" {
        return None;
    }
    let cmd = gcmd.command.clone();
    let mut params: Vec<(&String, &String)> = gcmd.get_command_parameters().iter().collect();
    kiln_py::sort(&mut params);
    let items: Vec<String> = params.iter().map(|(k, v)| format!("({}, {})", kiln_py::repr_str(k), kiln_py::repr_str(v))).collect();
    h.respond_info(&format!("edge_hooks: before {cmd} [{}]", items.join(", ")), true);
    Some(h.call(prev, gcmd).map(|_| h.respond_info(&format!("edge_hooks: after {cmd}"), true)))
}
