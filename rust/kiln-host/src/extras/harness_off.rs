//! The oracle's test modules in a build without the test-harness feature
//! (the printer's; docs/bleeding-edge.md, "Stage 7 G"): this file stands
//! in for edge_api.rs, edge_hooks.rs, edge_u1.rs, edge_p.rs, edge_v.rs and
//! pkg_k0.rs (extras/mod.rs), with the items the other modules use. A
//! config with one of the sections is refused at load (NotPorted, exit 3),
//! so a check that needs them can't pass on such a build.

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Entry;
use kiln_config::printer::{Object, Printer};
use kiln_config::{Error, ErrorKind};
use kiln_motion::gcode::GCodeCommand;
use kiln_motion::CommandError;

use super::pkg_w::ReqState;
use super::resonance_tester::Client;
use crate::gcode::{cerr, CResult};
use crate::printer::Host;
use crate::pyval::PyVal;
use crate::webhooks::request::WebRequest;
use crate::webhooks::WebErr;

/// No value of it exists
pub enum Never {}

/// load_config of [edge_api], [edge_hooks], [edge_u1], [edge_p], [edge_v]
pub fn load_config(_p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    Err(Error {
        kind: ErrorKind::NotPorted,
        msg: format!("kiln-host: [{}] is a test module of the oracle: this kiln-host is built without the test-harness feature", config.get_name()),
    })
}

fn no_harness(cmd: &str) -> CResult {
    Err(cerr(format!("{cmd}: kiln-host is built without the test-harness feature")))
}

// ---- edge_api ----
pub struct EdgeApi {
    _never: Never,
}

pub fn debuginput_exit_ok(_h: &mut Host) -> bool {
    true
}

pub fn cmd_edge_api(_h: &mut Host, _gcmd: &mut GCodeCommand) -> CResult {
    no_harness("EDGE_API")
}

// ---- edge_u1 ----
pub fn cmd_edge_mcu_stats(_h: &mut Host, _gcmd: &GCodeCommand) -> CResult {
    no_harness("EDGE_MCU_STATS")
}

// ---- edge_p ----
pub fn cmd_edge_p(_h: &mut Host, _gcmd: &mut GCodeCommand) -> CResult {
    no_harness("EDGE_P")
}

// ---- edge_v ----
pub struct EdgeV {
    pub full_name: String,
    pub name: String,
    _never: Never,
}

pub fn start_internal_client(_h: &mut Host) -> Result<Client, CommandError> {
    unreachable!("[edge_v] without the test-harness feature")
}

// ---- pkg_k0 (edge_hooks) ----
#[derive(Default)]
pub struct State {}

pub fn command(_h: &mut Host, _name: &str, _gcmd: &mut GCodeCommand) -> Option<CResult> {
    None
}

pub fn status(_h: &mut Host, _name: &str, _eventtime: f64) -> Option<Result<PyVal, String>> {
    None
}

pub fn shutdown_first(_h: &mut Host, _msg: &str) {}

pub fn endpoint(_h: &mut Host, _path: &str, _req: &mut WebRequest, _set: &dyn Fn(ReqState)) -> Option<Result<(), WebErr>> {
    None
}

pub fn wrapped(_h: &mut Host, _by: &str, _prev: &Entry, _gcmd: &mut GCodeCommand) -> Option<CResult> {
    None
}
