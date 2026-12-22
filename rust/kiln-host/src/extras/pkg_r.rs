//! Stage 7 package R: its G-code commands, status objects, runtime
//! state and the stage 7 hooks (docs/bleeding-edge.md, "Stage 7 K0", in
//! the layout of "Stage 4 S0"). Only package R edits this file; its
//! modules go in their own files, declared in mod.rs's "R" block.
//!
//! Package R: ad5x_resume (ad5x_resume.rs) and ad5x_soak (ad5x_soak.rs,
//! the ad5x_soak/abort endpoint; its wrap of pause_resume/cancel is
//! webhooks_ep.rs's call of ad5x_soak::cancel_wrapper).

use kiln_motion::gcode::GCodeCommand;

use super::pkg_w::ReqState;
use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;
use crate::webhooks::request::WebRequest;
use crate::webhooks::WebErr;
use kiln_config::gcode_commands::Entry;

/// The package's runtime state (Host.pkg_r; Modules.pkg_r while the
/// config loads)
#[derive(Default)]
pub struct State {
    /// [ad5x_soak]
    pub soak: Option<super::ad5x_soak::BedSoak>,
    /// [ad5x_resume]
    pub resume: Option<super::ad5x_resume::Ad5xResume>,
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    if let Some(r) = super::ad5x_soak::command(h, name, gcmd) {
        return Some(r);
    }
    super::ad5x_resume::command(h, name, gcmd)
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
#[optimize(size)]
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    let _ = eventtime;
    match name {
        "ad5x_soak" => h.pkg_r.soak.as_ref().map(|s| Ok(super::ad5x_soak::get_status(s))),
        // printer.kiln_resume: Kiln's name of the same object (Kiln 28457542)
        "ad5x_resume" | "kiln_resume" => h.pkg_r.resume.as_ref().map(|r| super::ad5x_resume::get_status(r).map_err(|e| e.text())),
        _ => None,
    }
}

/// The package's `printer.invoke_shutdown` wrappers: none
#[optimize(size)]
pub fn shutdown_first(h: &mut Host, msg: &str) {
    let _ = (h, msg);
}

/// The package's webhooks endpoints: ad5x_soak/abort (BedSoak._handle_abort)
#[optimize(size)]
pub fn endpoint(h: &mut Host, path: &str, req: &mut WebRequest, set: &dyn Fn(ReqState)) -> Option<Result<(), WebErr>> {
    let _ = set;
    if path != "ad5x_soak/abort" || h.pkg_r.soak.is_none() {
        return None;
    }
    let v = super::ad5x_soak::handle_abort(h);
    Some(req.send(v))
}

/// The package's runtime command wrappers: none
#[optimize(size)]
pub fn wrapped(h: &mut Host, by: &str, prev: &Entry, gcmd: &mut GCodeCommand) -> Option<CResult> {
    let _ = (h, by, prev, gcmd);
    None
}
