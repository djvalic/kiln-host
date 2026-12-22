//! Wave 2 package M2: its G-code commands, status objects and runtime
//! state (docs/bleeding-edge.md, "Stage 4 S0"). Only package M2 edits this
//! file; its modules go in their own files, declared in mod.rs's "M2" block.
//! Part 1: bed_mesh (bed_mesh.rs).

use std::cell::RefCell;
use std::rc::Rc;

use kiln_motion::gcode::GCodeCommand;

use super::bed_mesh::BedMesh;
use super::probe::Probe;
use super::screws_tilt_adjust::ScrewsTiltAdjust;
use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;

/// The package's runtime state (Host.pkg_m2; Modules.pkg_m2 while the
/// config loads)
#[derive(Default)]
pub struct State {
    /// bed_mesh.BedMesh (shared with gcode_move, its base transform)
    pub mesh: Option<Rc<RefCell<BedMesh>>>,
    /// probe.PrinterProbe
    pub probe: Option<Probe>,
    /// probe_accuracy.ProbeAccuracy.samples (Klipper v0.14): the last
    /// PROBE_ACCURACY's bed positions
    pub accuracy_samples: Vec<[f64; 3]>,
    /// screws_tilt_adjust.ScrewsTiltAdjust
    pub screws: Option<ScrewsTiltAdjust>,
    /// batch hw: z_tilt.ZTilt (z_tilt.rs)
    pub z_tilt: Option<super::z_tilt::ZTilt>,
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    if let Some(r) = super::probe::command(h, name, gcmd) {
        return Some(r);
    }
    Some(match name {
        "BED_MESH_CALIBRATE" if h.pkg_m2.mesh.is_some() => h.cmd_bed_mesh_calibrate(gcmd),
        "SCREWS_TILT_CALCULATE" if h.pkg_m2.screws.is_some() => h.cmd_screws_tilt_calculate(gcmd),
        "Z_TILT_ADJUST" if h.pkg_m2.z_tilt.is_some() => h.cmd_z_tilt_adjust(gcmd),
        "BED_MESH_OUTPUT" => h.cmd_bed_mesh_output(gcmd),
        "BED_MESH_MAP" => h.cmd_bed_mesh_map(),
        "BED_MESH_CLEAR" => h.cmd_bed_mesh_clear(),
        "BED_MESH_OFFSET" => h.cmd_bed_mesh_offset(gcmd),
        "BED_MESH_PROFILE" => h.cmd_bed_mesh_profile(gcmd),
        // exclude_object's _register_transform reads its next transform's
        // position (bed_mesh's): the base transform is lent to the toolhead
        "EXCLUDE_OBJECT" if h.pkg_m2.mesh.is_some() => {
            h.mh.gm.lend_base_transform(&h.mh.th);
            let r = h.cmd_exclude_object(gcmd);
            h.mh.gm.restore_base_transform(&h.mh.th);
            r
        }
        _ => return None,
    })
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    let _ = eventtime;
    match name {
        "bed_mesh" => h.pkg_m2.mesh.as_ref().map(|m| Ok(m.borrow().get_status())),
        "probe" if h.pkg_m2.probe.is_some() => Some(Ok(h.probe_status())),
        "probe_accuracy" if h.printer.has_object("probe_accuracy") => Some(Ok(super::probe::accuracy_status(&h.pkg_m2.accuracy_samples))),
        "screws_tilt_adjust" if h.pkg_m2.screws.is_some() => Some(Ok(h.screws_status())),
        "z_tilt" if h.pkg_m2.z_tilt.is_some() => Some(Ok(h.z_tilt_status())),
        // manual_probe: stage 7 U2's (pkg_u2.rs)
        _ => None,
    }
}
