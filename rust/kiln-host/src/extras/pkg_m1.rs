//! Wave 2 package M1: homing, endstops, query_endstops, homing_override
//! (docs/bleeding-edge.md, "Stage 4 M1"): its G-code commands, status
//! objects and runtime state. The modules are endstop.rs, extras/homing.rs,
//! extras/homing_override.rs and extras/query_endstops.rs.

use kiln_motion::gcode::GCodeCommand;

use crate::endstop::Endstop;
use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;

/// The package's runtime state (Host.pkg_m1; Modules.pkg_m1 while the
/// config loads)
#[derive(Default)]
pub struct State {
    /// mcu.py MCU_endstop objects (with their trsyncs), creation order:
    /// the rails' endstops (a probe's too, once logged)
    pub endstops: Vec<Endstop>,
    pub query_endstops: Option<super::query_endstops::QueryEndstops>,
    pub homing_override: Option<super::homing_override::HomingOverride>,
    /// batch hw: safe_z_home.rs
    pub safe_z_home: Option<super::safe_z_home::SafeZHoming>,
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    Some(match name {
        "G28" => h.cmd_g28(gcmd),
        "homing_override:G28" => h.cmd_g28_override(gcmd),
        "safe_z_home:G28" => h.cmd_g28_safe_z(gcmd),
        "QUERY_ENDSTOPS" | "M119" => h.cmd_query_endstops(),
        _ => return None,
    })
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    Some(Ok(match name {
        "toolhead" => h.toolhead_status(eventtime),
        "query_endstops" if h.pkg_m1.query_endstops.is_some() => h.query_endstops_status(),
        _ => return None,
    }))
}

impl Host {
    /// toolhead.py `ToolHead.get_status(eventtime)` (with the kinematics'
    /// get_status: homed_axes, axis_minimum, axis_maximum)
    pub fn toolhead_status(&mut self, eventtime: f64) -> PyVal {
        // ad5x_envelope's kin.get_status wrapper: the safe area
        let env = super::ad5x_envelope::kin_axes(self, eventtime);
        let th = &self.mh.th;
        // toolhead.Coord(...): a 4-tuple, e = 0 when not given
        let coord = |v: &[f64]| {
            let mut l: Vec<PyVal> = v.iter().map(|x| PyVal::Float(*x)).collect();
            while l.len() < 4 {
                l.push(PyVal::Int(0));
            }
            PyVal::List(l)
        };
        let estimated_print_time = th.mcu.estimated_print_time(eventtime);
        let extra_axes = th
            .extra_axes
            .iter()
            .enumerate()
            .filter(|(_, ea)| !ea.get_name().is_empty())
            .map(|(i, ea)| (PyVal::str(ea.get_name()), PyVal::Int(i as i128 + 3)))
            .collect();
        PyVal::dict(vec![
            ("homed_axes", PyVal::Str(th.kin.homed_axes())),
            ("axis_minimum", coord(&env.map_or_else(|| th.kin.axes_min(), |e| e.0))),
            ("axis_maximum", coord(&env.map_or_else(|| th.kin.axes_max(), |e| e.1))),
            ("print_time", PyVal::Float(th.print_time)),
            ("stalls", PyVal::Int(th.print_stall as i128)),
            ("estimated_print_time", PyVal::Float(estimated_print_time)),
            ("extruder", PyVal::str(th.extra_axes[0].get_name())),
            ("position", coord(&th.commanded_pos)),
            ("max_velocity", PyVal::Float(th.max_velocity)),
            ("max_accel", PyVal::Float(th.max_accel)),
            ("minimum_cruise_ratio", PyVal::Float(th.min_cruise_ratio)),
            ("square_corner_velocity", PyVal::Float(th.square_corner_velocity)),
            ("extra_axes", PyVal::Dict(extra_axes)),
        ])
    }
}
