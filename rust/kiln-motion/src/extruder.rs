//! kinematics/extruder.py: the motion side of `PrinterExtruder` (move
//! checks, extruder junction limit, trapq feed) and `DummyExtruder`. The
//! heater is stage 4; here it is only the `can_extrude` flag.

use crate::config::{Bounds, Config};
use crate::error::{CommandError, ConfigError};
use crate::lookahead::Move;
use crate::py;
use crate::sink::{MoveSink, TrapqId, TrapqMove};
use std::any::Any;

/// An extra toolhead axis (toolhead.py `extra_axes`): the extruder, or
/// any other axis that rides on a Move (index 3 and up).
pub trait ExtraAxis {
    /// `ea.get_name()`
    fn get_name(&self) -> &str;
    /// `ea.check_move(move, ea_index)`; may limit the move's speed.
    fn check_move(&mut self, mv: &mut Move, ea_index: usize) -> Result<(), CommandError>;
    /// `ea.calc_junction(prev_move, move, ea_index)`: max junction v2.
    fn calc_junction(&self, prev_move: &Move, mv: &Move, ea_index: usize) -> f64;
    /// `ea.process_move(print_time, move, ea_index)`: queue the axis part.
    fn process_move(&mut self, print_time: f64, mv: &Move, ea_index: usize, sink: &mut dyn MoveSink);
    /// The trapq the axis feeds (motion_queuing.allocate_trapq order).
    fn trapq(&self) -> Option<TrapqId> {
        None
    }
    fn as_any_mut(&mut self) -> &mut dyn Any;
}

/// extruder.py `PrinterExtruder` (motion part).
#[derive(Debug)]
pub struct PrinterExtruder {
    pub name: String,
    pub last_position: f64,
    pub nozzle_diameter: f64,
    pub filament_area: f64,
    pub max_extrude_ratio: f64,
    pub max_e_velocity: f64,
    pub max_e_accel: f64,
    pub max_e_dist: f64,
    pub instant_corner_v: f64,
    /// heater.can_extrude (min_extrude_temp reached)
    pub can_extrude: bool,
    pub trapq: TrapqId,
}

impl PrinterExtruder {
    /// PrinterExtruder.__init__ (the motion options). `max_velocity` and
    /// `max_accel` are toolhead.get_max_velocity() at config time.
    pub fn from_config(
        cfg: &Config,
        section: &str,
        max_velocity: f64,
        max_accel: f64,
        trapq: TrapqId,
    ) -> Result<PrinterExtruder, ConfigError> {
        let s = cfg.section(section);
        let nozzle_diameter = s.getfloat("nozzle_diameter", None, Bounds { above: Some(0.), ..Default::default() })?;
        let filament_diameter = s.getfloat(
            "filament_diameter",
            None,
            Bounds { minval: Some(nozzle_diameter), ..Default::default() },
        )?;
        let filament_area = std::f64::consts::PI * py::pow2(filament_diameter * 0.5);
        let def_max_cross_section = 4. * py::pow2(nozzle_diameter);
        let def_max_extrude_ratio = def_max_cross_section / filament_area;
        let max_cross_section = s.getfloat(
            "max_extrude_cross_section",
            Some(def_max_cross_section),
            Bounds { above: Some(0.), ..Default::default() },
        )?;
        let max_extrude_ratio = max_cross_section / filament_area;
        let max_e_velocity = s.getfloat(
            "max_extrude_only_velocity",
            Some(max_velocity * def_max_extrude_ratio),
            Bounds { above: Some(0.), ..Default::default() },
        )?;
        let max_e_accel = s.getfloat(
            "max_extrude_only_accel",
            Some(max_accel * def_max_extrude_ratio),
            Bounds { above: Some(0.), ..Default::default() },
        )?;
        let max_e_dist = s.getfloat(
            "max_extrude_only_distance",
            Some(50.),
            Bounds { minval: Some(0.), ..Default::default() },
        )?;
        let instant_corner_v = s.getfloat(
            "instantaneous_corner_velocity",
            Some(1.),
            Bounds { minval: Some(0.), ..Default::default() },
        )?;
        Ok(PrinterExtruder {
            name: section.to_string(),
            last_position: 0.,
            nozzle_diameter,
            filament_area,
            max_extrude_ratio,
            max_e_velocity,
            max_e_accel,
            max_e_dist,
            instant_corner_v,
            can_extrude: true,
            trapq,
        })
    }
}

impl ExtraAxis for PrinterExtruder {
    fn get_name(&self) -> &str {
        &self.name
    }

    /// PrinterExtruder.check_move(move, ea_index)
    fn check_move(&mut self, mv: &mut Move, ea_index: usize) -> Result<(), CommandError> {
        if !self.can_extrude {
            return Err(CommandError(
                "Extrude below minimum temp\n\
                 See the 'min_extrude_temp' config option for details"
                    .into(),
            ));
        }
        let axis_r = mv.axes_r[ea_index];
        let axis_d = mv.axes_d[ea_index];
        if (!py::truthy(mv.axes_d[0]) && !py::truthy(mv.axes_d[1])) || axis_r < 0. {
            // Extrude only move (or retraction move) - limit accel and velocity
            if axis_d.abs() > self.max_e_dist {
                return Err(CommandError(format!(
                    "Extrude only move too long ({}mm vs {}mm)\n\
                     See the 'max_extrude_only_distance' config option for details",
                    py::fmt_f(axis_d, 3),
                    py::fmt_f(self.max_e_dist, 3)
                )));
            }
            let inv_extrude_r = 1. / axis_r.abs();
            mv.limit_speed(self.max_e_velocity * inv_extrude_r, self.max_e_accel * inv_extrude_r);
        } else if axis_r > self.max_extrude_ratio {
            if axis_d <= self.nozzle_diameter * self.max_extrude_ratio {
                // Permit extrusion if amount extruded is tiny
                return Ok(());
            }
            let area = axis_r * self.filament_area;
            return Err(CommandError(format!(
                "Move exceeds maximum extrusion ({}mm^2 vs {}mm^2)\n\
                 See the 'max_extrude_cross_section' config option for details",
                py::fmt_f(area, 3),
                py::fmt_f(self.max_extrude_ratio * self.filament_area, 3)
            )));
        }
        Ok(())
    }

    /// PrinterExtruder.calc_junction(prev_move, move, ea_index)
    fn calc_junction(&self, prev_move: &Move, mv: &Move, ea_index: usize) -> f64 {
        let diff_r = mv.axes_r[ea_index] - prev_move.axes_r[ea_index];
        if py::truthy(diff_r) {
            return py::pow2(self.instant_corner_v / diff_r.abs());
        }
        mv.max_cruise_v2
    }

    /// PrinterExtruder.process_move(print_time, move, ea_index)
    fn process_move(&mut self, print_time: f64, mv: &Move, ea_index: usize, sink: &mut dyn MoveSink) {
        let axis_r = mv.axes_r[ea_index];
        let accel = mv.accel * axis_r;
        let start_v = mv.start_v * axis_r;
        let cruise_v = mv.cruise_v * axis_r;
        let mut can_pressure_advance = false;
        if axis_r > 0. && (py::truthy(mv.axes_d[0]) || py::truthy(mv.axes_d[1])) {
            can_pressure_advance = true;
        }
        // Queue movement (x is extruder movement, y is pressure advance flag)
        sink.trapq_append(
            self.trapq,
            &TrapqMove {
                print_time,
                accel_t: mv.accel_t,
                cruise_t: mv.cruise_t,
                decel_t: mv.decel_t,
                start_pos: [mv.start_pos[ea_index], 0., 0.],
                axes_r: [1., if can_pressure_advance { 1. } else { 0. }, 0.],
                start_v,
                cruise_v,
                accel,
            },
        );
        self.last_position = mv.end_pos[ea_index];
    }

    fn trapq(&self) -> Option<TrapqId> {
        Some(self.trapq)
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

/// extruder.py `DummyExtruder`: a printer with no extruder.
#[derive(Debug, Default)]
pub struct DummyExtruder;

impl ExtraAxis for DummyExtruder {
    fn get_name(&self) -> &str {
        ""
    }
    fn check_move(&mut self, mv: &mut Move, _ea_index: usize) -> Result<(), CommandError> {
        Err(mv.move_error("Extrude when no extruder present"))
    }
    fn calc_junction(&self, _prev: &Move, mv: &Move, _ea_index: usize) -> f64 {
        mv.max_cruise_v2
    }
    fn process_move(&mut self, _t: f64, _mv: &Move, _i: usize, _sink: &mut dyn MoveSink) {}
    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}
