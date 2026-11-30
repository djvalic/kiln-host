//! kinematics/corexy.py and kinematics/cartesian.py: move checks (axis
//! limits, homing state, max_z_velocity / max_z_accel scaling),
//! set_position's homing state, calc_position. The steppers (itersolve)
//! are on the chelper side; `set_position` there is the caller's job.

use crate::config::{Bounds, Config};
use crate::error::{CommandError, ConfigError};
use crate::lookahead::Move;

/// The kinematics calls toolhead.py makes.
pub trait Kinematics {
    /// `kin.check_move(move)`
    fn check_move(&self, mv: &mut Move) -> Result<(), CommandError>;
    /// `kin.set_position(newpos, homing_axes)` (homing state part)
    fn set_position(&mut self, newpos: &[f64], homing_axes: &str);
    /// `kin.clear_homing_state(clear_axes)`
    fn clear_homing_state(&mut self, clear_axes: &str);
    /// `kin.calc_position(stepper_positions)`, rail positions in xyz rail
    /// order (stepper_x, stepper_y, stepper_z)
    fn calc_position(&self, rail_pos: [f64; 3]) -> [f64; 3];
    /// `self.limits`: per axis (min, max); (1, -1) is "not homed"
    fn limits(&self) -> [(f64, f64); 3];
    /// get_status(): homed_axes, axis_minimum, axis_maximum
    fn homed_axes(&self) -> String {
        let l = self.limits();
        "xyz".chars().zip(l).filter(|(_, (lo, hi))| lo <= hi).map(|(a, _)| a).collect()
    }
    fn axes_min(&self) -> [f64; 3];
    fn axes_max(&self) -> [f64; 3];
}

/// What corexy.py and cartesian.py share: rail ranges, homing limits and
/// the Z limits.
#[derive(Clone, Debug)]
pub struct AxisLimits {
    /// rail.get_range() of stepper_x/y/z
    pub ranges: [(f64, f64); 3],
    pub limits: [(f64, f64); 3],
    pub max_z_velocity: f64,
    pub max_z_accel: f64,
}

impl AxisLimits {
    /// The config part of CoreXYKinematics/CartKinematics.__init__.
    /// `max_velocity`, `max_accel`: toolhead.get_max_velocity().
    pub fn from_config(cfg: &Config, max_velocity: f64, max_accel: f64) -> Result<AxisLimits, ConfigError> {
        let mut ranges = [(0., 0.); 3];
        for (i, n) in ["stepper_x", "stepper_y", "stepper_z"].iter().enumerate() {
            // stepper.py PrinterRail: position_min (0.), position_max
            let s = cfg.section(n);
            let lo = s.getfloat("position_min", Some(0.), Bounds::default())?;
            let hi = s.getfloat("position_max", None, Bounds { above: Some(lo), ..Default::default() })?;
            ranges[i] = (lo, hi);
        }
        let p = cfg.section("printer");
        let max_z_velocity = p.getfloat(
            "max_z_velocity",
            Some(max_velocity),
            Bounds { above: Some(0.), maxval: Some(max_velocity), ..Default::default() },
        )?;
        let max_z_accel = p.getfloat(
            "max_z_accel",
            Some(max_accel),
            Bounds { above: Some(0.), maxval: Some(max_accel), ..Default::default() },
        )?;
        Ok(AxisLimits { ranges, limits: [(1.0, -1.0); 3], max_z_velocity, max_z_accel })
    }

    /// _check_endstops(move)
    fn check_endstops(&self, mv: &Move) -> Result<(), CommandError> {
        let end_pos = &mv.end_pos;
        for i in 0..3 {
            if mv.axes_d[i] != 0.0 && (end_pos[i] < self.limits[i].0 || end_pos[i] > self.limits[i].1) {
                if self.limits[i].0 > self.limits[i].1 {
                    return Err(mv.move_error("Must home axis first"));
                }
                return Err(mv.range_error());
            }
        }
        Ok(())
    }

    /// check_move(move) (same code in corexy.py and cartesian.py)
    pub fn check_move(&self, mv: &mut Move) -> Result<(), CommandError> {
        let limits = &self.limits;
        let (xpos, ypos) = (mv.end_pos[0], mv.end_pos[1]);
        if xpos < limits[0].0 || xpos > limits[0].1 || ypos < limits[1].0 || ypos > limits[1].1 {
            self.check_endstops(mv)?;
        }
        if mv.axes_d[2] == 0.0 {
            // Normal XY move - use defaults
            return Ok(());
        }
        // Move with Z - update velocity and accel for slower Z axis
        self.check_endstops(mv)?;
        let z_ratio = mv.move_d / mv.axes_d[2].abs();
        mv.limit_speed(self.max_z_velocity * z_ratio, self.max_z_accel * z_ratio);
        Ok(())
    }

    /// clear_homing_state(clear_axes)
    pub fn clear_homing_state(&mut self, clear_axes: &str) {
        for (axis, axis_name) in "xyz".chars().enumerate() {
            if clear_axes.contains(axis_name) {
                self.limits[axis] = (1.0, -1.0);
            }
        }
    }
}

/// corexy.py `CoreXYKinematics`.
#[derive(Clone, Debug)]
pub struct CoreXY {
    pub ax: AxisLimits,
}

impl CoreXY {
    pub fn from_config(cfg: &Config, max_velocity: f64, max_accel: f64) -> Result<CoreXY, ConfigError> {
        Ok(CoreXY { ax: AxisLimits::from_config(cfg, max_velocity, max_accel)? })
    }
}

impl Kinematics for CoreXY {
    fn check_move(&self, mv: &mut Move) -> Result<(), CommandError> {
        self.ax.check_move(mv)
    }
    /// corexy.py set_position: limits of each homed axis become its range
    fn set_position(&mut self, _newpos: &[f64], homing_axes: &str) {
        for (i, a) in "xyz".chars().enumerate() {
            if homing_axes.contains(a) {
                self.ax.limits[i] = self.ax.ranges[i];
            }
        }
    }
    fn clear_homing_state(&mut self, clear_axes: &str) {
        self.ax.clear_homing_state(clear_axes)
    }
    /// corexy.py calc_position: x = (a + b) / 2, y = (a - b) / 2
    fn calc_position(&self, pos: [f64; 3]) -> [f64; 3] {
        [0.5 * (pos[0] + pos[1]), 0.5 * (pos[0] - pos[1]), pos[2]]
    }
    fn limits(&self) -> [(f64, f64); 3] {
        self.ax.limits
    }
    fn axes_min(&self) -> [f64; 3] {
        [self.ax.ranges[0].0, self.ax.ranges[1].0, self.ax.ranges[2].0]
    }
    fn axes_max(&self) -> [f64; 3] {
        [self.ax.ranges[0].1, self.ax.ranges[1].1, self.ax.ranges[2].1]
    }
}

/// cartesian.py `CartKinematics` (no dual_carriage).
#[derive(Clone, Debug)]
pub struct Cartesian {
    pub ax: AxisLimits,
}

impl Cartesian {
    pub fn from_config(cfg: &Config, max_velocity: f64, max_accel: f64) -> Result<Cartesian, ConfigError> {
        Ok(Cartesian { ax: AxisLimits::from_config(cfg, max_velocity, max_accel)? })
    }
}

impl Kinematics for Cartesian {
    fn check_move(&self, mv: &mut Move) -> Result<(), CommandError> {
        self.ax.check_move(mv)
    }
    /// cartesian.py set_position: walks homing_axes in its own order
    fn set_position(&mut self, _newpos: &[f64], homing_axes: &str) {
        for axis_name in homing_axes.chars() {
            let axis = "xyz".find(axis_name).expect("homing axis not in xyz");
            self.ax.limits[axis] = self.ax.ranges[axis];
        }
    }
    fn clear_homing_state(&mut self, clear_axes: &str) {
        self.ax.clear_homing_state(clear_axes)
    }
    fn calc_position(&self, pos: [f64; 3]) -> [f64; 3] {
        pos
    }
    fn limits(&self) -> [(f64, f64); 3] {
        self.ax.limits
    }
    fn axes_min(&self) -> [f64; 3] {
        [self.ax.ranges[0].0, self.ax.ranges[1].0, self.ax.ranges[2].0]
    }
    fn axes_max(&self) -> [f64; 3] {
        [self.ax.ranges[0].1, self.ax.ranges[1].1, self.ax.ranges[2].1]
    }
}

/// toolhead.py's `importlib.import_module('kinematics.' + kin_name)` for
/// the two kinematics ported here.
pub fn load_kinematics(cfg: &Config, max_velocity: f64, max_accel: f64) -> Result<Box<dyn Kinematics>, ConfigError> {
    let name = cfg.section("printer").get("kinematics", None)?;
    match name.as_str() {
        "corexy" => Ok(Box::new(CoreXY::from_config(cfg, max_velocity, max_accel)?)),
        "cartesian" => Ok(Box::new(Cartesian::from_config(cfg, max_velocity, max_accel)?)),
        _ => Err(ConfigError(format!("Error loading kinematics '{name}'"))),
    }
}
