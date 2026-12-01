//! stepper.py: `MCU_stepper` (step/dir pins, step distance, the
//! syncemitter/stepcompress/itersolve setup, positions, `_check_active`),
//! the rail part the kinematics keep. The config side (PrinterStepper,
//! parse_step_distance, GenericPrinterRail) is kiln-config's
//! motion_stepper.rs. The C side is rust/kiln-chelper.

use std::rc::Rc;

use kiln_chelper::{StepCompress, StepperKinematics, SyncEmitter, TrapQ};
use kiln_motion::py;


pub const MIN_BOTH_EDGE_DURATION: f64 = 0.000000500;
pub const MIN_OPTIMIZED_BOTH_EDGE_DURATION: f64 = 0.000000150;
pub const MAX_STEPCOMPRESS_ERROR: f64 = 0.000025;

/// `class MCU_stepper`
pub struct McuStepper {
    pub name: String,
    /// index in the host's MCU list
    pub mcu: usize,
    /// the oid (klippy: create_oid at construction; here from the
    /// reconciled config, see mcu.rs)
    pub oid: Option<u32>,
    pub rotation_dist: f64,
    pub steps_per_rotation: f64,
    pub step_pulse_duration: Option<f64>,
    pub units_in_radians: bool,
    pub step_dist: f64,
    pub step_pin: String,
    pub invert_step: bool,
    pub dir_pin: String,
    pub invert_dir: bool,
    pub orig_invert_dir: bool,
    pub step_both_edge: bool,
    pub req_step_both_edge: bool,
    pub mcu_position_offset: f64,
    pub se: SyncEmitter<'static>,
    pub sc: StepCompress<'static>,
    pub sk: Option<Rc<StepperKinematics>>,
    pub trapq: Option<Rc<TrapQ>>,
    /// a [tmc2xxx NAME] section drives this stepper (tmc.py hooks)
    pub has_tmc: bool,
}

impl McuStepper {
    /// `get_name(short=True)`
    pub fn short_name(&self) -> &str {
        if self.name.starts_with("stepper") && self.name.len() > 8 {
            return &self.name[8..];
        }
        &self.name
    }

    /// `setup_default_pulse_duration` (tmc.py: 100 ns, both edges)
    pub fn setup_default_pulse_duration(&mut self, pulse_duration: f64, step_both_edge: bool) {
        if self.step_pulse_duration.is_none() {
            self.step_pulse_duration = Some(pulse_duration);
        }
        self.req_step_both_edge = step_both_edge;
    }

    /// `_build_config`, the config text part: (config_stepper line with
    /// "{oid}" for the oid, restart line). `constants`: the MCU's.
    pub fn build_config_text(&mut self, constants: &dyn Fn(&str) -> i64, mcu_freq: f64) -> (String, String) {
        if self.step_pulse_duration.is_none() {
            self.step_pulse_duration = Some(0.000002);
        }
        let mut invert_step = self.invert_step as i64;
        // Check if can enable "step on both edges"
        let ssbe = constants("STEPPER_STEP_BOTH_EDGE");
        let sbe = constants("STEPPER_BOTH_EDGE");
        let sou = constants("STEPPER_OPTIMIZED_UNSTEP");
        let mut want_both_edges = self.req_step_both_edge;
        let spd = self.step_pulse_duration.unwrap();
        if spd > MIN_BOTH_EDGE_DURATION {
            // If user has requested a very large step pulse duration
            // then disable step on both edges (rise and fall times may
            // not be symmetric)
            want_both_edges = false;
        } else if sbe != 0 && spd > MIN_OPTIMIZED_BOTH_EDGE_DURATION {
            // Older MCU and user has requested large pulse duration
            want_both_edges = false;
        } else if sbe == 0 && ssbe == 0 {
            // Older MCU that doesn't support step on both edges
            want_both_edges = false;
        } else if sou != 0 {
            // MCU has optimized step/unstep - better to use that
            want_both_edges = false;
        }
        // (no STEPPER_STEP_BOTH_EDGE: configfile.deprecate_mcu_code, a warning)
        if want_both_edges {
            self.step_both_edge = true;
            invert_step = -1;
            if sbe != 0 {
                // Older MCU requires setting step_pulse_ticks=0 to enable
                self.step_pulse_duration = Some(0.);
            }
        }
        // Configure stepper object
        let step_pulse_ticks = (self.step_pulse_duration.unwrap() * mcu_freq) as i64;
        (
            format!(
                "config_stepper oid={{oid}} step_pin={} dir_pin={} invert_step={} step_pulse_ticks={}",
                self.step_pin, self.dir_pin, invert_step, step_pulse_ticks
            ),
            "reset_step_clock oid={oid} clock=0".to_string(),
        )
    }

    /// `_build_config`, the chelper part (after the MCU's dictionary is
    /// known): stepcompress_fill with the command tags.
    pub fn fill(&self, mcu_freq: f64, queue_step_tag: i32, set_next_step_dir_tag: i32) {
        let max_error_ticks = (MAX_STEPCOMPRESS_ERROR * mcu_freq) as i64;
        self.sc.fill(self.oid.expect("oid") as u32, max_error_ticks as u32, queue_step_tag, set_next_step_dir_tag);
    }

    fn sk(&self) -> &Rc<StepperKinematics> {
        self.sk.as_ref().expect("stepper kinematics")
    }

    /// `calc_position_from_coord`
    pub fn calc_position_from_coord(&self, coord: [f64; 3]) -> f64 {
        self.sk().calc_position_from_coord(coord[0], coord[1], coord[2])
    }

    /// `set_position(coord)`
    pub fn set_position(&mut self, coord: [f64; 3]) {
        let mcu_pos = self.get_mcu_position(None);
        self.sk().set_position(coord[0], coord[1], coord[2]);
        self.set_mcu_position(mcu_pos);
    }

    /// `get_commanded_position`
    pub fn get_commanded_position(&self) -> f64 {
        self.sk().commanded_pos()
    }

    /// `get_mcu_position(cmd_pos=None)`
    pub fn get_mcu_position(&self, cmd_pos: Option<f64>) -> i64 {
        let cmd_pos = cmd_pos.unwrap_or_else(|| self.get_commanded_position());
        let mcu_pos_dist = cmd_pos + self.mcu_position_offset;
        let mcu_pos = mcu_pos_dist / self.step_dist;
        if mcu_pos >= 0. {
            return (mcu_pos + 0.5) as i64;
        }
        (mcu_pos - 0.5) as i64
    }

    /// `_set_mcu_position(mcu_pos)`
    pub fn set_mcu_position(&mut self, mcu_pos: i64) {
        let mcu_pos_dist = mcu_pos as f64 * self.step_dist;
        self.mcu_position_offset = mcu_pos_dist - self.get_commanded_position();
    }

    /// `mcu_to_commanded_position`
    pub fn mcu_to_commanded_position(&self, mcu_pos: i64) -> f64 {
        mcu_pos as f64 * self.step_dist - self.mcu_position_offset
    }

    /// `setup_itersolve(alloc_func, *params)`
    pub fn setup_itersolve(&mut self, sk: Rc<StepperKinematics>) {
        self.set_stepper_kinematics(sk);
    }

    /// `set_stepper_kinematics(sk)`: returns the old one
    pub fn set_stepper_kinematics(&mut self, sk: Rc<StepperKinematics>) -> Option<Rc<StepperKinematics>> {
        let old_sk = self.sk.clone();
        let mut mcu_pos = 0;
        if old_sk.is_some() {
            mcu_pos = self.get_mcu_position(None);
        }
        self.sk = Some(sk.clone());
        self.se.set_stepper_kinematics(Some(sk));
        let tq = self.trapq.clone();
        self.set_trapq(tq);
        self.set_mcu_position(mcu_pos);
        old_sk
    }

    /// `set_trapq(tq)`: returns the old one
    pub fn set_trapq(&mut self, tq: Option<Rc<TrapQ>>) -> Option<Rc<TrapQ>> {
        self.sk().set_trapq(tq.clone(), self.step_dist);
        std::mem::replace(&mut self.trapq, tq)
    }

    /// `set_dir_inverted`: true when it changed (the caller sends
    /// "stepper:set_dir_inverted")
    pub fn set_dir_inverted(&mut self, invert_dir: bool) -> bool {
        if invert_dir == self.invert_dir {
            return false;
        }
        self.invert_dir = invert_dir;
        self.sc.set_invert_sdir(invert_dir);
        true
    }

    /// `set_rotation_distance(rotation_dist)`
    pub fn set_rotation_distance(&mut self, rotation_dist: f64) {
        let mcu_pos = self.get_mcu_position(None);
        self.rotation_dist = rotation_dist;
        self.step_dist = rotation_dist / self.steps_per_rotation;
        let tq = self.trapq.clone();
        self.set_trapq(tq);
        self.set_mcu_position(mcu_pos);
    }

    /// `_check_active`'s chelper call: the print time of the first
    /// activity, 0 while still inactive
    pub fn check_active(&self, max_step_gen_time: f64) -> f64 {
        self.sk().check_active(max_step_gen_time)
    }

    pub fn sk_rc(&self) -> Rc<StepperKinematics> {
        self.sk().clone()
    }
}

/// `GenericPrinterRail` at runtime: its steppers, range, endstops and
/// homing info (`get_homing_info`)
pub struct Rail {
    pub name: String,
    /// stepper indices in the host's stepper list
    pub steppers: Vec<usize>,
    pub position_min: f64,
    pub position_max: f64,
    pub position_endstop: f64,
    /// get_endstops(): (index in the host's endstops, name)
    pub endstops: Vec<(usize, String)>,
    pub homing_speed: f64,
    pub second_homing_speed: f64,
    pub homing_retract_speed: f64,
    pub homing_retract_dist: f64,
    pub homing_positive_dir: bool,
}

impl Rail {
    /// GenericPrinterRail.get_range
    pub fn get_range(&self) -> (f64, f64) {
        (self.position_min, self.position_max)
    }
}

/// force_move.py `calc_move_time(dist, speed, accel)`:
/// (axis_r, accel_t, cruise_t, cruise_v)
pub fn calc_move_time(dist: f64, speed: f64, accel: f64) -> (f64, f64, f64, f64) {
    let mut axis_r = 1.;
    let mut dist = dist;
    let mut speed = speed;
    if dist < 0. {
        axis_r = -1.;
        dist = -dist;
    }
    if !py::truthy(accel) || !py::truthy(dist) {
        return (axis_r, 0., dist / speed, speed);
    }
    let max_cruise_v2 = dist * accel;
    if max_cruise_v2 < py::pow2(speed) {
        speed = max_cruise_v2.sqrt();
    }
    let accel_t = speed / accel;
    let accel_decel_d = accel_t * speed;
    let cruise_t = (dist - accel_decel_d) / speed;
    (axis_r, accel_t, cruise_t, speed)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn force_move_times() {
        // no accel: cruise only
        assert_eq!(calc_move_time(5., 10., 0.), (1., 0., 0.5, 10.));
        assert_eq!(calc_move_time(-5., 20., 0.), (-1., 0., 0.25, 20.));
        // triangle: speed limited to sqrt(dist * accel)
        let (r, a, c, v) = calc_move_time(2., 5., 1.);
        assert_eq!((r, v), (1., 2f64.sqrt()));
        assert_eq!(a, 2f64.sqrt() / 1.);
        assert_eq!(c, (2. - a * v) / v);
    }
}
