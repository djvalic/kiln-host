//! Batch hw: the homing and levelling modules an AD5X owner might add,
//! safe_z_home, bltouch and z_tilt. Their config reads follow klippy up to
//! the error klippy gives on the AD5X; kiln-host has no runtime for them
//! (docs/bleeding-edge.md, "safe_z_home, bltouch, z_tilt"):
//! - safe_z_home: Kiln's ad5x.cfg has [homing_override], so klippy stops
//!   with "homing_override and safe_z_homing cannot be used
//!   simultaneously".
//! - bltouch: ad5x.cfg's [probe] (the bed's load cells) has registered
//!   QUERY_PROBE, so klippy stops at the BLTouch's ProbeCommandHelper.
//! - z_tilt: the AD5X has one Z motor, so klippy stops at connect
//!   (ZAdjustHelper.handle_connect).
//! A config past those errors runs: safe_z_home without
//! [homing_override], bltouch without [probe], z_tilt with a second Z
//! stepper (kiln-host safe_z_home.rs, bltouch.rs, z_tilt.rs).

use crate::printer::Object;
use std::rc::Rc;

use crate::configfile::{Choices, ConfigWrapper, ListParser};
use crate::connect_checks;
use crate::error::{Error, Result};
use crate::modules::probe::{
    float_rows, lookup_minimum_z, lookup_z_endstop_config, probe_command_helper, probe_offsets_helper, probe_parameter_helper, probe_points_helper,
    homing_via_probe_helper,
};
use crate::printer::{Handler, Printer, Registry};
use crate::py::PyVal;

#[optimize(size)]
pub fn register(r: &mut Registry) {
    r.register("safe_z_home", crate::modules::lc(|p, c| Ok(Rc::new(safe_z_home_config(p, c)?))));
    r.register("bltouch", crate::modules::lc(|p, c| {
        let o: Object = Rc::new(bltouch_config(p, c)?);
        // bltouch.load_config: config.get_printer().add_object('probe', blt)
        p.add_object("probe", o.clone())?;
        Ok(o)
    }));
    r.register("z_tilt", crate::modules::lc(|p, c| Ok(Rc::new(z_tilt_config(p, c)?))));
}

/// safe_z_home.SafeZHoming (the config values)
pub struct SafeZHoming {
    pub home_x_pos: f64,
    pub home_y_pos: f64,
    pub z_hop: f64,
    pub z_hop_speed: f64,
    pub speed: f64,
    pub move_to_previous: bool,
}

// safe_z_home.SafeZHoming.__init__
#[optimize(size)]
pub fn safe_z_home_config(p: &mut Printer, config: &ConfigWrapper) -> Result<SafeZHoming> {
    let xy = config.getfloatlist("home_xy_position").count(2).val()?;
    let xy: Vec<f64> = xy.items().unwrap_or(&[]).iter().filter_map(PyVal::as_f64).collect();
    let z_hop = config.getfloat("z_hop").d(0.0).f()?;
    let z_hop_speed = config.getfloat("z_hop_speed").d(15.).above(0.).f()?;
    let Some(zconfig) = lookup_z_endstop_config(config)? else {
        return Err(Error::config("Missing Z endstop config for safe_z_homing"));
    };
    zconfig.getfloat("position_max").nv().f()?;
    let speed = config.getfloat("speed").d(50.0).above(0.).f()?;
    let move_to_previous = config.getboolean("move_to_previous").d(false).b()?;
    p.load_object(config, "homing")?;
    p.lookup_object("gcode")?;
    p.unregister_command("G28")?;
    p.register_command("G28")?;
    if config.has_section("homing_override") {
        return Err(Error::config("homing_override and safe_z_homing cannot be used simultaneously"));
    }
    Ok(SafeZHoming { home_x_pos: xy[0], home_y_pos: xy[1], z_hop, z_hop_speed, speed, move_to_previous })
}

/// bltouch.PrinterBLTouch (the config values)
pub struct BLTouch {
    pub offsets: super::probe::ProbeOffsets,
    pub params: super::probe::ProbeParams,
    pub stow_on_each_sample: bool,
    pub probe_touch_mode: bool,
    /// control_pin's pwm pin object
    pub mcu_pwm: Object,
    /// sensor_pin's endstop object
    pub mcu_endstop: Object,
    /// "5V", "OD" or None
    pub output_mode: Option<String>,
    pub pin_up_not_triggered: bool,
    pub pin_up_touch_triggered: bool,
    pub pin_move_time: f64,
    pub z_min_position: f64,
}

// bltouch.load_config (PrinterBLTouch.__init__, BLTouchProbe.__init__)
#[optimize(size)]
pub fn bltouch_config(p: &mut Printer, config: &ConfigWrapper) -> Result<BLTouch> {
    let offsets = probe_offsets_helper(config)?;
    let params = probe_parameter_helper(p, config)?;
    // BLTouchProbe.__init__
    let stow_on_each_sample = config.getboolean("stow_on_each_sample").d(true).b()?;
    let probe_touch_mode = config.getboolean("probe_with_touch_mode").d(false).b()?;
    p.lookup_object("pins")?;
    let control_pin = config.get("control_pin").s()?;
    let mcu_pwm = p.setup_pin("pwm", &control_pin)?;
    connect_checks::setup_max_duration(&mcu_pwm, 0.);
    // bltouch.SIGNAL_PERIOD
    connect_checks::setup_cycle_time(&mcu_pwm, 0.020, false);
    let sensor_pin = config.get("sensor_pin").s()?;
    let mcu_endstop = p.setup_pin("endstop", &sensor_pin)?;
    // the MCU objects' creation order (stepper.py's log, kiln-host builds them)
    crate::modules::motion_stepper::state(p).borrow_mut().mcu_objects.push(crate::modules::motion_stepper::MotionObj::Endstop(mcu_endstop.clone(), None));
    let output_mode = config.getchoice("set_output_mode", Choices::List(vec![PyVal::from("5V"), PyVal::from("OD"), PyVal::None])).none().val()?;
    let output_mode = match output_mode {
        PyVal::Str(s) => Some(s.to_string()),
        _ => None,
    };
    let pin_up_not_triggered = config.getboolean("pin_up_reports_not_triggered").d(true).b()?;
    let pin_up_touch_triggered = config.getboolean("pin_up_touch_mode_reports_triggered").d(true).b()?;
    let pin_move_time = config.getfloat("pin_move_time").d(0.680).above(0.).f()?;
    // DescendToEndstopHelper (LookupZSteppers: an event handler)
    let z_min_position = lookup_minimum_z(config)?;
    p.lookup_object("gcode")?;
    p.register_command("BLTOUCH_DEBUG")?;
    p.register_command("BLTOUCH_STORE")?;
    // SampleAveragingHelper: an event handler; ProbeCommandHelper
    probe_command_helper(p, config, true)?;
    homing_via_probe_helper(p, offsets.z_offset)?;
    Ok(BLTouch {
        offsets,
        params,
        stow_on_each_sample,
        probe_touch_mode,
        mcu_pwm,
        mcu_endstop,
        output_mode,
        pin_up_not_triggered,
        pin_up_touch_triggered,
        pin_move_time,
        z_min_position,
    })
}

/// z_tilt.ZTilt (the config values)
pub struct ZTilt {
    pub z_positions: Vec<Vec<f64>>,
    /// RetryHelper's defaults
    pub retries: i64,
    pub retry_tolerance: f64,
    pub probe_helper: super::probe::ProbePoints,
}

/// The toolhead's Z steppers (kin.get_steppers() with is_active_axis('z'),
/// a cartesian or corexy Z rail): stepper_z and its extra steppers
/// stepper_z1, stepper_z2, ... among the steppers made at load
#[optimize(size)]
fn z_stepper_count(p: &Printer) -> usize {
    let st = crate::modules::motion_stepper::state(p);
    let st = st.borrow();
    st.steppers
        .iter()
        .filter(|(s, _)| s.name == "stepper_z" || s.name.strip_prefix("stepper_z").is_some_and(|r| !r.is_empty() && r.bytes().all(|b| b.is_ascii_digit())))
        .count()
}

// z_tilt.ZTilt.__init__
#[optimize(size)]
pub fn z_tilt_config(p: &mut Printer, config: &ConfigWrapper) -> Result<ZTilt> {
    let v = config.getlists("z_positions").seps(&[",", "\n"]).parser(ListParser::Float).count(2).val()?;
    let z_positions = float_rows(&v);
    let z_count = z_positions.len();
    // RetryHelper
    p.lookup_object("gcode")?;
    let retries = config.getint("retries").d(0).minval(0).i()?;
    let retry_tolerance = config.getfloat("retry_tolerance").d(0.).above(0.).f()?;
    let ph = probe_points_helper(p, config, None)?;
    ph.minimum_points(2)?;
    // ZAdjustStatus: an event handler; ZAdjustHelper.handle_connect
    let name = config.get_name().to_string();
    let h: Handler = Rc::new(move |p: &mut Printer, _| {
        p.lookup_object("toolhead")?;
        let n_steppers = z_stepper_count(p);
        if n_steppers != z_count {
            return Err(Error::config(format!("{name} z_positions needs exactly {n_steppers} items")));
        }
        if n_steppers < 2 {
            return Err(Error::config(format!("{name} requires multiple z steppers")));
        }
        Ok(None)
    });
    p.register_event_handler("klippy:connect", h);
    p.register_command("Z_TILT_ADJUST")?;
    Ok(ZTilt { z_positions, retries, retry_tolerance, probe_helper: ph })
}
