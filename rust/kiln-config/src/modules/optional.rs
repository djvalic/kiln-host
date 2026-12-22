//! Config shapes of the optional upstream modules an AD5X can switch on
//! without new hardware (stage 9, docs/bleeding-edge.md "Stage 9: print
//! path", the module list): sdcard_loop, homing_heaters, board_pins,
//! skew_correction, static_digital_output, duplicate_pin_override
//! (safe_z_home stays refused: Kiln's G28 is
//! homing_override, which klippy refuses next to it). kiln-host adds their runtime
//! (kiln-host/src/extras/optional.rs).

use crate::configfile::ConfigWrapper;
use crate::error::Result;
use crate::modules::{lc, lcp};
use crate::printer::{Object, Printer, Registry};
use crate::PyVal;
use std::rc::Rc;

pub fn register(r: &mut Registry) {
    r.register("sdcard_loop", lc(sdcard_loop_load_config));
    r.register("homing_heaters", lc(homing_heaters_load_config));
    r.register("board_pins", crate::printer::Module { load_config: Some(board_pins_load_config), load_config_prefix: Some(board_pins_load_config) });
    r.register("skew_correction", lc(skew_correction_load_config));
    r.register("static_digital_output", lcp(static_digital_output_load_config_prefix));
    r.register("duplicate_pin_override", lc(duplicate_pin_override_load_config));
    // stage 12
    r.register("controller_fan", lcp(|p, c| Ok(Rc::new(controller_fan_config(p, c)?))));
    r.register("temperature_fan", lcp(|p, c| Ok(Rc::new(temperature_fan_config(p, c)?))));
    r.register("bed_screws", lc(|p, c| Ok(Rc::new(bed_screws_config(p, c)?))));
    r.register("bed_tilt", lc(|p, c| Ok(Rc::new(bed_tilt_config(p, c)?))));
    // stage 15
    r.register("pwm_cycle_time", lcp(|p, c| Ok(Rc::new(pwm_cycle_time_config(p, c)?))));
    r.register("multi_pin", lcp(|p, c| Ok(multi_pin_config(p, c)?)));
    r.register("axis_twist_compensation", lc(|p, c| Ok(Rc::new(axis_twist_compensation_config(p, c)?))));
    r.register("extruder_stepper", lcp(|p, c| Ok(Rc::new(extruder_stepper_config(p, c)?))));
    let m = crate::printer::Module {
        load_config: Some(|p, c| Ok(Rc::new(endstop_phases_config(p, c)?))),
        load_config_prefix: Some(|p, c| Ok(Rc::new(endstop_phase_config(p, c)?))),
    };
    r.register("endstop_phase", m);
    r.register("buttons", lc(|p, c| Ok(Rc::new(buttons_config(p, c)?))));
    r.register("gcode_button", lcp(|p, c| Ok(Rc::new(gcode_button_config(p, c)?))));
    r.register("pwm_tool", lcp(|p, c| Ok(Rc::new(pwm_tool_config(p, c)?))));
}

/// A module whose config shape is commands and handlers only
pub struct Plain(pub &'static str);

// sdcard_loop.SDCardLoop.__init__
pub fn sdcard_loop_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Plain> {
    p.load_object(config, "virtual_sdcard")?;
    p.lookup_object("gcode")?;
    for c in ["SDCARD_LOOP_BEGIN", "SDCARD_LOOP_END", "SDCARD_LOOP_DESIST"] {
        p.register_command(c)?;
    }
    Ok(Plain("sdcard_loop"))
}

fn sdcard_loop_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(sdcard_loop_config(p, config)?))
}

/// homing_heaters.HomingHeaters
pub struct HomingHeaters {
    /// heaters (None: every heater, at connect)
    pub heaters: Option<Vec<String>>,
    /// steppers (None: any homing)
    pub steppers: Option<Vec<String>>,
}

fn strs(v: PyVal) -> Option<Vec<String>> {
    match v {
        PyVal::None => None,
        PyVal::Tuple(l) | PyVal::List(l) => Some(
            l.into_iter()
                .map(|x| match x {
                    PyVal::Str(s) => s,
                    o => format!("{o:?}"),
                })
                .collect(),
        ),
        o => Some(vec![format!("{o:?}")]),
    }
}

// homing_heaters.HomingHeaters.__init__
pub fn homing_heaters_config(p: &mut Printer, config: &ConfigWrapper) -> Result<HomingHeaters> {
    let heaters = strs(config.getlist("heaters").none().val()?);
    let steppers = strs(config.getlist("steppers").none().val()?);
    p.load_object(config, "heaters")?;
    // HomingHeaters.handle_connect's checks (the runtime fills the
    // default heater list)
    let (hs, ss) = (heaters.clone(), steppers.clone());
    let repr = |v: &[String]| {
        let items: Vec<String> = v.iter().map(|s| crate::py::repr_str(s)).collect();
        if items.len() == 1 { format!("({},)", items[0]) } else { format!("({})", items.join(", ")) }
    };
    let h: crate::printer::Handler = Rc::new(move |p: &mut Printer, _| {
        if let Some(d) = &hs {
            let all = p.lookup::<super::heaters::Heaters>("heaters")?.borrow().available_heaters.clone();
            if !d.iter().all(|x| all.contains(x)) {
                return Err(crate::error::Error::config(format!("One or more of these heaters are unknown: {}", repr(d))));
            }
        }
        if let Some(f) = &ss {
            // kin.get_steppers(): the rails' steppers (stepper_*)
            let all: Vec<String> = super::motion_stepper::state(p)
                .borrow()
                .steppers
                .iter()
                .map(|(s, _)| s.name.clone())
                .filter(|n| n.starts_with("stepper_"))
                .collect();
            if !f.iter().all(|x| all.contains(x)) {
                return Err(crate::error::Error::config(format!("One or more of these steppers are unknown: {}", repr(f))));
            }
        }
        Ok(None)
    });
    p.register_event_handler("klippy:connect", h);
    Ok(HomingHeaters { heaters, steppers })
}

fn homing_heaters_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(homing_heaters_config(p, config)?))
}

// board_pins.PrinterBoardAliases.__init__
fn board_pins_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let pins = p.pins()?;
    let mcu_names = strs(config.getlist("mcu").d(PyVal::Tuple(vec!["mcu".into()])).val()?).unwrap_or_default();
    for n in &mcu_names {
        pins.borrow_mut().get_pin_resolver(n)?;
    }
    let mut options = vec!["aliases".to_string()];
    options.extend(config.get_prefix_options("aliases_")?);
    for opt in &options {
        let v = config.getlists(opt).seps(&["=", ","]).count(2).val()?;
        let PyVal::Tuple(pairs) = v else { continue };
        for pair in pairs {
            let PyVal::Tuple(nv) = pair else { continue };
            let (PyVal::Str(name), PyVal::Str(value)) = (&nv[0], &nv[1]) else { continue };
            for n in &mcu_names {
                let mut pp = pins.borrow_mut();
                let r = pp.get_pin_resolver(n)?;
                if value.starts_with('<') && value.ends_with('>') {
                    r.reserve_pin(&p.shared, name, value)?;
                } else {
                    r.alias_pin(&p.shared, name, value)?;
                }
            }
        }
    }
    Ok(Rc::new(Plain("board_pins")))
}

/// skew_correction.PrinterSkew
pub struct PrinterSkew {
    pub name: String,
    /// skew_profiles: (name, xy, xz, yz) in the config's order
    pub profiles: Vec<(String, f64, f64, f64)>,
}

// skew_correction.PrinterSkew.__init__ (its transform is set at connect)
pub fn skew_correction_config(p: &mut Printer, config: &ConfigWrapper) -> Result<PrinterSkew> {
    let name = config.get_name().to_string();
    let mut profiles = Vec::new();
    for profile in config.get_prefix_sections(&name) {
        if profile.get_name() == name {
            continue;
        }
        let pname = profile.get_name().splitn(2, ' ').nth(1).unwrap_or("").to_string();
        let xy = profile.getfloat("xy_skew").f()?;
        let xz = profile.getfloat("xz_skew").f()?;
        let yz = profile.getfloat("yz_skew").f()?;
        match profiles.iter_mut().find(|(n, ..): &&mut (String, f64, f64, f64)| *n == pname) {
            Some(e) => *e = (pname, xy, xz, yz),
            None => profiles.push((pname, xy, xz, yz)),
        }
    }
    p.lookup_object("gcode")?;
    for c in ["GET_CURRENT_SKEW", "CALC_MEASURED_SKEW", "SET_SKEW", "SKEW_PROFILE"] {
        p.register_command(c)?;
    }
    Ok(PrinterSkew { name, profiles })
}

fn skew_correction_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(skew_correction_config(p, config)?))
}

// static_digital_output.PrinterStaticDigitalOut.__init__
fn static_digital_output_load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let pins = strs(config.getlist("pins").val()?).unwrap_or_default();
    for pin_desc in pins {
        let pp = p.lookup_pin(&pin_desc, true, false, None)?;
        crate::pins::multi_pin_attr(&pp, "add_config_cmd")?;
        crate::connect_checks::add_config_cmd(&*pp.chip, format!("set_digital_out pin={} value={}", pp.pin, (pp.invert == 0) as i64));
    }
    Ok(Rc::new(Plain("static_digital_output")))
}

// duplicate_pin_override.PrinterDupPinOverride.__init__
fn duplicate_pin_override_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let pins = p.pins()?;
    for pin_desc in strs(config.getlist("pins").val()?).unwrap_or_default() {
        pins.borrow_mut().allow_multi_use_pin(&p.shared, &pin_desc)?;
    }
    Ok(Rc::new(Plain("duplicate_pin_override")))
}

/// A tuple of names as Python's repr shows it: ('a',) or ('a', 'b')
pub fn repr_names(v: &[String]) -> String {
    let items: Vec<String> = v.iter().map(|s| crate::py::repr_str(s)).collect();
    if items.len() == 1 { format!("({},)", items[0]) } else { format!("({})", items.join(", ")) }
}

/// controller_fan.ControllerFan
#[derive(Debug)]
pub struct ControllerFan {
    /// stepper (None: every stepper of stepper_enable, at connect)
    pub stepper_names: Option<Vec<String>>,
    pub fan: super::heaters_fan::Fan,
    pub fan_speed: f64,
    pub idle_speed: f64,
    pub idle_timeout: i64,
    pub heater_names: Vec<String>,
}

// controller_fan.ControllerFan.__init__ (its handle_connect's lookups and
// checks are registered here; the runtime keeps the lists)
pub fn controller_fan_config(p: &mut Printer, config: &ConfigWrapper) -> Result<ControllerFan> {
    let stepper_names = strs(config.getlist("stepper").none().val()?);
    p.load_object(config, "stepper_enable")?;
    p.load_object(config, "heaters")?;
    let fan = super::heaters_fan::fan_new(p, config, 0.)?;
    let fan_speed = config.getfloat("fan_speed").d(1.).minval(0.).maxval(1.).f()?;
    let idle_speed = config.getfloat("idle_speed").d(fan_speed).minval(0.).maxval(1.).f()?;
    let idle_timeout = config.getint("idle_timeout").d(30).minval(0).i()? as i64;
    let heater_names = strs(config.getlist("heater").d(PyVal::Tuple(vec!["extruder".into()])).val()?).unwrap_or_default();
    let (hn, sn) = (heater_names.clone(), stepper_names.clone());
    let h: crate::printer::Handler = Rc::new(move |p: &mut Printer, _| {
        p.lookup_object("heaters")?;
        for n in &hn {
            super::heaters::lookup_heater(p, n)?;
        }
        if let Some(names) = &sn {
            // stepper_enable.get_steppers()
            let all: Vec<String> = super::motion_stepper::state(p).borrow().steppers.iter().map(|(s, _)| s.name.clone()).collect();
            if !names.iter().all(|x| all.contains(x)) {
                return Err(crate::error::Error::config(format!(
                    "One or more of these steppers are unknown: {} (valid steppers are: {})",
                    repr_names(names),
                    all.join(", ")
                )));
            }
        }
        Ok(None)
    });
    p.register_event_handler("klippy:connect", h);
    Ok(ControllerFan { stepper_names, fan, fan_speed, idle_speed, idle_timeout, heater_names })
}

/// temperature_fan's control algorithm
#[derive(Debug, Clone)]
pub enum FanControl {
    /// ControlBangBang: max_delta
    Watermark { max_delta: f64 },
    /// ControlPID: Kp, Ki, Kd (over PID_PARAM_BASE), min_deriv_time
    Pid { kp: f64, ki: f64, kd: f64, min_deriv_time: f64 },
}

/// temperature_fan.TemperatureFan
#[derive(Debug)]
pub struct TemperatureFan {
    /// config.get_name().split()[1]
    pub name: String,
    pub fan: super::heaters_fan::Fan,
    pub min_temp: f64,
    pub max_temp: f64,
    pub sensor: super::heaters::Sensor,
    pub max_speed: f64,
    pub min_speed: f64,
    pub target_temp: f64,
    pub control: FanControl,
}

// temperature_fan.TemperatureFan.__init__
pub fn temperature_fan_config(p: &mut Printer, config: &ConfigWrapper) -> Result<TemperatureFan> {
    use super::heaters::KELVIN_TO_CELSIUS;
    let name = config.get_name().split(crate::py::isspace).filter(|s| !s.is_empty()).nth(1).unwrap_or("").to_string();
    let fan = super::heaters_fan::fan_new(p, config, 1.)?;
    let min_temp = config.getfloat("min_temp").minval(KELVIN_TO_CELSIUS).f()?;
    let max_temp = config.getfloat("max_temp").above(min_temp).f()?;
    p.load_object(config, "heaters")?;
    let sensor = super::heaters::setup_sensor_shape(p, config)?;
    sensor.setup_minmax(min_temp, max_temp)?;
    super::heaters::register_sensor(p, config, None)?;
    let max_speed = config.getfloat("max_speed").d(1.).above(0.).maxval(1.).f()?;
    let min_speed = config.getfloat("min_speed").d(0.3).minval(0.).maxval(1.).f()?;
    let target_temp = config.getfloat("target_temp").d(if max_temp > 40. { 40. } else { max_temp }).minval(min_temp).maxval(max_temp).f()?;
    let algos = crate::configfile::Choices::Dict(vec![
        ("watermark".into(), PyVal::Repr("<class 'extras.temperature_fan.ControlBangBang'>".into())),
        ("pid".into(), PyVal::Repr("<class 'extras.temperature_fan.ControlPID'>".into())),
    ]);
    let algo = config.getchoice("control", algos).val()?;
    let control = if algo.py_str().contains("ControlPID") {
        // ControlPID.__init__
        let kp = config.getfloat("pid_Kp").f()? / 255.;
        let ki = config.getfloat("pid_Ki").f()? / 255.;
        let kd = config.getfloat("pid_Kd").f()? / 255.;
        let min_deriv_time = config.getfloat("pid_deriv_time").d(2.).above(0.).f()?;
        FanControl::Pid { kp, ki, kd, min_deriv_time }
    } else {
        // ControlBangBang.__init__
        FanControl::Watermark { max_delta: config.getfloat("max_delta").d(2.0).above(0.).f()? }
    };
    p.lookup_object("gcode")?;
    p.register_mux_command("SET_TEMPERATURE_FAN_TARGET", "TEMPERATURE_FAN", name.as_str())?;
    Ok(TemperatureFan { name, fan, min_temp, max_temp, sensor, max_speed, min_speed, target_temp, control })
}

/// bed_screws.BedScrews
#[derive(Debug)]
pub struct BedScrews {
    /// states['adjust'] and states['fine']: ((x, y), name)
    pub adjust: Vec<([f64; 2], String)>,
    pub fine: Vec<([f64; 2], String)>,
    pub speed: f64,
    pub lift_speed: f64,
    pub horizontal_move_z: f64,
    pub probe_z: f64,
}

fn coord2(v: &PyVal) -> [f64; 2] {
    let f = |x: &PyVal| match x {
        PyVal::Float(f) => *f,
        PyVal::Int(i) => *i as f64,
        _ => 0.,
    };
    match v {
        PyVal::Tuple(l) | PyVal::List(l) if l.len() == 2 => [f(&l[0]), f(&l[1])],
        _ => [0., 0.],
    }
}

// bed_screws.BedScrews.__init__
pub fn bed_screws_config(p: &mut Printer, config: &ConfigWrapper) -> Result<BedScrews> {
    let (mut adjust, mut fine) = (Vec::new(), Vec::new());
    for i in 0..99 {
        let prefix = format!("screw{}", i + 1);
        if config.get(&prefix).none().val()?.is_none() {
            break;
        }
        let coord = coord2(&config.getfloatlist(&prefix).count(2).val()?);
        let default = format!("screw at {},{}", kiln_motion::py::fmt_f(coord[0], 3), kiln_motion::py::fmt_f(coord[1], 3));
        let name = config.get(&format!("{prefix}_name")).d(default.as_str()).s()?;
        adjust.push((coord, name.clone()));
        let pfa = format!("{prefix}_fine_adjust");
        if !config.get(&pfa).none().val()?.is_none() {
            let fc = coord2(&config.getfloatlist(&pfa).count(2).val()?);
            fine.push((fc, name));
        }
    }
    if adjust.len() < 3 {
        return Err(crate::error::Error::config("bed_screws: Must have at least three screws"));
    }
    let speed = config.getfloat("speed").d(50.).above(0.).f()?;
    let lift_speed = config.getfloat("probe_speed").d(5.).above(0.).f()?;
    let horizontal_move_z = config.getfloat("horizontal_move_z").d(5.).f()?;
    let probe_z = config.getfloat("probe_height").d(0.).f()?;
    p.lookup_object("gcode")?;
    p.register_command("BED_SCREWS_ADJUST")?;
    Ok(BedScrews { adjust, fine, speed, lift_speed, horizontal_move_z, probe_z })
}

/// bed_tilt.BedTilt
#[derive(Debug)]
pub struct BedTilt {
    pub x_adjust: f64,
    pub y_adjust: f64,
    pub z_adjust: f64,
    /// BedTiltCalibrate's ProbePointsHelper (points given)
    pub calibrate: Option<super::probe::ProbePoints>,
}

// bed_tilt.BedTilt.__init__: with Kiln's [bed_mesh] (ad5x.cfg) one of
// the two set_move_transform calls raises klippy's "G-Code move
// transform already specified"
pub fn bed_tilt_config(p: &mut Printer, config: &ConfigWrapper) -> Result<BedTilt> {
    let h: crate::printer::Handler = Rc::new(|p: &mut Printer, _| {
        p.lookup_object("toolhead")?;
        Ok(None)
    });
    p.register_event_handler("klippy:connect", h);
    let x_adjust = config.getfloat("x_adjust").d(0.).f()?;
    let y_adjust = config.getfloat("y_adjust").d(0.).f()?;
    let z_adjust = config.getfloat("z_adjust").d(0.).f()?;
    let mut calibrate = None;
    if !config.get("points").none().val()?.is_none() {
        // BedTiltCalibrate.__init__
        let ph = super::probe::probe_points_helper(p, config, None)?;
        ph.minimum_points(3)?;
        p.lookup_object("gcode")?;
        p.register_command("BED_TILT_CALIBRATE")?;
        calibrate = Some(ph);
    }
    p.load_object(config, "gcode_move")?;
    super::motion::set_move_transform(p, "bed_tilt", false)?;
    Ok(BedTilt { x_adjust, y_adjust, z_adjust, calibrate })
}

/// pwm_cycle_time.PrinterOutputPWMCycle
#[derive(Debug)]
pub struct PwmCycleTime {
    /// the MCU_pwm_cycle's pin (mcu, pin, invert)
    pub mcu: String,
    pub pin: String,
    pub invert: bool,
    pub scale: f64,
    pub last_value: f64,
    pub shutdown_value: f64,
    pub cycle_time: f64,
    pub pin_name: String,
}

/// mcu.MAX_NOMINAL_DURATION (MCU.max_nominal_duration())
const MAX_NOMINAL_DURATION: f64 = 3.0;

// pwm_cycle_time.PrinterOutputPWMCycle.__init__ (and MCU_pwm_cycle.__init__)
pub fn pwm_cycle_time_config(p: &mut Printer, config: &ConfigWrapper) -> Result<PwmCycleTime> {
    let scale = config.getfloat("scale").d(1.).above(0.).f()?;
    let last_value = config.getfloat("value").d(0.).minval(0.).maxval(scale).f()? / scale;
    let shutdown_value = config.getfloat("shutdown_value").d(0.).minval(0.).maxval(scale).f()? / scale;
    p.lookup_object("pins")?;
    let pin_desc = config.get("pin").s()?;
    let pp = p.lookup_pin(&pin_desc, true, false, None)?;
    // pin_params['chip'].max_nominal_duration()
    let Some(m) = pp.chip.as_mcu() else {
        if pp.chip_name == "multi_pin" {
            return Err(crate::error::Error::internal(
                "AttributeError",
                "'PrinterMultiPin' object has no attribute 'max_nominal_duration'",
            ));
        }
        return Err(crate::error::Error::not_ported("pwm_cycle_time on a chip that is not an MCU"));
    };
    let cycle_time = config.getfloat("cycle_time").d(0.100).above(0.).maxval(MAX_NOMINAL_DURATION).f()?;
    // MCU_pwm_cycle.__init__: register_config_callback(self._build_config),
    // the values inverted and clamped; its config checks at connect
    // (connect_checks.rs "pwm_cycle")
    let pin = Rc::new(super::core::McuPin {
        mcu: m.name.clone(),
        pin_type: "pwm_cycle".to_string(),
        pin: pp.pin.clone(),
        invert: pp.invert,
        pullup: pp.pullup,
        setup: std::cell::RefCell::new(crate::connect_checks::PinSetup::new("pwm", pp.invert)),
    });
    {
        let (mut sv, mut sd) = (last_value, shutdown_value);
        if pp.invert != 0 {
            sv = 1. - sv;
            sd = 1. - sd;
        }
        let mut s = pin.setup.borrow_mut();
        s.max_duration = 0.;
        s.cycle_time = cycle_time;
        s.start_value = clamp01(sv);
        s.shutdown_value = clamp01(sd);
    }
    m.cfg.borrow_mut().register_config_callback(crate::connect_checks::Callback::Pin(pin));
    let name = config.get_name();
    let pin_name = name.split_whitespace().nth(1).unwrap_or("").to_string();
    p.lookup_object("gcode")?;
    p.register_mux_command("SET_PIN", "PIN", pin_name.as_str())?;
    Ok(PwmCycleTime {
        mcu: m.name.clone(),
        pin: pp.pin.clone(),
        invert: pp.invert != 0,
        scale,
        last_value,
        shutdown_value,
        cycle_time,
        pin_name,
    })
}

// Python max(0., min(1., v))
fn clamp01(v: f64) -> f64 {
    let m = if v < 1. { v } else { 1. };
    if m > 0. { m } else { 0. }
}

/// multi_pin.PrinterMultiPin: a section's pins and what setup_pin made
/// of them
pub struct MultiPin {
    /// the section's name ("multi_pin NAME")
    pub section: String,
    pub pin_list: Vec<String>,
    /// setup_pin's pin_type and its pins (ppins.setup_pin of each, in order)
    pub setup: std::cell::RefCell<Option<(String, Vec<Object>)>>,
}

impl std::fmt::Debug for MultiPin {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "PrinterMultiPin({} {:?})", self.section, self.pin_list)
    }
}

impl MultiPin {
    /// the pins setup_pin made (empty before)
    pub fn mcu_pins(&self) -> Vec<Object> {
        self.setup.borrow().as_ref().map(|(_, l)| l.clone()).unwrap_or_default()
    }
}

/// The "multi_pin" pin chip: klippy registers the first PrinterMultiPin
/// as the chip and finds the others by `lookup_object('multi_pin ' +
/// pin)`; here the chip keeps every PrinterMultiPin made so far (they are
/// printer objects from the end of their load_config_prefix on, as here)
pub struct MultiPinChip {
    pub shared: Rc<crate::configfile::Shared>,
    pub pins: std::rc::Weak<std::cell::RefCell<crate::pins::PrinterPins>>,
    pub objs: std::cell::RefCell<Vec<Rc<MultiPin>>>,
}

impl crate::pins::PinChip for MultiPinChip {
    // PrinterMultiPin.setup_pin(pin_type, pin_params)
    fn setup_pin(&self, pin_type: &str, params: &crate::pins::PinParams) -> Result<Object> {
        let pin_name = &params.pin;
        let name = format!("multi_pin {pin_name}");
        let found = self.objs.borrow().iter().find(|o| o.section == name).cloned();
        let Some(mp) = found else {
            self.shared.rec("lookup_missing", vec![("name", serde_json::json!(name)), ("has_default", serde_json::json!(true))]);
            return Err(crate::error::Error::pins(format!("multi_pin {pin_name} not configured")));
        };
        if mp.setup.borrow().is_some() {
            return Err(crate::error::Error::pins(format!("Can't setup multi_pin {pin_name} twice")));
        }
        let invert = if params.invert != 0 { "!" } else { "" };
        let pins = self.pins.upgrade().expect("multi_pin: the pins object");
        // ppins.setup_pin(pin_type, invert + pin_desc) of each: inside the
        // outer setup_pin, so config_trace.py records none of them
        let was = self.shared.no_trace.replace(true);
        let mut made = Vec::new();
        let mut res = Ok(());
        for desc in &mp.pin_list {
            let r = pins.borrow_mut().setup_pin_params(&self.shared, pin_type, &format!("{invert}{desc}"));
            match r.and_then(|pp| pp.chip.setup_pin(pin_type, &pp)) {
                Ok(o) => made.push(o),
                Err(e) => {
                    res = Err(e);
                    break;
                }
            }
        }
        self.shared.no_trace.set(was);
        res?;
        *mp.setup.borrow_mut() = Some((pin_type.to_string(), made));
        Ok(mp)
    }

    fn as_multi_pin(&self) -> Option<&MultiPinChip> {
        Some(self)
    }
}

// multi_pin.PrinterMultiPin.__init__
pub fn multi_pin_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Rc<MultiPin>> {
    let pins = p.pins()?;
    let chip = Rc::new(MultiPinChip {
        shared: p.shared.clone(),
        pins: Rc::downgrade(&pins),
        objs: std::cell::RefCell::new(Vec::new()),
    });
    // ppins.register_chip('multi_pin', self); the error of the second one
    // is ignored
    let r = pins.borrow_mut().register_chip(&p.shared, "multi_pin", chip);
    let _ = r;
    let pin_list = strs(config.getlist("pins").val()?).unwrap_or_default();
    let mp = Rc::new(MultiPin { section: config.get_name().to_string(), pin_list, setup: std::cell::RefCell::new(None) });
    let c = pins.borrow().chip("multi_pin");
    if let Some(c) = c.as_deref().and_then(|c| c.as_multi_pin()) {
        c.objs.borrow_mut().push(mp.clone());
    }
    Ok(mp)
}

/// axis_twist_compensation.AxisTwistCompensation (and its Calibrater's
/// config)
#[derive(Debug, Clone)]
pub struct AxisTwistCompensation {
    pub horizontal_move_z: f64,
    pub speed: f64,
    pub calibrate_start_x: Option<f64>,
    pub calibrate_end_x: Option<f64>,
    pub calibrate_y: Option<f64>,
    pub z_compensations: Vec<f64>,
    pub compensation_start_x: Option<f64>,
    pub compensation_end_x: Option<f64>,
    pub calibrate_start_y: Option<f64>,
    pub calibrate_end_y: Option<f64>,
    pub calibrate_x: Option<f64>,
    pub compensation_start_y: Option<f64>,
    pub compensation_end_y: Option<f64>,
    pub zy_compensations: Vec<f64>,
    /// Calibrater.configname
    pub configname: String,
}

fn floats(v: PyVal) -> Vec<f64> {
    match v {
        PyVal::Tuple(l) | PyVal::List(l) => l
            .into_iter()
            .map(|x| match x {
                PyVal::Float(f) => f,
                PyVal::Int(i) => i as f64,
                _ => 0.,
            })
            .collect(),
        _ => Vec::new(),
    }
}

// axis_twist_compensation.AxisTwistCompensation.__init__ (Calibrater's
// __init__ and _handle_connect's check)
pub fn axis_twist_compensation_config(p: &mut Printer, config: &ConfigWrapper) -> Result<AxisTwistCompensation> {
    p.lookup_object("gcode")?;
    let horizontal_move_z = config.getfloat("horizontal_move_z").d(5.).f()?;
    let speed = config.getfloat("speed").d(50.).f()?;
    let calibrate_start_x = config.getfloat("calibrate_start_x").none().of()?;
    let calibrate_end_x = config.getfloat("calibrate_end_x").none().of()?;
    let calibrate_y = config.getfloat("calibrate_y").none().of()?;
    let z_compensations = floats(config.getlists("z_compensations").d(PyVal::List(Vec::new())).parser(crate::configfile::ListParser::Float).val()?);
    let compensation_start_x = config.getfloat("compensation_start_x").none().of()?;
    let compensation_end_x = config.getfloat("compensation_end_x").none().of()?;
    let calibrate_start_y = config.getfloat("calibrate_start_y").none().of()?;
    let calibrate_end_y = config.getfloat("calibrate_end_y").none().of()?;
    let calibrate_x = config.getfloat("calibrate_x").none().of()?;
    let compensation_start_y = config.getfloat("compensation_start_y").none().of()?;
    let compensation_end_y = config.getfloat("compensation_end_y").none().of()?;
    let zy_compensations = floats(config.getlists("zy_compensations").d(PyVal::List(Vec::new())).parser(crate::configfile::ListParser::Float).val()?);
    // Calibrater.__init__
    p.lookup_object("gcode")?;
    let h: crate::printer::Handler = Rc::new(|p: &mut Printer, _| {
        if p.lookup_object_opt("probe").is_none() {
            return Err(crate::error::Error::config("AXIS_TWIST_COMPENSATION requires [probe] to be defined"));
        }
        Ok(None)
    });
    p.register_event_handler("klippy:connect", h);
    let configname = config.get_name().to_string();
    p.lookup_object("gcode")?;
    p.register_command("AXIS_TWIST_COMPENSATION_CALIBRATE")?;
    Ok(AxisTwistCompensation {
        horizontal_move_z,
        speed,
        calibrate_start_x,
        calibrate_end_x,
        calibrate_y,
        z_compensations,
        compensation_start_x,
        compensation_end_x,
        calibrate_start_y,
        calibrate_end_y,
        calibrate_x,
        compensation_start_y,
        compensation_end_y,
        zy_compensations,
        configname,
    })
}

/// extruder_stepper.PrinterExtruderStepper
pub struct PrinterExtruderStepper {
    pub extruder_stepper: super::motion::ExtruderStepper,
    pub extruder_name: String,
}

// extruder_stepper.PrinterExtruderStepper.__init__ (handle_connect's
// sync_to_extruder check: a name that is not a PrinterExtruder raises a
// command error, klippy's "Internal error during connect")
pub fn extruder_stepper_config(p: &mut Printer, config: &ConfigWrapper) -> Result<PrinterExtruderStepper> {
    let extruder_stepper = super::motion::extruder_stepper_new(p, config)?;
    let extruder_name = config.get("extruder").s()?;
    let n = extruder_name.clone();
    let h: crate::printer::Handler = Rc::new(move |p: &mut Printer, _| {
        if n.is_empty() {
            return Ok(None);
        }
        let ok = p.lookup_object_opt(&n).is_some_and(|o| o.downcast_ref::<super::motion::PrinterExtruder>().is_some());
        if !ok {
            return Err(crate::error::Error::command(format!("'{n}' is not a valid extruder.")));
        }
        Ok(None)
    });
    p.register_event_handler("klippy:connect", h);
    Ok(PrinterExtruderStepper { extruder_stepper, extruder_name })
}

/// endstop_phase.TRINAMIC_DRIVERS
pub const TRINAMIC_DRIVERS: [&str; 7] = ["tmc2130", "tmc2208", "tmc2209", "tmc2240", "tmc2660", "tmc5160", "tmc5262"];

/// endstop_phase.EndstopPhase
#[derive(Debug, Clone)]
pub struct EndstopPhase {
    /// the stepper's name
    pub name: String,
    pub step_dist: f64,
    pub phases: i64,
    pub endstop_phase: Option<i64>,
    pub endstop_align_zero: bool,
    pub endstop_phase_accuracy: i64,
}

/// endstop_phase.EndstopPhases (the module object)
pub struct EndstopPhases;

// endstop_phase.PhaseCalc.convert_phase(driver_phase, driver_phases)
pub fn convert_phase(driver_phase: i64, driver_phases: i64, phases: i64) -> i64 {
    let v = (driver_phase as f64 / driver_phases as f64 * phases as f64 + 0.5) as i64;
    v.rem_euclid(phases)
}

// endstop_phase.PhaseCalc.lookup_tmc's lookups (lookup_object(name, None)
// of each driver type until one exists): the driver's section
pub fn lookup_tmc(p: &Printer, name: &str) -> Option<String> {
    for driver in TRINAMIC_DRIVERS {
        let driver_name = format!("{driver} {name}");
        if p.lookup_object_opt(&driver_name).is_some() {
            return Some(driver_name);
        }
    }
    None
}

// endstop_phase.EndstopPhase.__init__
pub fn endstop_phase_config(p: &mut Printer, config: &ConfigWrapper) -> Result<EndstopPhase> {
    let name = config.get_name().split_whitespace().skip(1).collect::<Vec<_>>().join(" ");
    // Obtain step_distance and microsteps from stepper config section
    let sconfig = config.getsection(&name);
    let (rotation_dist, steps_per_rotation) = super::motion_stepper::parse_step_distance(&sconfig, None, false)?;
    let step_dist = rotation_dist / steps_per_rotation;
    let phases = sconfig.getint("microsteps").nv().i()? as i64 * 4;
    // Register event handlers: PhaseCalc.lookup_tmc at klippy:connect
    let n = name.clone();
    let h: crate::printer::Handler = Rc::new(move |p: &mut Printer, _| {
        lookup_tmc(p, &n);
        Ok(None)
    });
    p.register_event_handler("klippy:connect", h);
    p.load_object(config, "endstop_phase")?;
    // Read config
    let mut endstop_phase = None;
    let trigger_phase = config.get("trigger_phase").none().val()?;
    if !trigger_phase.is_none() {
        let l = config.getintlist("trigger_phase").sep("/").count(2).val()?;
        let ints: Vec<i64> = match l {
            PyVal::Tuple(l) | PyVal::List(l) => l.iter().map(|v| if let PyVal::Int(i) = v { *i as i64 } else { 0 }).collect(),
            _ => vec![0, 0],
        };
        let (pp, ps) = (ints[0], ints[1]);
        if pp >= ps {
            let tp = match &trigger_phase {
                PyVal::Str(s) => s.clone(),
                v => v.py_str(),
            };
            return Err(crate::error::Error::config(format!("Invalid trigger_phase '{tp}'")));
        }
        if ps == 0 {
            return Err(crate::error::Error::internal("ZeroDivisionError", "division by zero"));
        }
        endstop_phase = Some(convert_phase(pp, ps, phases));
    }
    let endstop_align_zero = config.getboolean("endstop_align_zero").d(false).b()?;
    let endstop_accuracy = config.getfloat("endstop_accuracy").none().above(0.).of()?;
    // Determine endstop accuracy
    let mut endstop_phase_accuracy = match endstop_accuracy {
        None => phases.div_euclid(2) - 1,
        Some(a) if endstop_phase.is_some() => (a * 0.5 / step_dist).ceil() as i64,
        Some(a) => (a / step_dist).ceil() as i64,
    };
    if endstop_phase_accuracy >= phases.div_euclid(2) {
        return Err(crate::error::Error::config(format!("Endstop for {name} is not accurate enough for stepper phase adjustment")));
    }
    if p.start_args.contains_key("debugoutput") {
        endstop_phase_accuracy = phases;
    }
    Ok(EndstopPhase { name, step_dist, phases, endstop_phase, endstop_align_zero, endstop_phase_accuracy })
}

// endstop_phase.EndstopPhases.__init__
pub fn endstop_phases_config(p: &mut Printer, _config: &ConfigWrapper) -> Result<EndstopPhases> {
    p.lookup_object("gcode")?;
    p.register_command("ENDSTOP_PHASE_CALIBRATE")?;
    Ok(EndstopPhases)
}

/// buttons.MCU_buttons as far as the config goes: its MCU, pins
/// (pin, pullup) and inverted bits, its callbacks (mask, shift, the
/// gcode_button's index)
#[derive(Debug, Default)]
pub struct McuButtons {
    pub mcu: String,
    pub pin_list: Vec<(String, i64)>,
    pub invert: i64,
    pub callbacks: Vec<(i64, i64, usize)>,
    /// the pins for the connect check (shared with its Callback::Buttons)
    pub pins: Rc<std::cell::RefCell<Vec<String>>>,
}

/// buttons.MCU_ADC_buttons: its pin, pullup and buttons (min, max, the
/// gcode_button's index), and its MCU_adc
pub struct AdcButtons {
    pub pin: String,
    pub pullup: f64,
    pub buttons: Vec<(f64, f64, usize)>,
    pub min_value: f64,
    pub max_value: f64,
    pub mcu_adc: Object,
}

/// buttons.PrinterButtons
#[derive(Default)]
pub struct PrinterButtons {
    /// mcu_buttons by MCU name (the last MCU_buttons of each) and every
    /// MCU_buttons made, in order
    pub mcu_buttons: std::cell::RefCell<Vec<(String, usize)>>,
    pub all_mcu_buttons: std::cell::RefCell<Vec<McuButtons>>,
    pub adc_buttons: std::cell::RefCell<Vec<AdcButtons>>,
    /// the button callbacks made so far (gcode_buttons, and the filament
    /// sensors of modules/hw.rs): a callback is its index
    pub gcode_buttons: std::cell::Cell<usize>,
}

/// buttons.ADC_REPORT_TIME etc.
pub const ADC_REPORT_TIME: f64 = 0.010;
pub const ADC_SAMPLE_TIME: f64 = 0.001;
pub const ADC_SAMPLE_COUNT: i64 = 6;
pub const ADC_BATCH_COUNT: i64 = 5;

// buttons.PrinterButtons.__init__
pub fn buttons_config(p: &mut Printer, config: &ConfigWrapper) -> Result<PrinterButtons> {
    p.load_object(config, "query_adc")?;
    Ok(PrinterButtons::default())
}

/// gcode_button.GCodeButton
#[derive(Debug, Clone)]
pub struct GCodeButton {
    pub name: String,
    pub pin: String,
    pub debounce_delay: f64,
    pub press_template: super::gcode_macro::Template,
    pub release_template: super::gcode_macro::Template,
    /// its button callback's index (PrinterButtons)
    pub index: usize,
}

// buttons.PrinterButtons.register_buttons(pins, callback) for one pin
pub fn register_buttons(p: &mut Printer, pb: &PrinterButtons, pin: &str, cb: usize) -> Result<()> {
    // Parse pins
    let pp = p.lookup_pin(pin, true, true, None)?;
    let Some(m) = pp.chip.as_mcu() else {
        let class = if pp.chip_name == "multi_pin" { "PrinterMultiPin" } else { "object" };
        return Err(crate::error::Error::internal("AttributeError", format!("'{class}' object has no attribute 'register_config_callback'")));
    };
    let mcu_name = pp.chip_name.clone();
    // Register pins and callback with the appropriate MCU
    let cur = pb.mcu_buttons.borrow().iter().find(|(n, _)| *n == mcu_name).map(|(_, i)| *i);
    let mut all = pb.all_mcu_buttons.borrow_mut();
    let i = match cur {
        Some(i) if all[i].pin_list.len() + 1 <= 8 => i,
        _ => {
            // MCU_buttons.__init__: mcu.register_config_callback(self.build_config)
            let mb = McuButtons { mcu: m.name.clone(), ..Default::default() };
            m.cfg.borrow_mut().register_config_callback(crate::connect_checks::Callback::Buttons(mb.pins.clone()));
            all.push(mb);
            let i = all.len() - 1;
            let mut map = pb.mcu_buttons.borrow_mut();
            match map.iter_mut().find(|(n, _)| *n == mcu_name) {
                Some(e) => e.1 = i,
                None => map.push((mcu_name, i)),
            }
            i
        }
    };
    // MCU_buttons.setup_buttons(pins, callback)
    let mb = &mut all[i];
    let shift = mb.pin_list.len() as i64;
    if pp.invert != 0 {
        mb.invert |= 1 << mb.pin_list.len();
    }
    let mask = 1 << mb.pin_list.len();
    mb.pin_list.push((pp.pin.clone(), pp.pullup));
    mb.pins.borrow_mut().push(pp.pin.clone());
    mb.callbacks.push((mask, shift, cb));
    Ok(())
}

// buttons.PrinterButtons.register_adc_button(pin, min_val, max_val,
// pullup, callback)
fn register_adc_button(p: &mut Printer, pb: &PrinterButtons, pin: &str, min_val: f64, max_val: f64, pullup: f64, cb: usize) -> Result<()> {
    let found = pb.adc_buttons.borrow().iter().position(|a| a.pin == pin);
    let i = match found {
        Some(i) => i,
        None => {
            // MCU_ADC_buttons.__init__
            p.lookup_object("pins")?;
            let mcu_adc = p.setup_pin("adc", pin)?;
            crate::connect_checks::setup_adc_sample(&mcu_adc, ADC_SAMPLE_COUNT);
            let query_adc = p.lookup_object("query_adc")?;
            crate::connect_checks::register_adc(&query_adc, &format!("adc_button:{}", crate::py::strip(pin)));
            let mut l = pb.adc_buttons.borrow_mut();
            l.push(AdcButtons { pin: pin.to_string(), pullup, buttons: Vec::new(), min_value: 999999999999.9, max_value: 0., mcu_adc });
            l.len() - 1
        }
    };
    // MCU_ADC_buttons.setup_button(min_value, max_value, callback)
    let mut l = pb.adc_buttons.borrow_mut();
    let a = &mut l[i];
    a.min_value = if min_val < a.min_value { min_val } else { a.min_value };
    a.max_value = if a.max_value < max_val { max_val } else { a.max_value };
    a.buttons.push((min_val, max_val, cb));
    Ok(())
}

// gcode_button.GCodeButton.__init__ (the button's index: `index`)
pub fn gcode_button_config(p: &mut Printer, config: &ConfigWrapper) -> Result<GCodeButton> {
    let name = config.get_name().split(' ').last().unwrap_or("").to_string();
    let pin = config.get("pin").s()?;
    let pbo = p.load_object(config, "buttons")?;
    let pb = pbo.downcast_ref::<PrinterButtons>().expect("buttons object");
    let index = pb.gcode_buttons.get();
    pb.gcode_buttons.set(index + 1);
    // DebounceButton(config, ...).debounce_delay
    let debounce = |config: &ConfigWrapper| config.getfloat("debounce_delay").d(0.).minval(0.).f();
    let debounce_delay;
    if config.get("analog_range").none().val()?.is_none() {
        debounce_delay = debounce(config)?;
        register_buttons(p, pb, &pin, index)?;
    } else {
        let l = config.getfloatlist("analog_range").count(2).val()?;
        let r = coord2(&l);
        let pullup = config.getfloat("analog_pullup_resistor").d(4700.).above(0.).f()?;
        debounce_delay = debounce(config)?;
        register_adc_button(p, pb, &pin, r[0], r[1], pullup, index)?;
    }
    p.load_object(config, "gcode_macro")?;
    let press_template = super::gcode_macro::load_template(p, config, "press_gcode", None)?;
    let release_template = super::gcode_macro::load_template(p, config, "release_gcode", Some(""))?;
    p.lookup_object("gcode")?;
    p.register_mux_command("QUERY_BUTTON", "BUTTON", name.as_str())?;
    Ok(GCodeButton { name, pin, debounce_delay, press_template, release_template, index })
}

/// pwm_tool.PrinterOutputPin (with its MCU_queued_pwm's setup)
#[derive(Debug)]
pub struct PwmTool {
    pub mcu: String,
    pub pin: String,
    pub invert: bool,
    pub cycle_time: f64,
    pub hardware_pwm: bool,
    pub scale: f64,
    pub max_mcu_duration: f64,
    pub last_value: f64,
    pub shutdown_value: f64,
    pub pin_name: String,
}

// pwm_tool.PrinterOutputPin.__init__ (and MCU_queued_pwm.__init__)
pub fn pwm_tool_config(p: &mut Printer, config: &ConfigWrapper) -> Result<PwmTool> {
    p.lookup_object("pins")?;
    let pin_desc = config.get("pin").s()?;
    let pp = p.lookup_pin(&pin_desc, true, false, None)?;
    // MCU_queued_pwm.__init__: mcu.create_oid() on the pin's chip
    let Some(m) = pp.chip.as_mcu() else {
        if pp.chip_name == "multi_pin" {
            return Err(crate::error::Error::internal("AttributeError", "'PrinterMultiPin' object has no attribute 'create_oid'"));
        }
        return Err(crate::error::Error::not_ported("pwm_tool on a chip that is not an MCU"));
    };
    p.load_object(config, "motion_queuing")?;
    // register_config_callback(self._build_config); _start_value and
    // _shutdown_value float(invert); the checks at connect
    // (connect_checks.rs "pwm_tool")
    let pin = Rc::new(super::core::McuPin {
        mcu: m.name.clone(),
        pin_type: "pwm_tool".to_string(),
        pin: pp.pin.clone(),
        invert: pp.invert,
        pullup: pp.pullup,
        setup: std::cell::RefCell::new(crate::connect_checks::PinSetup::new("pwm", pp.invert)),
    });
    m.cfg.borrow_mut().register_config_callback(crate::connect_checks::Callback::Pin(pin.clone()));
    let max_duration = MAX_NOMINAL_DURATION;
    let cycle_time = config.getfloat("cycle_time").d(0.100).above(0.).maxval(max_duration).f()?;
    let hardware_pwm = config.getboolean("hardware_pwm").d(false).b()?;
    {
        let mut s = pin.setup.borrow_mut();
        s.cycle_time = cycle_time;
        s.hardware_pwm = hardware_pwm;
    }
    let scale = config.getfloat("scale").d(1.).above(0.).f()?;
    // Support mcu checking for maximum duration
    let max_mcu_duration = config.getfloat("maximum_mcu_duration").d(0.).minval(0.500).maxval(max_duration).f()?;
    pin.setup.borrow_mut().max_duration = max_mcu_duration;
    // Determine start and shutdown values
    let last_value = config.getfloat("value").d(0.).minval(0.).maxval(scale).f()? / scale;
    let shutdown_value = config.getfloat("shutdown_value").d(0.).minval(0.).maxval(scale).f()? / scale;
    {
        let (mut sv, mut sd) = (last_value, shutdown_value);
        if pp.invert != 0 {
            sv = 1. - sv;
            sd = 1. - sd;
        }
        let mut s = pin.setup.borrow_mut();
        s.start_value = clamp01(sv);
        s.shutdown_value = clamp01(sd);
    }
    let name = config.get_name();
    let pin_name = name.split_whitespace().nth(1).unwrap_or("").to_string();
    p.lookup_object("gcode")?;
    p.register_mux_command("SET_PIN", "PIN", pin_name.as_str())?;
    Ok(PwmTool {
        mcu: m.name.clone(),
        pin: pp.pin.clone(),
        invert: pp.invert != 0,
        cycle_time,
        hardware_pwm,
        scale,
        max_mcu_duration,
        last_value,
        shutdown_value,
        pin_name,
    })
}

#[cfg(test)]
mod stage15_tests {
    // values from the pinned klippy's endstop_phase.PhaseCalc.convert_phase
    #[test]
    fn convert_phase() {
        for (p, ps, want) in [(13, 64, 13), (3, 16, 12), (-1, 4, 49), (7, 8, 56), (255, 256, 0)] {
            assert_eq!(super::convert_phase(p, ps, 64), want, "{p}/{ps}");
        }
    }
}
