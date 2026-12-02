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
