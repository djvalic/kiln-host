//! Config shapes of fan.py (Fan, FanTachometer, PrinterFan),
//! fan_generic, heater_fan, output_pin (Kiln's patched version:
//! GCodeRequestQueue, PrinterTemplateEvaluator, PrinterOutputPin) and
//! led (Kiln's patched version: LEDHelper, PrinterPWMLED).

use super::display::lookup_display_templates;
use crate::configfile::ConfigWrapper;
use crate::connect_checks::{self, Callback};
use crate::error::{Error, Result};
use crate::printer::{Handler, Object, Printer, Registry};
use std::rc::Rc;

/// mcu.MAX_NOMINAL_DURATION (MCU.max_nominal_duration())
const MAX_NOMINAL_DURATION: f64 = 3.0;

pub fn register(r: &mut Registry) {
    use super::{lc, lcp};
    r.register("fan", lc(|p, c| Ok(Rc::new(fan_config(p, c)?))));
    r.register("fan_generic", lcp(|p, c| Ok(Rc::new(fan_generic_config(p, c)?))));
    r.register("heater_fan", lcp(|p, c| Ok(Rc::new(heater_fan_config(p, c)?))));
    r.register("output_pin", lcp(|p, c| Ok(Rc::new(output_pin_config(p, c)?))));
    r.register("led", lcp(|p, c| Ok(Rc::new(led_config(p, c)?))));
}

fn words(name: &str) -> Vec<&str> {
    name.split(crate::py::isspace).filter(|s| !s.is_empty()).collect()
}

// output_pin.GCodeRequestQueue.__init__
pub fn gcode_request_queue(p: &mut Printer, config: &ConfigWrapper) -> Result<()> {
    p.load_object(config, "motion_queuing")?;
    let h: Handler = Rc::new(|p: &mut Printer, _| {
        p.lookup_object("toolhead")?;
        Ok(None)
    });
    p.register_event_handler("klippy:connect", h);
    Ok(())
}

/// output_pin.PrinterTemplateEvaluator
pub struct PrinterTemplateEvaluator;

/// output_pin.lookup_template_eval(config)
pub fn lookup_template_eval(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    if let Some(te) = p.lookup_object_opt("template_evaluator") {
        return Ok(te);
    }
    // PrinterTemplateEvaluator.__init__
    lookup_display_templates(p, config)?;
    p.load_object(config, "gcode_macro")?;
    let te: Object = Rc::new(PrinterTemplateEvaluator);
    p.add_object("template_evaluator", te.clone())?;
    Ok(te)
}

/// fan.Fan
pub struct Fan {
    pub max_power: f64,
    pub kick_start_time: f64,
    pub off_below: f64,
    pub cycle_time: f64,
    pub hardware_pwm: bool,
    pub shutdown_speed: f64,
    /// max(0., min(max_power, shutdown_speed)): setup_start_value's
    pub shutdown_power: f64,
    pub pin: String,
    /// setup_pin('pwm', pin) (an McuPin for an MCU's pin)
    pub mcu_fan: Object,
    pub enable_pin: Option<String>,
    /// setup_pin('digital_out', enable_pin)
    pub mcu_enable: Option<Object>,
    pub tachometer_pin: Option<String>,
    pub tachometer_ppr: i64,
    pub tachometer_poll_interval: f64,
}

impl std::fmt::Debug for Fan {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Fan({} max_power={} enable_pin={:?} tachometer_pin={:?})", self.pin, self.max_power, self.enable_pin, self.tachometer_pin)
    }
}

// fan.Fan.__init__
pub fn fan_new(p: &mut Printer, config: &ConfigWrapper, default_shutdown_speed: f64) -> Result<Fan> {
    let max_power = config.getfloat("max_power").d(1.).above(0.).maxval(1.).f()?;
    let kick_start_time = config.getfloat("kick_start_time").d(0.1).minval(0.).f()?;
    let off_below = config.getfloat("off_below").d(0.).minval(0.).maxval(1.).f()?;
    let cycle_time = config.getfloat("cycle_time").d(0.010).above(0.).f()?;
    let hardware_pwm = config.getboolean("hardware_pwm").d(false).b()?;
    let shutdown_speed = config.getfloat("shutdown_speed").d(default_shutdown_speed).minval(0.).maxval(1.).f()?;
    p.lookup_object("pins")?;
    let pin = config.get("pin").s()?;
    let mcu_fan = p.setup_pin("pwm", &pin)?;
    connect_checks::setup_max_duration(&mcu_fan, 0.);
    connect_checks::setup_cycle_time(&mcu_fan, cycle_time, hardware_pwm);
    // max(0., min(self.max_power, shutdown_speed))
    let m = if shutdown_speed < max_power { shutdown_speed } else { max_power };
    let shutdown_power = if m > 0. { m } else { 0. };
    connect_checks::setup_start_value(&mcu_fan, 0., shutdown_power);
    let enable_pin = config.get("enable_pin").none().os()?;
    let mut mcu_enable = None;
    if let Some(e) = &enable_pin {
        let en = p.setup_pin("digital_out", e)?;
        connect_checks::setup_max_duration(&en, 0.);
        mcu_enable = Some(en);
    }
    gcode_request_queue(p, config)?;
    // fan.FanTachometer.__init__
    let tachometer_pin = config.get("tachometer_pin").none().os()?;
    let (mut tachometer_ppr, mut tachometer_poll_interval) = (0, 0.);
    if let Some(t) = &tachometer_pin {
        tachometer_ppr = config.getint("tachometer_ppr").d(2).minval(1).i()? as i64;
        tachometer_poll_interval = config.getfloat("tachometer_poll_interval").d(0.0015).above(0.).f()?;
        // pulse_counter.MCU_counter.__init__
        let pp = p.lookup_pin(t, false, true, None)?;
        crate::pins::multi_pin_attr(&pp, "create_oid")?;
        connect_checks::register_config_callback(&*pp.chip, Callback::Cmd(format!("config_counter pin={}", pp.pin)));
    }
    Ok(Fan {
        max_power,
        kick_start_time,
        off_below,
        cycle_time,
        hardware_pwm,
        shutdown_speed,
        shutdown_power,
        pin,
        mcu_fan,
        enable_pin,
        mcu_enable,
        tachometer_pin,
        tachometer_ppr,
        tachometer_poll_interval,
    })
}

// fan.load_config (PrinterFan.__init__)
pub fn fan_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Fan> {
    let fan = fan_new(p, config, 0.)?;
    p.lookup_object("gcode")?;
    p.register_command("M106")?;
    p.register_command("M107")?;
    Ok(fan)
}

/// fan_generic.PrinterFanGeneric
#[derive(Debug)]
pub struct PrinterFanGeneric {
    pub fan: Fan,
    pub fan_name: String,
}

// fan_generic.PrinterFanGeneric.__init__
pub fn fan_generic_config(p: &mut Printer, config: &ConfigWrapper) -> Result<PrinterFanGeneric> {
    let fan = fan_new(p, config, 0.)?;
    let w = words(config.get_name());
    let fan_name = w.last().copied().unwrap_or("").to_string();
    lookup_template_eval(p, config)?;
    p.lookup_object("gcode")?;
    p.register_mux_command("SET_FAN_SPEED", "FAN", fan_name.as_str())?;
    Ok(PrinterFanGeneric { fan, fan_name })
}

/// heater_fan.PrinterHeaterFan
#[derive(Debug)]
pub struct PrinterHeaterFan {
    pub heater_names: Vec<String>,
    pub heater_temp: f64,
    pub fan: Fan,
    pub fan_speed: f64,
}

// heater_fan.PrinterHeaterFan.__init__
pub fn heater_fan_config(p: &mut Printer, config: &ConfigWrapper) -> Result<PrinterHeaterFan> {
    p.load_object(config, "heaters")?;
    let heaters = config.getlist("heater").d(crate::PyVal::Tuple(vec!["extruder".into()])).val()?;
    let heater_names: Vec<String> = heaters.items().unwrap_or(&[]).iter().map(|v| v.py_str()).collect();
    let heater_temp = config.getfloat("heater_temp").d(50.0).f()?;
    connect_checks::heater_fan_ready(p, heater_names.clone());
    let fan = fan_new(p, config, 1.)?;
    let fan_speed = config.getfloat("fan_speed").d(1.).minval(0.).maxval(1.).f()?;
    Ok(PrinterHeaterFan { heater_names, heater_temp, fan, fan_speed })
}

/// output_pin.PrinterOutputPin
pub struct PrinterOutputPin {
    pub is_pwm: bool,
    pub pin: String,
    /// setup_pin('pwm' or 'digital_out', pin)
    pub mcu_pin: Object,
    pub cycle_time: f64,
    pub hardware_pwm: bool,
    pub scale: f64,
    pub last_value: f64,
    pub shutdown_value: f64,
    /// config.get_name().split()[1]
    pub pin_name: String,
}

impl std::fmt::Debug for PrinterOutputPin {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "PrinterOutputPin({} pwm={} scale={} value={})", self.pin, self.is_pwm, self.scale, self.last_value)
    }
}

// output_pin.PrinterOutputPin.__init__
pub fn output_pin_config(p: &mut Printer, config: &ConfigWrapper) -> Result<PrinterOutputPin> {
    p.lookup_object("pins")?;
    let is_pwm = config.getboolean("pwm").d(false).b()?;
    let pin;
    let scale;
    let mcu_pin;
    let (mut cycle_time, mut hardware_pwm) = (0., false);
    if is_pwm {
        pin = config.get("pin").s()?;
        mcu_pin = p.setup_pin("pwm", &pin)?;
        cycle_time = config.getfloat("cycle_time").d(0.100).above(0.).maxval(MAX_NOMINAL_DURATION).f()?;
        hardware_pwm = config.getboolean("hardware_pwm").d(false).b()?;
        connect_checks::setup_cycle_time(&mcu_pin, cycle_time, hardware_pwm);
        scale = config.getfloat("scale").d(1.).above(0.).f()?;
    } else {
        pin = config.get("pin").s()?;
        mcu_pin = p.setup_pin("digital_out", &pin)?;
        scale = 1.;
    }
    connect_checks::setup_max_duration(&mcu_pin, 0.);
    let last_value = config.getfloat("value").d(0.).minval(0.).maxval(scale).f()? / scale;
    let shutdown_value = config.getfloat("shutdown_value").d(0.).minval(0.).maxval(scale).f()? / scale;
    connect_checks::setup_start_value(&mcu_pin, last_value, shutdown_value);
    gcode_request_queue(p, config)?;
    lookup_template_eval(p, config)?;
    let w = words(config.get_name());
    let pin_name = w.get(1).copied().unwrap_or("").to_string();
    p.lookup_object("gcode")?;
    p.register_mux_command("SET_PIN", "PIN", pin_name.as_str())?;
    Ok(PrinterOutputPin { is_pwm, pin, mcu_pin, cycle_time, hardware_pwm, scale, last_value, shutdown_value, pin_name })
}

/// led.LEDHelper's initial colour (and the mux name)
#[derive(Debug, Clone)]
pub struct LedColor {
    pub red: f64,
    pub green: f64,
    pub blue: f64,
    pub white: f64,
    /// config.get_name().split()[-1]
    pub name: String,
}

// led.LEDHelper.__init__ (used by every LED module)
pub fn led_helper(p: &mut Printer, config: &ConfigWrapper) -> Result<LedColor> {
    let red = config.getfloat("initial_RED").d(0.).minval(0.).maxval(1.).f()?;
    let green = config.getfloat("initial_GREEN").d(0.).minval(0.).maxval(1.).f()?;
    let blue = config.getfloat("initial_BLUE").d(0.).minval(0.).maxval(1.).f()?;
    let white = config.getfloat("initial_WHITE").d(0.).minval(0.).maxval(1.).f()?;
    lookup_template_eval(p, config)?;
    let w = words(config.get_name());
    let name = w.last().copied().unwrap_or("").to_string();
    p.lookup_object("gcode")?;
    p.register_mux_command("SET_LED", "LED", name.as_str())?;
    p.register_mux_command("SET_LED_TEMPLATE", "LED", name.as_str())?;
    Ok(LedColor { red, green, blue, white, name })
}

/// led.PrinterPWMLED
pub struct PrinterPWMLED {
    pub pins: Vec<(usize, String)>,
    /// (colour index, setup_pin('pwm', pin)) in pin order
    pub mcu_pins: Vec<(usize, Object)>,
    pub cycle_time: f64,
    pub hardware_pwm: bool,
    pub color: LedColor,
}

impl std::fmt::Debug for PrinterPWMLED {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "PrinterPWMLED({:?} {:?})", self.pins, self.color)
    }
}

// led.PrinterPWMLED.__init__
pub fn led_config(p: &mut Printer, config: &ConfigWrapper) -> Result<PrinterPWMLED> {
    p.lookup_object("pins")?;
    p.lookup_object("mcu")?;
    let cycle_time = config.getfloat("cycle_time").d(0.010).above(0.).maxval(MAX_NOMINAL_DURATION).f()?;
    let hardware_pwm = config.getboolean("hardware_pwm").d(false).b()?;
    let mut pins = Vec::new();
    let mut mcu_pins = Vec::new();
    for (i, name) in ["red", "green", "blue", "white"].iter().enumerate() {
        let Some(pin) = config.get(&format!("{name}_pin")).none().os()? else { continue };
        let mcu_pin = p.setup_pin("pwm", &pin)?;
        connect_checks::setup_max_duration(&mcu_pin, 0.);
        connect_checks::setup_cycle_time(&mcu_pin, cycle_time, hardware_pwm);
        pins.push((i, pin));
        mcu_pins.push((i, mcu_pin));
    }
    if pins.is_empty() {
        return Err(Error::config(format!("No LED pin definitions found in '{}'", config.get_name())));
    }
    let color = led_helper(p, config)?;
    let rgbw = [color.red, color.green, color.blue, color.white];
    for (idx, mcu_pin) in &mcu_pins {
        connect_checks::setup_start_value(mcu_pin, rgbw[*idx], 0.);
    }
    Ok(PrinterPWMLED { pins, mcu_pins, cycle_time, hardware_pwm, color })
}
