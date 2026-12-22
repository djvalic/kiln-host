//! The config errors klippy only finds when it connects: Printer._connect
//! after "klippy:mcu_identify". In batch mode (`-o` with `-d` dictionaries,
//! as tools/edge-oracle.sh runs klippy) each MCU's identify reserves the
//! dictionary's RESERVE_PINS_*, and its connect handler (the first
//! "klippy:connect" handlers: the MCUs are made before any section)
//! builds the config commands and sends them: soft-PWM and max_duration
//! checks, bus names (and the bus pins they reserve), reserved pins and
//! aliases, pin names the dictionary doesn't have. Then the modules'
//! connect handlers (resonance_tester's accelerometers, adc_filament_sensor's
//! ADC name) and the ready handlers (heater_fan's heaters).
//!
//! Only what the errors need is kept: per MCU the config commands that
//! carry pins, in klippy's order (add_config_cmd at config time first,
//! then each config callback's), not the commands themselves. Not checked:
//! protocol errors (commands the dictionary lacks), clock and move-queue
//! checks, a missing PWM_MAX or ADC_MAX constant.

use crate::error::{Error, ErrorKind, Result};
use crate::modules::core::{Mcu, McuPin};
use crate::pins::PinChip;
use crate::printer::{Handler, Object, Printer};
use kiln_proto::dict::MessageParser;
use serde_json::Value as Json;
use std::cell::RefCell;
use std::rc::Rc;

/// mcu.MAX_SCHEDULE_TICKS
const MAX_SCHEDULE_TICKS: i64 = (1 << 31) - 1;

/// What a pin object's setup_* calls set (mcu.py MCU_digital_out, MCU_pwm,
/// MCU_adc)
#[derive(Clone, Debug)]
pub struct PinSetup {
    pub max_duration: f64,
    pub cycle_time: f64,
    pub hardware_pwm: bool,
    /// digital_out: 0 or 1 (int in Python), pwm: 0.0..1.0
    pub start_value: f64,
    pub shutdown_value: f64,
    /// MCU_adc: setup_adc_sample's sample_count (0: no config command)
    pub sample_count: i64,
}

impl PinSetup {
    // MCU_digital_out.__init__ / MCU_pwm.__init__ / MCU_adc.__init__
    pub fn new(_pin_type: &str, invert: i64) -> PinSetup {
        PinSetup {
            max_duration: 2.,
            cycle_time: 0.100,
            hardware_pwm: false,
            start_value: invert as f64,
            shutdown_value: invert as f64,
            sample_count: 0,
        }
    }
}

/// A config callback (register_config_callback) as far as the checks go
pub enum Callback {
    /// MCU_endstop (and its MCU_trsync), MCU_digital_out, MCU_pwm, MCU_adc
    Pin(Rc<McuPin>),
    /// a callback whose config command has pins (config_stepper,
    /// config_tmcuart, config_counter): its text with the pin parameters
    Cmd(String),
    /// bus.MCU_SPI.build_config
    Spi { bus: Option<String>, sw_pins: Option<Vec<String>> },
    /// bus.MCU_I2C.build_config
    I2c { bus: Option<String>, sw_pins: Option<Vec<String>> },
    /// buttons.MCU_buttons.build_config: its pins (setup_buttons adds to
    /// them after the callback is registered), each a buttons_add
    Buttons(Rc<RefCell<Vec<String>>>),
    /// static_pwm_clock.PrinterClockOutputPin._build_config: (section
    /// name, frequency)
    StaticPwmClock(String, f64),
    /// batch hw2: a build_config that only checks (sx1509's pins)
    Check(Rc<dyn Fn() -> Result<()>>),
}

/// mcu.MCUConfigHelper's _config_cmds (those added at config time) and
/// _config_callbacks
#[derive(Default)]
pub struct McuConfig {
    pub config_cmds: Vec<String>,
    pub callbacks: Vec<Callback>,
}

impl McuConfig {
    /// MCUConfigHelper.add_config_cmd (config commands with pins only)
    pub fn add_config_cmd(&mut self, cmd: String) {
        self.config_cmds.push(cmd);
    }

    /// MCUConfigHelper.register_config_callback
    pub fn register_config_callback(&mut self, cb: Callback) {
        self.callbacks.push(cb);
    }
}

// ----------------------------------------------------------------------
// Calls from the module shapes
// ----------------------------------------------------------------------

fn mcu_pin(o: &Object) -> Option<&McuPin> {
    // batch hw2: adc_scaled's MCU_scaled_adc passes its setup_* calls on
    if let Some(s) = o.downcast_ref::<crate::modules::hw2::ScaledAdcPin>() {
        return s.mcu_pin();
    }
    o.downcast_ref::<McuPin>()
}

/// multi_pin.PrinterMultiPin's pins (its setup_* calls go to each)
fn multi(o: &Object) -> Option<Vec<Object>> {
    o.downcast_ref::<crate::modules::optional::MultiPin>().map(|m| m.mcu_pins())
}

/// mcu_pin.setup_max_duration(max_duration) (other chips' pins: ignored)
pub fn setup_max_duration(o: &Object, max_duration: f64) {
    if let Some(sx) = o.downcast_ref::<crate::modules::hw2::SxPin>() {
        return sx.setup_max_duration(max_duration);
    }
    if let Some(l) = multi(o) {
        return l.iter().for_each(|o| setup_max_duration(o, max_duration));
    }
    if let Some(pin) = mcu_pin(o) {
        pin.setup.borrow_mut().max_duration = max_duration;
    }
}

/// MCU_pwm.setup_cycle_time(cycle_time, hardware_pwm)
pub fn setup_cycle_time(o: &Object, cycle_time: f64, hardware_pwm: bool) {
    if let Some(sx) = o.downcast_ref::<crate::modules::hw2::SxPin>() {
        return sx.setup_cycle_time(cycle_time, hardware_pwm);
    }
    if let Some(l) = multi(o) {
        return l.iter().for_each(|o| setup_cycle_time(o, cycle_time, hardware_pwm));
    }
    if let Some(pin) = mcu_pin(o) {
        let mut s = pin.setup.borrow_mut();
        s.cycle_time = cycle_time;
        s.hardware_pwm = hardware_pwm;
    }
}

// Python max(0., min(1., v))
fn clamp01(v: f64) -> f64 {
    let m = if v < 1. { v } else { 1. };
    if m > 0. { m } else { 0. }
}

/// MCU_digital_out.setup_start_value / MCU_pwm.setup_start_value
pub fn setup_start_value(o: &Object, start_value: f64, shutdown_value: f64) {
    if let Some(sx) = o.downcast_ref::<crate::modules::hw2::SxPin>() {
        return sx.setup_start_value(start_value, shutdown_value);
    }
    if let Some(l) = multi(o) {
        return l.iter().for_each(|o| setup_start_value(o, start_value, shutdown_value));
    }
    let Some(pin) = mcu_pin(o) else { return };
    let mut s = pin.setup.borrow_mut();
    if pin.pin_type == "digital_out" {
        // (not not value) ^ invert
        s.start_value = ((start_value != 0.) as i64 ^ pin.invert) as f64;
        s.shutdown_value = ((shutdown_value != 0.) as i64 ^ pin.invert) as f64;
    } else {
        let (mut sv, mut sd) = (start_value, shutdown_value);
        if pin.invert != 0 {
            sv = 1. - sv;
            sd = 1. - sd;
        }
        s.start_value = clamp01(sv);
        s.shutdown_value = clamp01(sd);
    }
}

/// MCU_adc.setup_adc_sample (only the sample count matters here)
pub fn setup_adc_sample(o: &Object, sample_count: i64) {
    if let Some(pin) = mcu_pin(o) {
        pin.setup.borrow_mut().sample_count = sample_count;
    }
}

/// mcu.add_config_cmd(cmd) on the pin's chip, when it is an MCU
pub fn add_config_cmd(chip: &dyn PinChip, cmd: String) {
    if let Some(m) = chip.as_mcu() {
        m.cfg.borrow_mut().add_config_cmd(cmd);
    }
}

/// mcu_pin.get_mcu().register_config_callback(cb) (a multi_pin: its
/// first pin's MCU)
pub fn register_on_pin_mcu(p: &Printer, o: &Object, cb: Callback) {
    let name = match multi(o) {
        Some(l) => l.first().and_then(|o| mcu_pin(o)).map(|m| m.mcu.clone()),
        None => mcu_pin(o).map(|m| m.mcu.clone()),
    };
    if let Some(m) = name.and_then(|n| mcus(p).into_iter().find(|m| m.name == n)) {
        m.cfg.borrow_mut().register_config_callback(cb);
    }
}

/// mcu.register_config_callback(cb) on the pin's chip, when it is an MCU
pub fn register_config_callback(chip: &dyn PinChip, cb: Callback) {
    if let Some(m) = chip.as_mcu() {
        m.cfg.borrow_mut().register_config_callback(cb);
    }
}

/// query_adc.QueryADC: the ADC names (register_adc)
#[derive(Default)]
pub struct QueryAdc {
    pub adc: RefCell<Vec<String>>,
}

/// query_adc.register_adc(name, mcu_adc)
pub fn register_adc(query_adc: &Object, name: &str) {
    if let Some(q) = query_adc.downcast_ref::<QueryAdc>() {
        let mut v = q.adc.borrow_mut();
        if !v.iter().any(|n| n == name) {
            v.push(name.to_string());
        }
    }
}

// adc_filament_sensor.py AdcFilamentSensor._handle_connect
pub fn adc_filament_sensor_connect(p: &mut Printer, adc_name: String) {
    let h: Handler = Rc::new(move |p: &mut Printer, _| {
        let qa = p.lookup_object_opt("query_adc");
        let known = qa.as_ref().and_then(|o| o.downcast_ref::<QueryAdc>()).is_some_and(|q| q.adc.borrow().contains(&adc_name));
        if !known {
            return Err(Error::config(format!("adc_filament_sensor: no ADC named '{adc_name}' (see QUERY_ADC)")));
        }
        Ok(None)
    });
    p.register_event_handler("klippy:connect", h);
}

// resonance_tester.py ResonanceTester.connect
pub fn resonance_tester_connect(p: &mut Printer, accel_chip_names: Vec<(String, String)>) {
    let h: Handler = Rc::new(move |p: &mut Printer, _| {
        for (_axis, chip_name) in &accel_chip_names {
            if chip_name.is_empty() {
                continue;
            }
            let chip = p.lookup_object(chip_name)?;
            // hasattr(chip, 'start_internal_client'): the accelerometers
            // kiln-config has (lis2dw, batch hw: adxl345) and the
            // runtime's own (stage 7 V)
            if chip.downcast_ref::<crate::modules::probe::Lis2dw>().is_none()
                && chip.downcast_ref::<crate::modules::hw::Adxl345>().is_none()
                && chip.downcast_ref::<crate::modules::probe::OtherAccelerometer>().is_none()
            {
                return Err(Error::config(format!("'{chip_name}' is not an accelerometer")));
            }
        }
        Ok(None)
    });
    p.register_event_handler("klippy:connect", h);
}

// pcb_fan_watch.py PCBFanWatch.handle_connect: its lookups in order (the
// fan, stepper_enable, heaters, heater, hot_heater, then sensor when set)
pub fn pcb_fan_watch_connect(p: &mut Printer, fan: String, heaters: Vec<String>, hot: Vec<String>, sensor: Option<String>) {
    let h: Handler = Rc::new(move |p: &mut Printer, _| {
        p.lookup_object(&format!("fan_generic {fan}"))?;
        p.lookup_object("stepper_enable")?;
        p.lookup_object("heaters")?;
        for n in heaters.iter().chain(&hot) {
            crate::modules::heaters::lookup_heater(p, n)?;
        }
        if let Some(s) = sensor.as_deref().filter(|s| !s.is_empty()) {
            p.lookup_object(s)?;
        }
        Ok(None)
    });
    p.register_event_handler("klippy:connect", h);
}

// heater_fan.py PrinterHeaterFan.handle_ready (a ready handler)
pub fn heater_fan_ready(p: &mut Printer, heater_names: Vec<String>) {
    let h: Handler = Rc::new(move |p: &mut Printer, _| {
        p.lookup_object("heaters")?;
        for n in &heater_names {
            crate::modules::heaters::lookup_heater(p, n)?;
        }
        Ok(None)
    });
    p.register_event_handler("klippy:ready", h);
}

// ----------------------------------------------------------------------
// The connect phase
// ----------------------------------------------------------------------

/// The MCUs in klippy's order: [mcu], then the [mcu NAME] sections
fn mcus(p: &Printer) -> Vec<Rc<Mcu>> {
    p.lookup_objects(Some("mcu")).into_iter().filter_map(|(_, o)| o.downcast::<Mcu>().ok()).collect()
}

/// Printer._connect from the MCUs' identify to the ready handlers. Runs
/// after "klippy:mcu_identify" has been sent (no module ported here
/// handles it) and before the modules' "klippy:connect" handlers.
pub fn connect(p: &mut Printer) -> Result<()> {
    let mcus = mcus(p);
    if p.start_args.contains_key("debugoutput") {
        let mut dicts = Vec::new();
        for m in &mcus {
            dicts.push(mcu_identify(p, m)?);
        }
        for (m, d) in mcus.iter().zip(&dicts) {
            mcu_connect(p, m, d)?;
        }
    }
    // klippy: the "klippy:ready" handlers once every connect handler ran
    // (a last connect handler here); their errors shut klippy down
    let h: Handler = Rc::new(|p: &mut Printer, _| {
        p.send_event("klippy:ready", &[]).map_err(|e| Error { kind: ErrorKind::Ready, msg: e.msg })?;
        Ok(None)
    });
    p.register_event_handler("klippy:connect", h);
    Ok(())
}

/// Live mode (the dictionaries come from the boards' identify):
/// MCUConfigHelper._mcu_identify's pin reservations for MCU `name`
pub fn live_identify(p: &mut Printer, name: &str, dict: &MessageParser) -> Result<()> {
    let pins = p.pins()?;
    let mut pins = pins.borrow_mut();
    let resolver = pins.get_pin_resolver(name)?;
    for (cname, value) in &dict.config {
        if let Some(rname) = cname.strip_prefix("RESERVE_PINS_") {
            for pin in const_str(value).split(',') {
                resolver.reserve_pin(&p.shared, pin, rname)?;
            }
        }
    }
    Ok(())
}

/// Live mode: MCUConfigHelper._connect's config checks of MCU `name`
/// (its _finalize_config), with the identified dictionary
pub fn live_connect(p: &mut Printer, name: &str, dict: &MessageParser) -> Result<()> {
    let Some(m) = mcus(p).into_iter().find(|m| m.name == name) else {
        return Ok(());
    };
    mcu_connect(p, &m, dict)
}

// Python str() of a dictionary constant
fn const_str(v: &Json) -> String {
    match v {
        Json::String(s) => s.clone(),
        other => other.to_string(),
    }
}

// MCUConnectHelper._attach_file (the data dictionary) and
// MCUConfigHelper._mcu_identify (reserved pins)
fn mcu_identify(p: &mut Printer, m: &Mcu) -> Result<MessageParser> {
    let key = if m.name == "mcu" { "dictionary".to_string() } else { format!("dictionary_{}", m.name) };
    let Some(fname) = p.start_args.get(&key).cloned() else {
        return Err(Error::internal("TypeError", "expected str, bytes or os.PathLike object, not NoneType"));
    };
    let data = std::fs::read(&fname).map_err(|e| {
        let errno = e.raw_os_error().unwrap_or(0);
        let text = match e.kind() {
            std::io::ErrorKind::NotFound => "No such file or directory".to_string(),
            std::io::ErrorKind::PermissionDenied => "Permission denied".to_string(),
            _ => e.to_string(),
        };
        Error::internal("OSError", format!("[Errno {errno}] {text}: {}", crate::py::repr_str(&fname)))
    })?;
    let dict = MessageParser::from_dict(&data).map_err(|e| Error::internal("error", e.0))?;
    let pins = p.pins()?;
    let mut pins = pins.borrow_mut();
    let resolver = pins.get_pin_resolver(&m.name)?;
    for (cname, value) in &dict.config {
        if let Some(name) = cname.strip_prefix("RESERVE_PINS_") {
            for pin in const_str(value).split(',') {
                resolver.reserve_pin(&p.shared, pin, name)?;
            }
        }
    }
    Ok(dict)
}

/// bus.resolve_bus_name without the pin reservation: the bus name (the
/// dictionary's enumeration, or the option as given, "0" without one).
/// Also kiln-host's bus.MCU_SPI build_config.
pub fn bus_name(mcu_name: &str, dict: &MessageParser, param: &str, bus: Option<&str>) -> Result<String> {
    let Some(enums) = dict.enumeration(param).or_else(|| dict.enumeration("bus")) else {
        return Ok(bus.unwrap_or("0").to_string());
    };
    let bus = match bus {
        Some(b) => b.to_string(),
        None => match enums.reverse.get(&0) {
            Some(b) => b.clone(),
            None => return Err(Error::pins(format!("Must specify {param} on mcu '{mcu_name}'"))),
        },
    };
    if !enums.enums.contains_key(&bus) {
        return Err(Error::pins(format!("Unknown {param} '{bus}'")));
    }
    Ok(bus)
}

// bus.resolve_bus_name
fn resolve_bus_name(p: &Printer, m: &Mcu, dict: &MessageParser, param: &str, bus: Option<&str>) -> Result<String> {
    if dict.enumeration(param).or_else(|| dict.enumeration("bus")).is_none() {
        return Ok(bus.unwrap_or("0").to_string());
    }
    let bus = bus_name(&m.name, dict, param, bus)?;
    if let Some(v) = dict.config.get(&format!("BUS_PINS_{bus}")) {
        let pins = p.pins()?;
        let mut pins = pins.borrow_mut();
        let resolver = pins.get_pin_resolver(&m.name)?;
        for pin in const_str(v).split(',') {
            resolver.reserve_pin(&p.shared, pin, &bus)?;
        }
    }
    Ok(bus)
}

// MCUConfigHelper.seconds_to_clock: int(time * mcu_freq)
fn seconds_to_clock(t: f64, freq: f64) -> i64 {
    (t * freq) as i64
}

// The build_config of MCU_endstop, MCU_digital_out, MCU_pwm, MCU_adc:
// its errors and the config command with its pin
fn pin_build_config(pin: &McuPin, dict: &MessageParser, freq: f64) -> Result<Option<String>> {
    let s = pin.setup.borrow().clone();
    let max_duration_check = || {
        if s.max_duration != 0. && s.start_value != s.shutdown_value {
            return Err(Error::pins("Pin with max duration must have start value equal to shutdown value"));
        }
        Ok(())
    };
    match pin.pin_type.as_str() {
        "endstop" => Ok(Some(format!("config_endstop pin={} pull_up={}", pin.pin, pin.pullup))),
        "digital_out" => {
            max_duration_check()?;
            if seconds_to_clock(s.max_duration, freq) > MAX_SCHEDULE_TICKS {
                return Err(Error::pins("Digital pin max duration too large"));
            }
            Ok(Some(format!("config_digital_out pin={}", pin.pin)))
        }
        "pwm" => {
            max_duration_check()?;
            let cycle_ticks = seconds_to_clock(s.cycle_time, freq);
            if seconds_to_clock(s.max_duration, freq) > MAX_SCHEDULE_TICKS {
                return Err(Error::pins("PWM pin max duration too large"));
            }
            if s.hardware_pwm {
                return Ok(Some(format!("config_pwm_out pin={}", pin.pin)));
            }
            if s.shutdown_value != 0. && s.shutdown_value != 1. {
                return Err(Error::pins("shutdown value must be 0.0 or 1.0 on soft pwm"));
            }
            if cycle_ticks > MAX_SCHEDULE_TICKS {
                return Err(Error::pins("PWM pin cycle time too large"));
            }
            Ok(Some(format!("config_digital_out pin={}", pin.pin)))
        }
        // pwm_tool.MCU_queued_pwm._build_config (config_error texts)
        "pwm_tool" => {
            if s.max_duration != 0. && s.start_value != s.shutdown_value {
                return Err(Error::config("Pin with max duration must have start value equal to shutdown value"));
            }
            if seconds_to_clock(s.cycle_time, freq) > MAX_SCHEDULE_TICKS {
                return Err(Error::config("PWM pin cycle time too large"));
            }
            if seconds_to_clock(s.max_duration, freq) > MAX_SCHEDULE_TICKS {
                return Err(Error::config("PWM pin max duration too large"));
            }
            if s.hardware_pwm {
                return Ok(Some(format!("config_pwm_out pin={}", pin.pin)));
            }
            if s.shutdown_value != 0. && s.shutdown_value != 1. {
                return Err(Error::config("shutdown value must be 0.0 or 1.0 on soft pwm"));
            }
            Ok(Some(format!("config_digital_out pin={}", pin.pin)))
        }
        // pwm_cycle_time.MCU_pwm_cycle._build_config (config_error texts)
        "pwm_cycle" => {
            if s.shutdown_value != 0. && s.shutdown_value != 1. {
                return Err(Error::config("shutdown value must be 0.0 or 1.0 on soft pwm"));
            }
            if seconds_to_clock(s.cycle_time, freq) > MAX_SCHEDULE_TICKS {
                return Err(Error::config("PWM pin cycle time too large"));
            }
            Ok(Some(format!("config_digital_out pin={}", pin.pin)))
        }
        "adc" => {
            if s.sample_count == 0 {
                return Ok(None);
            }
            let adc_max = dict.get_constant_float("ADC_MAX").unwrap_or(4095.);
            if s.sample_count as f64 * adc_max >= 65536. {
                return Err(Error::config(format!("ADC sample_count={} too large for MCU", s.sample_count)));
            }
            Ok(Some(format!("config_analog_in pin={}", pin.pin)))
        }
        _ => Ok(None),
    }
}

// static_pwm_clock.PrinterClockOutputPin._build_config
fn static_pwm_clock_check(p: &Printer, name: &str, frequency: f64, freq: f64) -> Result<()> {
    let mcu_freq = seconds_to_clock(1.0, freq);
    let cycle_ticks = kiln_motion::py::floordiv(mcu_freq as f64, frequency) as i64;
    // validate frequency
    let mcu_freq_rev = (cycle_ticks as f64 * frequency) as i64;
    if mcu_freq_rev != mcu_freq {
        let msg = format!(
            "\n            # Frequency output must be without remainder, {mcu_freq} != {mcu_freq_rev}\n            [{name}]\n            frequency = {}\n            ",
            kiln_motion::py::fmt_f(frequency, 6)
        );
        return Err(Error::config(msg));
    }
    let value = (0.5 * cycle_ticks as f64) as i64;
    let ratio = value as f64 / cycle_ticks as f64;
    if ratio < 0.4 {
        p.shared.log_warning(&format!("[{name}] pulse width < 40%"));
    }
    if ratio > 0.6 {
        p.shared.log_warning(&format!("[{name}] pulse width > 60%"));
    }
    Ok(())
}

// MCUConfigHelper._connect in batch mode: _finalize_config (the config
// callbacks, pin names resolved) and _send_cfg_init_commands (a pin the
// dictionary doesn't have)
fn mcu_connect(p: &mut Printer, m: &Mcu, dict: &MessageParser) -> Result<()> {
    let freq = dict.get_constant_float("CLOCK_FREQ").unwrap_or(0.);
    let mut cmds: Vec<String> = m.cfg.borrow().config_cmds.clone();
    let callbacks = std::mem::take(&mut m.cfg.borrow_mut().callbacks);
    for cb in &callbacks {
        match cb {
            Callback::Pin(pin) => cmds.extend(pin_build_config(pin, dict, freq)?),
            Callback::Cmd(c) => cmds.push(c.clone()),
            Callback::StaticPwmClock(name, frequency) => static_pwm_clock_check(p, name, *frequency, freq)?,
            Callback::Check(f) => f()?,
            Callback::Buttons(pins) => cmds.extend(pins.borrow().iter().map(|pin| format!("buttons_add pin={pin}"))),
            Callback::Spi { bus, sw_pins } => match sw_pins {
                None => {
                    let b = resolve_bus_name(p, m, dict, "spi_bus", bus.as_deref())?;
                    cmds.push(format!("spi_set_bus spi_bus={b}"));
                }
                Some(sw) => cmds.push(format!("spi_set_sw_bus miso_pin={} mosi_pin={} sclk_pin={}", sw[0], sw[1], sw[2])),
            },
            Callback::I2c { bus, sw_pins } => match sw_pins {
                None => {
                    let b = resolve_bus_name(p, m, dict, "i2c_bus", bus.as_deref())?;
                    cmds.push(format!("i2c_set_bus i2c_bus={b}"));
                }
                Some(sw) => cmds.push(format!("i2c_set_sw_bus scl_pin={} sda_pin={}", sw[0], sw[1])),
            },
        }
    }
    m.cfg.borrow_mut().callbacks = callbacks;
    // pin names resolved (aliases, reserved pins)
    let resolved = {
        let pins = p.pins()?;
        let mut pins = pins.borrow_mut();
        let resolver = pins.get_pin_resolver(&m.name)?;
        let mut out = Vec::new();
        for c in &cmds {
            out.push(resolver.update_command(c)?);
        }
        out
    };
    // sent: the "pin" enumeration (a parameter named pin or *_pin)
    let Some(pin_enum) = dict.enumeration("pin") else { return Ok(()) };
    for c in &resolved {
        for arg in c.split(' ').skip(1) {
            let Some((name, value)) = arg.split_once('=') else { continue };
            if (name == "pin" || name.ends_with("_pin")) && !pin_enum.enums.contains_key(value) {
                return Err(Error::config(format!("Pin '{value}' is not a valid pin name on mcu '{}'", m.name)));
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn start_values() {
        assert_eq!(clamp01(1.5), 1.);
        assert_eq!(clamp01(-0.5), 0.);
        assert_eq!(clamp01(0.25), 0.25);
    }
}
