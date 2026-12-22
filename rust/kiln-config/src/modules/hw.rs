//! Config shapes of the add-on hardware an AD5X owner can fit without a
//! new mainboard (batch hw, docs/bleeding-edge.md "Batch hw"): filament
//! sensors on a free pin or a toolboard, LED chains (neopixel, dotstar),
//! I2C and 1-wire temperature sensors, the ADXL345 accelerometer, servos.
//! kiln-host adds their runtime
//! (kiln-host/src/extras/hw_*.rs).

use std::rc::Rc;

use kiln_motion::py::{max2, min2};

use crate::configfile::ConfigWrapper;
use crate::connect_checks::{self, Callback};
use crate::error::{Error, Result};
use crate::modules::heaters_fan::{led_helper, LedColor};
use crate::modules::kiln::{runout_helper, RunoutHelper};
use crate::modules::lcp;
use crate::modules::heaters::{Convert, Sensor};
use crate::modules::optional::{register_buttons, PrinterButtons};
use crate::modules::probe::{accel_command_helper, mcu_i2c_from_config, mcu_spi_from_config, read_axes_map, BusConfig};
use crate::printer::{Printer, Registry};

#[optimize(size)]
pub fn register(r: &mut Registry) {
    r.register("filament_switch_sensor", lcp(|p, c| Ok(Rc::new(filament_switch_sensor_config(p, c)?))));
    r.register("filament_motion_sensor", lcp(|p, c| Ok(Rc::new(filament_motion_sensor_config(p, c)?))));
    r.register("neopixel", lcp(|p, c| Ok(Rc::new(neopixel_config(p, c)?))));
    r.register("dotstar", lcp(|p, c| Ok(Rc::new(dotstar_config(p, c)?))));
    r.register("pca9533", lcp(|p, c| Ok(Rc::new(pca_led_config(p, c, false)?))));
    r.register("pca9632", lcp(|p, c| Ok(Rc::new(pca_led_config(p, c, true)?))));
    let adxl: crate::printer::LoadFn = |p, c| Ok(Rc::new(adxl345_config(p, c)?));
    r.register("adxl345", crate::printer::Module { load_config: Some(adxl), load_config_prefix: Some(adxl) });
    r.register("servo", lcp(|p, c| Ok(Rc::new(servo_config(p, c)?))));
    r.register("static_pwm_clock", lcp(|p, c| Ok(Rc::new(static_pwm_clock_config(p, c)?))));
    r.register("tsl1401cl_filament_width_sensor", crate::modules::lc(|p, c| Ok(Rc::new(width_sensor_config(p, c, false)?))));
    r.register("hall_filament_width_sensor", crate::modules::lc(|p, c| Ok(Rc::new(width_sensor_config(p, c, true)?))));
}

/// An MCU object's chip: the "no attribute" error klippy raises when a
/// pin's chip is not an MCU (a multi_pin or a virtual chip)
#[optimize(size)]
fn need_mcu(pp: &crate::pins::PinParams, attr: &str) -> Result<()> {
    if pp.chip.as_mcu().is_some() {
        return Ok(());
    }
    let class = if pp.chip_name == "multi_pin" { "PrinterMultiPin" } else { "object" };
    Err(Error::internal("AttributeError", format!("'{class}' object has no attribute '{attr}'")))
}

/// The next button callback index (PrinterButtons' counter, shared with
/// gcode_button)
#[optimize(size)]
fn next_button_callback(pb: &PrinterButtons) -> usize {
    let i = pb.gcode_buttons.get();
    pb.gcode_buttons.set(i + 1);
    i
}

/// filament_switch_sensor.SwitchSensor
pub struct SwitchSensor {
    pub switch_pin: String,
    /// DebounceButton's debounce_delay
    pub debounce_delay: f64,
    /// the button callback's index (PrinterButtons)
    pub callback: usize,
    pub runout_helper: RunoutHelper,
}

// filament_switch_sensor.SwitchSensor.__init__
#[optimize(size)]
pub fn filament_switch_sensor_config(p: &mut Printer, config: &ConfigWrapper) -> Result<SwitchSensor> {
    let pbo = p.load_object(config, "buttons")?;
    let pb = pbo.downcast_ref::<PrinterButtons>().expect("buttons object");
    let switch_pin = config.get("switch_pin").s()?;
    // buttons.register_debounce_button: DebounceButton(config, ...), then
    // register_buttons([pin], ...)
    let debounce_delay = config.getfloat("debounce_delay").d(0.).minval(0.).f()?;
    let callback = next_button_callback(pb);
    register_buttons(p, pb, &switch_pin, callback)?;
    let runout_helper = runout_helper(p, config)?;
    Ok(SwitchSensor { switch_pin, debounce_delay, callback, runout_helper })
}

/// filament_motion_sensor.EncoderSensor
pub struct EncoderSensor {
    pub switch_pin: String,
    pub extruder: String,
    pub detection_length: f64,
    pub callback: usize,
    pub runout_helper: RunoutHelper,
}

// filament_motion_sensor.EncoderSensor.__init__
#[optimize(size)]
pub fn filament_motion_sensor_config(p: &mut Printer, config: &ConfigWrapper) -> Result<EncoderSensor> {
    let switch_pin = config.get("switch_pin").s()?;
    let extruder = config.get("extruder").s()?;
    let detection_length = config.getfloat("detection_length").d(7.).above(0.).f()?;
    let pbo = p.load_object(config, "buttons")?;
    let pb = pbo.downcast_ref::<PrinterButtons>().expect("buttons object");
    let callback = next_button_callback(pb);
    register_buttons(p, pb, &switch_pin, callback)?;
    let runout_helper = runout_helper(p, config)?;
    Ok(EncoderSensor { switch_pin, extruder, detection_length, callback, runout_helper })
}

/// neopixel.MAX_MCU_SIZE
pub const NEOPIXEL_MAX_MCU_SIZE: usize = 500;

/// neopixel.PrinterNeoPixel
pub struct NeoPixel {
    pub mcu: String,
    pub pin: String,
    pub chain_count: usize,
    /// color_map: (color_data index, (led index, "RGBW" index))
    pub color_map: Vec<(usize, usize)>,
    pub color: LedColor,
}

// neopixel.PrinterNeoPixel.__init__
#[optimize(size)]
pub fn neopixel_config(p: &mut Printer, config: &ConfigWrapper) -> Result<NeoPixel> {
    // Configure neopixel
    p.lookup_object("pins")?;
    let pin_desc = config.get("pin").s()?;
    let pp = p.lookup_pin(&pin_desc, false, false, None)?;
    need_mcu(&pp, "create_oid")?;
    connect_checks::register_config_callback(&*pp.chip, Callback::Cmd(format!("config_neopixel pin={}", pp.pin)));
    // Build color map
    let chain_count = config.getint("chain_count").d(1).minval(1).i()? as usize;
    let co = config.getlist("color_order").d(crate::PyVal::List(vec!["GRB".into()])).val()?;
    let mut color_order: Vec<String> = match co {
        crate::PyVal::List(l) | crate::PyVal::Tuple(l) => l.into_iter().map(|v| v.as_str().unwrap_or("").to_string()).collect(),
        _ => Vec::new(),
    };
    if color_order.len() == 1 {
        color_order = vec![color_order[0].clone(); chain_count];
    }
    if color_order.len() != chain_count {
        return Err(Error::config("color_order does not match chain_count"));
    }
    let mut color_map = Vec::new();
    for (lidx, co) in color_order.iter().enumerate() {
        let mut sorted: Vec<char> = co.chars().collect();
        kiln_py::sort(&mut sorted);
        let sorted: String = sorted.into_iter().collect();
        if sorted != "BGR" && sorted != "BGRW" {
            return Err(Error::config(format!("Invalid color_order '{co}'")));
        }
        color_map.extend(co.chars().map(|c| (lidx, "RGBW".find(c).unwrap())));
    }
    if color_map.len() > NEOPIXEL_MAX_MCU_SIZE {
        return Err(Error::config("neopixel chain too long"));
    }
    // Initialize color data
    let color = led_helper(p, config)?;
    Ok(NeoPixel { mcu: pp.chip_name.clone(), pin: pp.pin.clone(), chain_count, color_map, color })
}

/// dotstar.PrinterDotstar
pub struct Dotstar {
    /// the software SPI bus (no CS pin, mode 0, 500 kHz)
    pub bus: crate::modules::probe::BusConfig,
    pub chain_count: usize,
    pub color: LedColor,
}

// dotstar.PrinterDotstar.__init__
#[optimize(size)]
pub fn dotstar_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Dotstar> {
    // Configure a software spi bus
    p.lookup_object("pins")?;
    let data_desc = config.get("data_pin").s()?;
    let data = p.lookup_pin(&data_desc, false, false, None)?;
    let clock_desc = config.get("clock_pin").s()?;
    let clock = p.lookup_pin(&clock_desc, false, false, None)?;
    if !std::ptr::addr_eq(Rc::as_ptr(&data.chip), Rc::as_ptr(&clock.chip)) {
        return Err(Error::config("Dotstar pins must be on same mcu"));
    }
    let sw_pins = vec![data.pin.clone(), data.pin.clone(), clock.pin.clone()];
    // bus.MCU_SPI(mcu, None, None, 0, 500000, sw_spi_pins)
    need_mcu(&data, "create_oid")?;
    connect_checks::add_config_cmd(&*data.chip, "config_spi_without_cs".to_string());
    connect_checks::register_config_callback(&*data.chip, Callback::Spi { bus: None, sw_pins: Some(sw_pins.clone()) });
    let bus = crate::modules::probe::BusConfig { chip_name: data.chip_name.clone(), pin: None, speed: 500000, bus: None, sw_pins: Some(sw_pins), addr: None };
    // Initialize color data
    let chain_count = config.getint("chain_count").d(1).minval(1).i()? as usize;
    let color = led_helper(p, config)?;
    Ok(Dotstar { bus, chain_count, color })
}

/// pca9533.PCA9533 / pca9632.PCA9632 (I2C LED drivers)
pub struct PcaLed {
    pub bus: crate::modules::probe::BusConfig,
    /// pca9632's color_map ("RGBW".index of each color_order letter)
    pub color_map: Vec<usize>,
    pub color: LedColor,
}

// pca9533.PCA9533.__init__ / pca9632.PCA9632.__init__ (is_9632)
#[optimize(size)]
pub fn pca_led_config(p: &mut Printer, config: &ConfigWrapper, is_9632: bool) -> Result<PcaLed> {
    let bus = crate::modules::probe::mcu_i2c_from_config(p, config, Some(98), 100000)?;
    let mut color_map = Vec::new();
    if is_9632 {
        let color_order = config.get("color_order").d("RGBW").s()?;
        let mut sorted: Vec<char> = color_order.chars().collect();
        kiln_py::sort(&mut sorted);
        if sorted.into_iter().collect::<String>() != "BGRW" {
            return Err(Error::config(format!("Invalid color_order '{color_order}'")));
        }
        color_map = color_order.chars().map(|c| "RGBW".find(c).unwrap()).collect();
    }
    let color = led_helper(p, config)?;
    Ok(PcaLed { bus, color_map, color })
}

// ----------------------------------------------------------------------
// The I2C and 1-wire temperature sensors (bme280.py, htu21d.py, sht3x.py,
// aht10.py, lm75.py, ds18b20.py)
// ----------------------------------------------------------------------

/// bme280.BME280's oversampling, filter and gas heater options
#[derive(Clone, Debug, Default)]
pub struct Bme {
    pub iir_filter: i64,
    pub os_temp: i64,
    pub os_hum: i64,
    pub os_pres: i64,
    pub gas_heat_temp: i64,
    pub gas_heat_duration: i64,
}

/// An I2C or 1-wire sensor's config, for Hooks::bus_sensor (kiln-host
/// makes the MCU objects, timers and handlers)
#[derive(Clone, Debug)]
pub struct BusSensor {
    /// the sensor class: HTU21D (also SI7013/20/21, SHT21), SHT3X,
    /// AHT1X (also AHT10), AHT2X, AHT3X, LM75, BME280, DS18B20
    pub class: &'static str,
    pub sensor_type: String,
    /// config.get_name().split()[-1]
    pub name: String,
    /// MCU_I2C_from_config's (None: DS18B20)
    pub bus: Option<BusConfig>,
    /// the report time (get_report_time_delta)
    pub report_time: f64,
    /// htu21d_hold_master, htu21d_resolution
    pub hold_master: bool,
    pub resolution: String,
    pub bme: Bme,
    /// DS18B20: serial_no, sensor_mcu
    pub serial_no: Vec<u8>,
    pub sensor_mcu: String,
}

/// htu21d.HTU21D_RESOLUTIONS' keys, in dict order
pub const HTU21D_RESOLUTIONS: &[&str] = &["TEMP14_HUM12", "TEMP13_HUM10", "TEMP12_HUM08", "TEMP11_HUM11"];

#[optimize(size)]
fn last_word(name: &str) -> String {
    name.split(crate::py::isspace).filter(|s| !s.is_empty()).last().unwrap_or("").to_string()
}

#[optimize(size)]
fn bus_sensor_new(class: &'static str, sensor_type: &str, config: &ConfigWrapper) -> BusSensor {
    BusSensor {
        class,
        sensor_type: sensor_type.to_string(),
        name: last_word(config.get_name()),
        bus: None,
        report_time: 0.,
        hold_master: false,
        resolution: String::new(),
        bme: Bme::default(),
        serial_no: Vec::new(),
        sensor_mcu: String::new(),
    }
}

#[optimize(size)]
fn bus_sensor_hook(p: &mut Printer, config: &ConfigWrapper, s: &BusSensor) -> Result<Option<crate::printer::Object>> {
    match super::heaters::hooks(p)? {
        Some(h) => (h.bus_sensor)(p, config, s),
        None => Ok(None),
    }
}

#[optimize(size)]
fn bus_sensor_done(config: &ConfigWrapper, s: BusSensor, runtime: Option<crate::printer::Object>) -> Sensor {
    Sensor {
        name: config.get_name().into(),
        sensor_type: s.sensor_type.clone(),
        sensor_pin: None,
        report_time_delta: s.report_time,
        convert: Convert::Bus(s),
        runtime,
    }
}

/// The sensor factory of an I2C sensor class (`kind` as registered:
/// HTU21D, SHT3X, AHT, LM75, BME280): the class's __init__
#[optimize(size)]
pub fn bus_sensor(p: &mut Printer, config: &ConfigWrapper, sensor_type: &str, kind: &'static str) -> Result<Sensor> {
    let class = match kind {
        "AHT" if sensor_type == "AHT2X" => "AHT2X",
        "AHT" if sensor_type == "AHT3X" => "AHT3X",
        "AHT" => "AHT1X",
        k => k,
    };
    let mut s = bus_sensor_new(class, sensor_type, config);
    let object;
    match class {
        // htu21d.HTU21D.__init__
        "HTU21D" => {
            s.bus = Some(mcu_i2c_from_config(p, config, Some(0x40), 100000)?);
            s.hold_master = config.getboolean("htu21d_hold_master").d(false).b()?;
            s.resolution = config.get("htu21d_resolution").d("TEMP12_HUM08").s()?;
            s.report_time = config.getint("htu21d_report_time").d(30).minval(5).i()? as f64;
            if !HTU21D_RESOLUTIONS.contains(&s.resolution.as_str()) {
                return Err(Error::config(format!("Invalid HTU21D Resolution. Valid are {}", HTU21D_RESOLUTIONS.join("|"))));
            }
            s.sensor_type = config.get("sensor_type").s()?;
            object = "htu21d";
        }
        // sht3x.SHT3X.__init__
        "SHT3X" => {
            s.bus = Some(mcu_i2c_from_config(p, config, Some(0x44), 100000)?);
            s.report_time = config.getint("sht3x_report_time").d(1).minval(1).i()? as f64;
            s.sensor_type = config.get("sensor_type").s()?;
            object = "sht3x";
        }
        // aht10.AHTBase.__init__
        "AHT1X" | "AHT2X" | "AHT3X" => {
            s.bus = Some(mcu_i2c_from_config(p, config, Some(0x38), 100000)?);
            s.report_time = config.getint("aht10_report_time").d(30).minval(5).i()? as f64;
            object = "aht10";
        }
        // lm75.LM75.__init__
        "LM75" => {
            s.bus = Some(mcu_i2c_from_config(p, config, Some(0x48), 100000)?);
            s.report_time = config.getfloat("lm75_report_time").d(0.8).minval(0.5).f()?;
            object = "lm75";
        }
        // bme280.BME280.__init__ (the BMxx80 log lines: the hook's)
        _ => {
            s.bus = Some(mcu_i2c_from_config(p, config, Some(0x76), 100000)?);
            s.bme.iir_filter = config.getint("bme280_iir_filter").d(1).i()?;
            s.bme.os_temp = config.getint("bme280_oversample_temp").d(2).i()?;
            s.bme.os_hum = config.getint("bme280_oversample_hum").d(2).i()?;
            s.bme.os_pres = config.getint("bme280_oversample_pressure").d(2).i()?;
            s.bme.gas_heat_temp = config.getint("bme280_gas_target_temp").d(320).i()?;
            s.bme.gas_heat_duration = config.getint("bme280_gas_heat_duration").d(150).i()?;
            // bme280.REPORT_TIME
            s.report_time = 0.8;
            object = "bme280";
        }
    }
    let runtime = bus_sensor_hook(p, config, &s)?;
    p.add_object(&format!("{object} {}", s.name), Rc::new(()))?;
    if runtime.is_none() && matches!(class, "HTU21D" | "SHT3X") && p.start_args.contains_key("debugoutput") {
        // kiln-config alone, batch mode: the connect handler's first read
        // answers None (MCU_I2C.i2c_transfer in fileoutput), and
        // `params['response']` raises (kiln-host's handler does the same)
        let h: crate::printer::Handler =
            Rc::new(|_, _| Err(Error::internal("TypeError", "'NoneType' object is not subscriptable")));
        p.register_event_handler("klippy:connect", h);
    }
    Ok(bus_sensor_done(config, s, runtime))
}

// ds18b20.DS18B20.__init__
#[optimize(size)]
pub fn ds18b20(p: &mut Printer, config: &ConfigWrapper) -> Result<Sensor> {
    let mut s = bus_sensor_new("DS18B20", "DS18B20", config);
    s.serial_no = config.get("serial_no").s()?.into_bytes();
    s.report_time = config.getfloat("ds18_report_time").d(3.0).minval(1.0).f()?;
    s.sensor_mcu = config.get("sensor_mcu").s()?;
    crate::modules::core::get_printer_mcu(p, &s.sensor_mcu)?;
    // create_oid, register_serial_response, register_config_callback
    let runtime = bus_sensor_hook(p, config, &s)?;
    Ok(bus_sensor_done(config, s, runtime))
}

/// adxl345.QUERY_RATES' keys
pub const ADXL345_QUERY_RATES: &[i64] = &[25, 50, 100, 200, 400, 800, 1600, 3200];

/// adxl345.ADXL345 (the config reads)
pub struct Adxl345 {
    pub name: String,
    /// (index, sign) per output axis
    pub axes_map: Vec<(usize, f64)>,
    pub data_rate: i64,
    pub bus: BusConfig,
}

// adxl345.ADXL345.__init__ (load_config and load_config_prefix)
#[optimize(size)]
pub fn adxl345_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Adxl345> {
    accel_command_helper(p, config)?;
    let axes_map = read_axes_map(config)?;
    let data_rate = config.getint("rate").d(3200).i()?;
    if !ADXL345_QUERY_RATES.contains(&data_rate) {
        return Err(Error::config(format!("Invalid rate parameter: {data_rate}")));
    }
    let bus = mcu_spi_from_config(p, config, "cs_pin", 5000000, None)?;
    let name = last_word(config.get_name());
    p.register_mux_endpoint("adxl345/dump_adxl345", "sensor", name.as_str())?;
    Ok(Adxl345 { name, axes_map, data_rate, bus })
}

/// servo.SERVO_SIGNAL_PERIOD
pub const SERVO_SIGNAL_PERIOD: f64 = 0.020;

/// servo.PrinterServo (the config reads)
pub struct Servo {
    pub mcu_pin: crate::printer::Object,
    pub min_width: f64,
    pub max_width: f64,
    pub max_angle: f64,
    pub angle_to_width: f64,
    pub width_to_value: f64,
    pub initial_pwm: f64,
    pub servo_name: String,
}

impl Servo {
    // PrinterServo._get_pwm_from_angle
    #[optimize(size)]
    pub fn pwm_from_angle(&self, angle: f64) -> f64 {
        let angle = max2(0., min2(self.max_angle, angle));
        let width = self.min_width + angle * self.angle_to_width;
        width * self.width_to_value
    }

    // PrinterServo._get_pwm_from_pulse_width
    #[optimize(size)]
    pub fn pwm_from_pulse_width(&self, width: f64) -> f64 {
        let mut width = width;
        if width != 0. {
            width = max2(self.min_width, min2(self.max_width, width));
        }
        width * self.width_to_value
    }
}

// servo.PrinterServo.__init__ (load_config_prefix)
#[optimize(size)]
pub fn servo_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Servo> {
    let min_width = config.getfloat("minimum_pulse_width").d(0.001).above(0.).below(SERVO_SIGNAL_PERIOD).f()?;
    let max_width = config.getfloat("maximum_pulse_width").d(0.002).above(min_width).below(SERVO_SIGNAL_PERIOD).f()?;
    let max_angle = config.getfloat("maximum_servo_angle").d(180.).f()?;
    if max_angle == 0. {
        return Err(Error::internal("ZeroDivisionError", "division by zero"));
    }
    let angle_to_width = (max_width - min_width) / max_angle;
    let width_to_value = 1. / SERVO_SIGNAL_PERIOD;
    let mut s = Servo {
        mcu_pin: Rc::new(()),
        min_width,
        max_width,
        max_angle,
        angle_to_width,
        width_to_value,
        initial_pwm: 0.,
        servo_name: String::new(),
    };
    let iangle = config.getfloat("initial_angle").none().minval(0.).maxval(360.).of()?;
    s.initial_pwm = match iangle {
        Some(a) => s.pwm_from_angle(a),
        None => {
            let iwidth = config.getfloat("initial_pulse_width").d(0.).minval(0.).maxval(max_width).f()?;
            s.pwm_from_pulse_width(iwidth)
        }
    };
    p.lookup_object("pins")?;
    let pin = config.get("pin").s()?;
    let mcu_pin = p.setup_pin("pwm", &pin)?;
    connect_checks::setup_max_duration(&mcu_pin, 0.);
    connect_checks::setup_cycle_time(&mcu_pin, SERVO_SIGNAL_PERIOD, false);
    connect_checks::setup_start_value(&mcu_pin, s.initial_pwm, 0.);
    crate::modules::heaters_fan::gcode_request_queue(p, config)?;
    // config.get_name().split()[1]
    let servo_name = config.get_name().split(crate::py::isspace).filter(|w| !w.is_empty()).nth(1).unwrap_or("").to_string();
    p.lookup_object("gcode")?;
    p.register_mux_command("SET_SERVO", "SERVO", servo_name.as_str())?;
    s.mcu_pin = mcu_pin;
    s.servo_name = servo_name;
    Ok(s)
}

/// static_pwm_clock.PrinterClockOutputPin (a fixed clock on a hardware
/// PWM pin)
pub struct StaticPwmClock {
    pub mcu_pin: crate::printer::Object,
    pub frequency: f64,
}

// static_pwm_clock.PrinterClockOutputPin.__init__
#[optimize(size)]
pub fn static_pwm_clock_config(p: &mut Printer, config: &ConfigWrapper) -> Result<StaticPwmClock> {
    let name = config.get_name().to_string();
    p.lookup_object("pins")?;
    let pin = config.get("pin").s()?;
    let mcu_pin = p.setup_pin("pwm", &pin)?;
    let frequency = config.getfloat("frequency").d(100i64).above(1. / 0.3).maxval(520000000i64).f()?;
    connect_checks::setup_cycle_time(&mcu_pin, 1. / frequency, true);
    connect_checks::setup_max_duration(&mcu_pin, 0.);
    connect_checks::setup_start_value(&mcu_pin, 0.5, 0.5);
    connect_checks::register_on_pin_mcu(p, &mcu_pin, Callback::StaticPwmClock(name, frequency));
    Ok(StaticPwmClock { mcu_pin, frequency })
}

/// tsl1401cl_filament_width_sensor.FilamentWidthSensor /
/// hall_filament_width_sensor.HallFilamentWidthSensor
pub struct WidthSensor {
    pub hall: bool,
    /// the ADC pin objects (adc1, adc2 for the hall sensor)
    pub adcs: Vec<crate::printer::Object>,
    pub dia1: f64,
    pub dia2: f64,
    pub rawdia1: i64,
    pub rawdia2: i64,
    pub measurement_interval: i64,
    pub nominal_filament_dia: f64,
    pub measurement_delay: f64,
    pub max_diameter: f64,
    pub min_diameter: f64,
    pub is_active: bool,
    pub runout_dia_min: f64,
    pub runout_dia_max: f64,
    pub is_log: bool,
    pub enable_flow_compensation: bool,
    pub use_current_dia_while_delay: bool,
    pub runout_helper: Option<RunoutHelper>,
}

/// tsl1401cl: ADC_REPORT_TIME, ADC_SAMPLE_TIME, ADC_SAMPLE_COUNT
pub const TSL_ADC: (f64, f64, i64) = (0.500, 0.001, 8);
/// hall_filament_width_sensor: the same
pub const HALL_ADC: (f64, f64, i64) = (0.500, 0.03, 15);

// FilamentWidthSensor.__init__ / HallFilamentWidthSensor.__init__
#[optimize(size)]
pub fn width_sensor_config(p: &mut Printer, config: &ConfigWrapper, hall: bool) -> Result<WidthSensor> {
    let mut s = WidthSensor {
        hall,
        adcs: Vec::new(),
        dia1: 0.,
        dia2: 0.,
        rawdia1: 0,
        rawdia2: 0,
        measurement_interval: 10,
        nominal_filament_dia: 0.,
        measurement_delay: 0.,
        max_diameter: 0.,
        min_diameter: 0.,
        is_active: true,
        runout_dia_min: 0.,
        runout_dia_max: 0.,
        is_log: false,
        enable_flow_compensation: true,
        use_current_dia_while_delay: false,
        runout_helper: None,
    };
    let pins: Vec<String>;
    if hall {
        pins = vec![config.get("adc1").s()?, config.get("adc2").s()?];
        s.dia1 = config.getfloat("Cal_dia1").d(1.5).f()?;
        s.dia2 = config.getfloat("Cal_dia2").d(2.0).f()?;
        s.rawdia1 = config.getint("Raw_dia1").d(9500).i()?;
        s.rawdia2 = config.getint("Raw_dia2").d(10500).i()?;
        s.measurement_interval = config.getint("measurement_interval").d(10).i()?;
        s.nominal_filament_dia = config.getfloat("default_nominal_filament_diameter").above(1i64).f()?;
        s.measurement_delay = config.getfloat("measurement_delay").above(0.).f()?;
        let diff = config.getfloat("max_difference").d(0.2).f()?;
        s.max_diameter = s.nominal_filament_dia + diff;
        s.min_diameter = s.nominal_filament_dia - diff;
        s.is_active = config.getboolean("enable").d(false).b()?;
        s.runout_dia_min = config.getfloat("min_diameter").d(1.0).f()?;
        s.runout_dia_max = config.getfloat("max_diameter").d(s.max_diameter).f()?;
        s.is_log = config.getboolean("logging").d(false).b()?;
        s.enable_flow_compensation = config.getboolean("enable_flow_compensation").d(true).b()?;
        s.use_current_dia_while_delay = config.getboolean("use_current_dia_while_delay").d(false).b()?;
        if s.rawdia1 == s.rawdia2 {
            return Err(Error::config("hall_filament_width_sensor: raw_dia1 and raw_dia2 must be different"));
        }
        if s.min_diameter <= 0. {
            return Err(Error::config("hall_filament_width_sensor: max_difference must be less than default_nominal_filament_diameter"));
        }
    } else {
        pins = vec![config.get("pin").s()?];
        s.nominal_filament_dia = config.getfloat("default_nominal_filament_diameter").above(1.0).f()?;
        s.measurement_delay = config.getfloat("measurement_delay").above(0.).f()?;
        let diff = config.getfloat("max_difference").above(0.).f()?;
        s.max_diameter = s.nominal_filament_dia + diff;
        s.min_diameter = s.nominal_filament_dia - diff;
    }
    // Start adc
    p.lookup_object("pins")?;
    let sample_count = if hall { HALL_ADC.2 } else { TSL_ADC.2 };
    for pin in &pins {
        let o = p.setup_pin("adc", pin)?;
        connect_checks::setup_adc_sample(&o, sample_count);
        s.adcs.push(o);
    }
    // Register commands
    p.lookup_object("gcode")?;
    let mut cmds = vec!["QUERY_FILAMENT_WIDTH", "RESET_FILAMENT_WIDTH_SENSOR", "DISABLE_FILAMENT_WIDTH_SENSOR", "ENABLE_FILAMENT_WIDTH_SENSOR"];
    if hall {
        cmds.extend(["QUERY_RAW_FILAMENT_WIDTH", "ENABLE_FILAMENT_WIDTH_LOG", "DISABLE_FILAMENT_WIDTH_LOG"]);
    }
    for c in cmds {
        p.register_command(c)?;
    }
    if hall {
        s.runout_helper = Some(runout_helper(p, config)?);
    }
    Ok(s)
}
