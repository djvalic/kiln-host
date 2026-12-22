//! Config shapes of heaters.py (PrinterHeaters, Heater, the sensor
//! factories), the temperature sensor modules (thermistor,
//! adc_temperature, temperature_sensor, temperature_mcu,
//! temperature_host, temperature_combined, ds18b20, query_adc and the
//! registration of bme280, htu21d, sht3x, aht10, lm75, spi_temperature),
//! verify_heater, heater_bed, pid_calibrate. Fans, output_pin and led are
//! in heaters_fan.rs.
//!
//! The sensors' calc_adc/setup math runs as in Python (its warnings and
//! its ZeroDivisionError / math domain errors). spi_temperature's
//! MAX6675, MAX31855, MAX31856 and MAX31865 are made here (bus.py's
//! MCU_SPI_from_config, stage 17); the I2C sensors (BME280, HTU21D,
//! SHT3X, AHT1X..3X, LM75) and DS18B20 are hw.rs's (batch hw).
//! heater_generic is setup_heater on its section (stage 17).

use super::heaters_tables::{RESISTANCE_SENSORS, VOLTAGE_SENSORS};
use crate::configfile::{Choices, ConfigWrapper};
use crate::error::{Error, Result};
use crate::printer::{Handler, Object, Printer, Registry};
use crate::py::PyVal;
use crate::pyconf::OrderedMap;
use crate::py::float_repr as repr;
use kiln_motion::py::fmt_f;
use std::cell::RefCell;
use std::rc::Rc;

pub const KELVIN_TO_CELSIUS: f64 = -273.15;

/// The sensor types of the I2C and 1-wire sensor modules (their factory
/// names; ported in batch hw, modules/hw.rs)
const BME280: &[&str] = &["BME280"];
const DS18B20: &[&str] = &["DS18B20"];
const HTU21D: &[&str] = &["SI7013", "SI7020", "SI7021", "SHT21", "HTU21D"];
const SHT3X: &[&str] = &["SHT3X"];
const AHT10: &[&str] = &["AHT10", "AHT1X", "AHT2X", "AHT3X"];
const LM75: &[&str] = &["LM75"];

/// `kiln-host --unported`'s sensor types: refused wherever they are used
/// (none since batch hw)
pub fn unported_sensor_types() -> Vec<&'static str> {
    Vec::new()
}

/// ... and those refused only as a heater's sensor (stage 12, decision 2;
/// none since batch hw: temperature_host and temperature_combined run)
pub const UNPORTED_HEATER_SENSOR_TYPES: &[&str] = &[];

pub fn register(r: &mut Registry) {
    use super::{lc, lcp};
    r.register("heaters", lc(heaters_load_config));
    r.register(
        "adc_temperature",
        crate::printer::Module { load_config: Some(adc_temperature_load_config), load_config_prefix: Some(adc_temperature_load_config_prefix) },
    );
    r.register("thermistor", lcp(thermistor_load_config_prefix));
    r.register("temperature_sensor", lcp(temperature_sensor_load_config_prefix));
    r.register("bme280", lc(|p, c| register_factories(p, c, BME280, Factory::Bus("BME280"), true)));
    r.register("ds18b20", lc(|p, c| register_factories(p, c, DS18B20, Factory::Ds18b20, true)));
    r.register("htu21d", lc(|p, c| register_factories(p, c, HTU21D, Factory::Bus("HTU21D"), false)));
    r.register("sht3x", lc(|p, c| register_factories(p, c, SHT3X, Factory::Bus("SHT3X"), false)));
    r.register("aht10", lc(aht10_load_config));
    r.register("lm75", lc(|p, c| register_factories(p, c, LM75, Factory::Bus("LM75"), true)));
    r.register("spi_temperature", lc(|p, c| {
        // spi_temperature.load_config: Sensors' items in dict order
        p.load_object(c, "heaters")?;
        for n in ["MAX6675", "MAX31855", "MAX31856", "MAX31865"] {
            add_sensor_factory(p, n, Factory::Spi(n))?;
        }
        Ok(Rc::new(()) as Object)
    }));
    r.register("heater_generic", lcp(heater_generic_load_config_prefix));
    r.register("temperature_host", lc(|p, c| register_factories(p, c, &["temperature_host"], Factory::Host, true)));
    r.register("temperature_mcu", lc(|p, c| register_factories(p, c, &["temperature_mcu"], Factory::Mcu, true)));
    r.register("temperature_combined", lc(|p, c| register_factories(p, c, &["temperature_combined"], Factory::Combined, true)));
    r.register("query_adc", lc(query_adc_load_config));
    r.register("verify_heater", lcp(verify_heater_load_config_prefix));
    r.register("heater_bed", lc(heater_bed_load_config));
    r.register("pid_calibrate", lc(pid_calibrate_load_config));
    super::heaters_fan::register(r);
}

// ----------------------------------------------------------------------
// Python float math with its exceptions
// ----------------------------------------------------------------------

fn zdiv(a: f64, b: f64) -> Result<f64> {
    if b == 0.0 {
        return Err(Error::internal("ZeroDivisionError", "division by zero"));
    }
    Ok(a / b)
}

// math.log
fn py_log(x: f64) -> Result<f64> {
    if x > 0.0 {
        return Ok(x.ln());
    }
    if x.is_nan() {
        return Ok(x);
    }
    Err(Error::internal("ValueError", format!("expected a positive input, got {}", repr(x))))
}

// math.sqrt
fn py_sqrt(x: f64) -> Result<f64> {
    if x < 0.0 {
        return Err(Error::internal("ValueError", format!("expected a nonnegative input, got {}", repr(x))));
    }
    Ok(x.sqrt())
}

unsafe extern "C" {
    fn pow(x: f64, y: f64) -> f64;
}

// x**y / math.pow for floats (libm pow, as CPython)
fn py_pow(x: f64, y: f64) -> Result<f64> {
    if x < 0.0 && y.is_finite() && y.fract() != 0.0 {
        return Err(Error::internal("ValueError", "math domain error"));
    }
    let r = unsafe { pow(x, std::hint::black_box(y)) };
    if r.is_infinite() && x.is_finite() && y.is_finite() {
        return Err(Error::internal("OverflowError", "math range error"));
    }
    Ok(r)
}

// math.exp
fn py_exp(x: f64) -> Result<f64> {
    let r = x.exp();
    if r.is_infinite() && x.is_finite() {
        return Err(Error::internal("OverflowError", "math range error"));
    }
    Ok(r)
}

// ----------------------------------------------------------------------
// Sensors
// ----------------------------------------------------------------------

/// A temperature sensor factory (heaters.add_sensor_factory)
#[derive(Clone, Debug)]
pub enum Factory {
    /// thermistor.PrinterThermistor with a CustomThermistor's params
    Thermistor(ThermistorParams),
    /// adc_temperature.LinearVoltage: (temperature, voltage)
    LinearVoltage(Vec<(f64, f64)>),
    /// adc_temperature.LinearResistance: (temperature, resistance)
    LinearResistance(Vec<(f64, f64)>),
    Ds18b20,
    Host,
    Mcu,
    Combined,
    /// an I2C sensor class (not ported)
    Bus(&'static str),
    /// spi_temperature's MAX6675, MAX31855, MAX31856, MAX31865
    Spi(&'static str),
}

#[derive(Clone, Debug)]
pub enum ThermistorParams {
    Beta { t1: f64, r1: f64, beta: f64 },
    Three { t1: f64, r1: f64, t2: f64, r2: f64, t3: f64, r3: f64 },
}

/// How a sensor converts: what setup_minmax needs (and calc_temp at
/// runtime: kiln-host)
#[derive(Clone, Debug)]
pub enum Convert {
    Thermistor { pullup: f64, inline_resistor: f64, c1: f64, c2: f64, c3: f64 },
    Linear(LinearInterpolate),
    LinearResistance { pullup: f64, li: LinearInterpolate },
    /// temperature_mcu: base and slope come at klippy:mcu_identify; the
    /// config's sensor_temperature1/adc1 (and 2) override them
    Mcu { temp1: Option<f64>, adc1: Option<f64>, temp2: Option<f64>, adc2: Option<f64> },
    /// temperature_host: the file it reads (sensor_path)
    Host { path: String },
    /// temperature_combined: sensor_list, maximum_deviation and the
    /// combination_method's name (min, max, mean)
    Combined { sensor_list: Vec<String>, max_deviation: f64, method: String },
    /// spi_temperature: the chip and its SPI bus
    Spi(SpiParams),
    /// the I2C and 1-wire sensors (batch hw, modules/hw.rs)
    Bus(super::hw::BusSensor),
    None,
}

/// spi_temperature.SensorBase and its chip class, as far as the config
/// goes (kiln-host makes the MCU objects through Hooks::spi_sensor)
#[derive(Clone, Debug)]
pub struct SpiParams {
    /// "MAX6675", "MAX31855", "MAX31856", "MAX31865" (thermocouple_type)
    pub chip: &'static str,
    /// MCU_SPI_from_config's spi_mode (0 for MAX6675/MAX31855, else 1)
    pub spi_mode: i64,
    pub bus: super::probe::BusConfig,
    /// the config_cmd sent at init (MAX31856's build_spi_init, MAX31865's
    /// config_reg: also sent again by handle_fault)
    pub config_cmd: Option<Vec<u8>>,
    /// MAX31865: adc_to_resist / rtd_nominal_r
    pub adc_to_resist_div_nominal: f64,
}

// Python int(x) of a float (truncation; its exceptions)
fn py_int(x: f64) -> Result<i64> {
    if x.is_nan() {
        return Err(Error::internal("ValueError", "cannot convert float NaN to integer"));
    }
    if x.is_infinite() {
        return Err(Error::internal("OverflowError", "cannot convert float infinity to integer"));
    }
    Ok(x.trunc() as i64)
}

/// spi_temperature's MAX31865_ADC_MAX, CVD_A, CVD_B
pub const MAX31865_ADC_MAX: i64 = 1 << 15;
pub const CVD_A: f64 = 3.9083e-3;
pub const CVD_B: f64 = -5.775e-7;

impl SpiParams {
    /// The chip's calc_adc(temp): an int, as Python
    pub fn calc_adc(&self, temp: f64) -> Result<i64> {
        // (scale, mult, max) of the thermocouple chips
        let tc = |mult: f64, max: i64, scale: u32| -> Result<i64> {
            // int((temp / MULT) + 0.5), clamped, shifted
            let adc = py_int((temp / mult) + 0.5)?;
            Ok(0.max(max.min(adc)) << scale)
        };
        match self.chip {
            // MAX31856.calc_adc
            "MAX31856" => tc(0.0078125, 0x3FFFF, 5),
            // MAX31855.calc_adc
            "MAX31855" => tc(0.25, 0x1FFF, 18),
            // MAX6675.calc_adc
            "MAX6675" => tc(0.25, 0x1FFF, 3),
            // MAX31865.calc_adc
            _ => {
                // min(temp, 1768.3): temp unless 1768.3 < temp (a NaN stays)
                let temp = if 1768.3 < temp { 1768.3 } else { temp };
                let r_div_nominal = 1. + CVD_A * temp + CVD_B * temp * temp;
                let adc = py_int(zdiv(r_div_nominal, self.adc_to_resist_div_nominal)? + 0.5)?;
                Ok(0.max((MAX31865_ADC_MAX - 1).min(adc)) << 1)
            }
        }
    }
}

/// A sensor object as heaters and temperature_sensor see it.
#[derive(Debug)]
pub struct Sensor {
    pub name: String,
    pub sensor_type: String,
    pub sensor_pin: Option<String>,
    pub report_time_delta: f64,
    pub convert: Convert,
    /// the runtime's ADC object (Hooks::setup_pin), if a host ports it
    pub runtime: Option<Object>,
}

impl Sensor {
    /// sensor.setup_minmax(min_temp, max_temp): the ADC range math
    pub fn setup_minmax(&self, min_temp: f64, max_temp: f64) -> Result<()> {
        for t in [min_temp, max_temp] {
            self.calc_adc(t)?;
        }
        Ok(())
    }

    pub fn calc_adc(&self, temp: f64) -> Result<f64> {
        match &self.convert {
            // thermistor.Thermistor.calc_adc
            Convert::Thermistor { pullup, inline_resistor, c1, c2, c3 } => {
                if temp <= KELVIN_TO_CELSIUS {
                    return Ok(1.0);
                }
                let inv_t = zdiv(1.0, temp - KELVIN_TO_CELSIUS)?;
                let ln_r = if *c3 != 0.0 {
                    let y = zdiv(c1 - inv_t, 2.0 * c3)?;
                    let x = py_sqrt(py_pow(zdiv(*c2, 3.0 * c3)?, 3.0)? + py_pow(y, 2.0)?)?;
                    py_pow(x - y, 1.0 / 3.0)? - py_pow(x + y, 1.0 / 3.0)?
                } else {
                    zdiv(inv_t - c1, *c2)?
                };
                let r = py_exp(ln_r)? + inline_resistor;
                zdiv(r, pullup + r)
            }
            Convert::Linear(li) => li.reverse_interpolate(temp),
            // adc_temperature.LinearResistance.calc_adc
            Convert::LinearResistance { pullup, li } => {
                let r = li.reverse_interpolate(temp)?;
                zdiv(r, pullup + r)
            }
            Convert::Spi(sp) => Ok(sp.calc_adc(temp)? as f64),
            Convert::None | Convert::Mcu { .. } | Convert::Host { .. } | Convert::Combined { .. } | Convert::Bus(_) => Ok(0.0),
        }
    }
}

/// adc_temperature.LinearInterpolate
#[derive(Clone, Debug)]
pub struct LinearInterpolate {
    pub keys: Vec<f64>,
    pub slopes: Vec<(f64, f64)>,
}

impl LinearInterpolate {
    // LinearInterpolate.__init__: Err is its ValueError text
    fn new(samples: &[(f64, f64)]) -> std::result::Result<Self, String> {
        let mut s = samples.to_vec();
        kiln_py::sort_by(&mut s, |a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        let (mut keys, mut slopes): (Vec<f64>, Vec<(f64, f64)>) = (Vec::new(), Vec::new());
        let mut last: Option<(f64, f64)> = None;
        for (key, value) in s {
            let Some((last_key, last_value)) = last else {
                last = Some((key, value));
                continue;
            };
            if key <= last_key {
                return Err("duplicate value".into());
            }
            let gain = (value - last_value) / (key - last_key);
            let offset = last_value - last_key * gain;
            if slopes.last() == Some(&(gain, offset)) {
                continue;
            }
            last = Some((key, value));
            keys.push(key);
            slopes.push((gain, offset));
        }
        if keys.is_empty() {
            return Err("need at least two samples".into());
        }
        keys.push(9999999999999.0);
        slopes.push(*slopes.last().unwrap());
        Ok(LinearInterpolate { keys, slopes })
    }

    // LinearInterpolate.reverse_interpolate
    fn reverse_interpolate(&self, value: f64) -> Result<f64> {
        let values: Vec<f64> = self.keys.iter().zip(&self.slopes).map(|(k, (g, o))| k * g + o).collect();
        let n = values.len();
        let valid: Vec<usize> = if values[0] < values[n - 2] {
            (0..n).filter(|&i| values[i] >= value).collect()
        } else {
            (0..n).filter(|&i| values[i] <= value).collect()
        };
        let idx = valid.into_iter().chain([n - 1]).min().unwrap();
        let (gain, offset) = self.slopes[idx];
        zdiv(value - offset, gain)
    }
}

// adc_temperature.PrinterADCtoTemperature.__init__ (with
// HelperTemperatureDiagnostics)
fn adc_to_temperature(p: &mut Printer, config: &ConfigWrapper, sensor_type: &str, convert: Convert) -> Result<Sensor> {
    let pin = config.get("sensor_pin").s()?;
    let mcu_adc = p.setup_pin("adc", &pin)?;
    let runtime = hook_setup_pin(p, "adc", &mcu_adc)?;
    // setup_minmax's setup_adc_sample (adc_temperature.SAMPLE_COUNT)
    crate::connect_checks::setup_adc_sample(&mcu_adc, 8);
    helper_temperature_diagnostics(p, config)?;
    Ok(Sensor { name: config.get_name().to_string(), sensor_type: sensor_type.into(), sensor_pin: Some(pin), report_time_delta: 0.300, convert, runtime })
}

// adc_temperature.HelperTemperatureDiagnostics.__init__
fn helper_temperature_diagnostics(p: &mut Printer, config: &ConfigWrapper) -> Result<()> {
    let qa = p.load_object(config, "query_adc")?;
    crate::connect_checks::register_adc(&qa, config.get_name());
    p.load_object(config, "error_mcu")?;
    Ok(())
}

// adc_temperature.LinearVoltage.__init__
fn linear_voltage(p: &mut Printer, config: &ConfigWrapper, params: &[(f64, f64)]) -> Result<Convert> {
    let adc_voltage = config.getfloat("adc_voltage").d(5.).above(0.).f()?;
    let voltage_offset = config.getfloat("voltage_offset").d(0.0).f()?;
    let mut samples = Vec::new();
    for &(temp, volt) in params {
        let adc = (volt - voltage_offset) / adc_voltage;
        if !(0.0..=1.0).contains(&adc) {
            p.shared.log_warning(&format!(
                "Ignoring adc sample {}/{} in heater {}",
                fmt_f(temp, 3),
                fmt_f(volt, 3),
                config.get_name()
            ));
            continue;
        }
        samples.push((adc, temp));
    }
    let li = LinearInterpolate::new(&samples)
        .map_err(|e| Error::config(format!("adc_temperature {e} in heater {}", config.get_name())))?;
    Ok(Convert::Linear(li))
}

// adc_temperature.LinearResistance.__init__
fn linear_resistance(config: &ConfigWrapper, samples: &[(f64, f64)]) -> Result<Convert> {
    let pullup = config.getfloat("pullup_resistor").d(4700.).above(0.).f()?;
    let s: Vec<(f64, f64)> = samples.iter().map(|&(t, r)| (r, t)).collect();
    let li = LinearInterpolate::new(&s)
        .map_err(|e| Error::config(format!("adc_temperature {e} in heater {}", config.get_name())))?;
    Ok(Convert::LinearResistance { pullup, li })
}

// thermistor.PrinterThermistor (Thermistor.setup_coefficients*)
fn printer_thermistor(p: &mut Printer, config: &ConfigWrapper, params: &ThermistorParams) -> Result<Convert> {
    let pullup = config.getfloat("pullup_resistor").d(4700.).above(0.).f()?;
    let inline_resistor = config.getfloat("inline_resistor").d(0.).minval(0.).f()?;
    // Thermistor.setup_coefficients_beta
    let beta_coeffs = |t1: f64, r1: f64, beta: f64| -> Result<(f64, f64, f64)> {
        let inv_t1 = zdiv(1.0, t1 - KELVIN_TO_CELSIUS)?;
        let ln_r1 = py_log(r1)?;
        let c2 = zdiv(1.0, beta)?;
        Ok((inv_t1 - c2 * ln_r1, c2, 0.0))
    };
    let (c1, c2, c3) = match *params {
        ThermistorParams::Beta { t1, r1, beta } => beta_coeffs(t1, r1, beta)?,
        // Thermistor.setup_coefficients
        ThermistorParams::Three { t1, r1, t2, r2, t3, r3 } => {
            let inv_t1 = zdiv(1.0, t1 - KELVIN_TO_CELSIUS)?;
            let inv_t2 = zdiv(1.0, t2 - KELVIN_TO_CELSIUS)?;
            let inv_t3 = zdiv(1.0, t3 - KELVIN_TO_CELSIUS)?;
            let (ln_r1, ln_r2, ln_r3) = (py_log(r1)?, py_log(r2)?, py_log(r3)?);
            let (ln3_r1, ln3_r2, ln3_r3) = (py_pow(ln_r1, 3.0)?, py_pow(ln_r2, 3.0)?, py_pow(ln_r3, 3.0)?);
            let (inv_t12, inv_t13) = (inv_t1 - inv_t2, inv_t1 - inv_t3);
            let (ln_r12, ln_r13) = (ln_r1 - ln_r2, ln_r1 - ln_r3);
            let (ln3_r12, ln3_r13) = (ln3_r1 - ln3_r2, ln3_r1 - ln3_r3);
            let num = inv_t12 - zdiv(inv_t13 * ln_r12, ln_r13)?;
            let den = ln3_r12 - zdiv(ln3_r13 * ln_r12, ln_r13)?;
            let c3 = zdiv(num, den)?;
            if c3 <= 0.0 {
                let beta = zdiv(ln_r13, inv_t13)?;
                p.shared.log_warning(&format!("Using thermistor beta {} in heater {}", fmt_f(beta, 3), config.get_name()));
                beta_coeffs(t1, r1, beta)?
            } else {
                let c2 = zdiv(inv_t12 - c3 * ln3_r12, ln_r12)?;
                (inv_t1 - c2 * ln_r1 - c3 * ln3_r1, c2, c3)
            }
        }
    };
    Ok(Convert::Thermistor { pullup, inline_resistor, c1, c2, c3 })
}

// Calling a sensor factory: sensor_factories[sensor_type](config)
fn create_sensor(p: &mut Printer, config: &ConfigWrapper, sensor_type: &str, f: &Factory) -> Result<Sensor> {
    match f {
        Factory::Thermistor(params) => {
            let c = printer_thermistor(p, config, params)?;
            adc_to_temperature(p, config, sensor_type, c)
        }
        Factory::LinearVoltage(params) => {
            let c = linear_voltage(p, config, params)?;
            adc_to_temperature(p, config, sensor_type, c)
        }
        Factory::LinearResistance(samples) => {
            let c = linear_resistance(config, samples)?;
            adc_to_temperature(p, config, sensor_type, c)
        }
        Factory::Mcu => temperature_mcu(p, config),
        Factory::Host => temperature_host(p, config),
        Factory::Combined => temperature_combined(p, config),
        Factory::Ds18b20 => super::hw::ds18b20(p, config),
        Factory::Spi(chip) => spi_temperature(p, config, chip),
        Factory::Bus(kind) => super::hw::bus_sensor(p, config, sensor_type, kind),
    }
}

// spi_temperature: the chip class's __init__ and SensorBase.__init__
fn spi_temperature(p: &mut Printer, config: &ConfigWrapper, chip: &'static str) -> Result<Sensor> {
    let mut adc_to_resist_div_nominal = 0.;
    let (config_cmd, spi_mode) = match chip {
        // MAX31856.build_spi_init (an argument of SensorBase.__init__)
        "MAX31856" => {
            let mut cmds = Vec::new();
            let mut value: u8 = 0x80;
            if config.getboolean("tc_use_50Hz_filter").d(false).b()? {
                value |= 0x01;
            }
            cmds.push(0x80u8);
            cmds.push(value);
            let types: Vec<(PyVal, PyVal)> =
                [("B", 0), ("E", 1), ("J", 2), ("K", 3), ("N", 4), ("R", 5), ("S", 6), ("T", 7)]
                    .iter()
                    .map(|&(k, v)| (PyVal::Str(k.into()), PyVal::Int(v)))
                    .collect();
            let mut value = config.getchoice("tc_type", Choices::Dict(types)).d("K").i()? as u8;
            let averages: Vec<(PyVal, PyVal)> =
                [(1, 0x00), (2, 0x10), (4, 0x20), (8, 0x30), (16, 0x70)].iter().map(|&(k, v)| (PyVal::Int(k), PyVal::Int(v))).collect();
            value |= config.getchoice("tc_averaging_count", Choices::Dict(averages)).d(1).i()? as u8;
            cmds.push(value);
            cmds.push(0x02 | 0x01);
            (Some(cmds), 1)
        }
        // MAX31865.__init__ (and build_spi_init)
        "MAX31865" => {
            let rtd_nominal_r = config.getfloat("rtd_nominal_r").d(100.).above(0.).f()?;
            let rtd_reference_r = config.getfloat("rtd_reference_r").d(430.).above(0.).f()?;
            let adc_to_resist = rtd_reference_r / MAX31865_ADC_MAX as f64;
            adc_to_resist_div_nominal = adc_to_resist / rtd_nominal_r;
            let mut value: u8 = 0x80 | 0x40 | 0x02;
            if config.getboolean("rtd_use_50Hz_filter").d(false).b()? {
                value |= 0x01;
            }
            if config.getint("rtd_num_of_wires").d(2).i()? == 3 {
                value |= 0x10;
            }
            (Some(vec![0x80u8, value]), 1)
        }
        // MAX31855, MAX6675: spi_mode=0, no config_cmd
        _ => (None, 0),
    };
    // SensorBase.__init__: bus.MCU_SPI_from_config(config, spi_mode,
    // pin_option="sensor_pin", default_speed=4000000)
    let bus = super::probe::mcu_spi_from_config(p, config, "sensor_pin", 4000000, None)?;
    let params = SpiParams { chip, spi_mode, bus, config_cmd, adc_to_resist_div_nominal };
    let hooks = pheaters(p)?.borrow().hooks;
    let runtime = match hooks {
        Some(h) => (h.spi_sensor)(p, config, &params)?,
        None => None,
    };
    let sensor_pin = Some(params.bus.pin.clone().unwrap_or_else(|| "None".into()));
    Ok(Sensor {
        name: config.get_name().into(),
        sensor_type: chip.into(),
        sensor_pin,
        report_time_delta: 0.300,
        convert: Convert::Spi(params),
        runtime,
    })
}

// temperature_mcu.PrinterTemperatureMCU.__init__
fn temperature_mcu(p: &mut Printer, config: &ConfigWrapper) -> Result<Sensor> {
    let mcu_name = config.get("sensor_mcu").d("mcu").s()?;
    let temp1 = config.getfloat("sensor_temperature1").none().of()?;
    let (mut adc1, mut temp2, mut adc2) = (None, None, None);
    if temp1.is_some() {
        adc1 = Some(config.getfloat("sensor_adc1").minval(0.).maxval(1.).f()?);
        temp2 = config.getfloat("sensor_temperature2").none().of()?;
        if temp2.is_some() {
            adc2 = Some(config.getfloat("sensor_adc2").minval(0.).maxval(1.).f()?);
        }
    }
    let mcu_adc = p.setup_pin("adc", &format!("{mcu_name}:ADC_TEMPERATURE"))?;
    let runtime = hook_setup_pin(p, "adc", &mcu_adc)?;
    // setup_adc_sample here or at mcu_identify (temperature_mcu.SAMPLE_COUNT)
    crate::connect_checks::setup_adc_sample(&mcu_adc, 8);
    helper_temperature_diagnostics(p, config)?;
    Ok(Sensor {
        name: config.get_name().into(),
        sensor_type: "temperature_mcu".into(),
        sensor_pin: Some(format!("{mcu_name}:ADC_TEMPERATURE")),
        report_time_delta: 0.300,
        convert: Convert::Mcu { temp1, adc1, temp2, adc2 },
        runtime,
    })
}

// temperature_host.Temperature_HOST.__init__
fn temperature_host(p: &mut Printer, config: &ConfigWrapper) -> Result<Sensor> {
    let name = last_word(config.get_name());
    let path = config.get("sensor_path").d("/sys/class/thermal/thermal_zone0/temp").s()?;
    p.add_object(&format!("temperature_host {name}"), Rc::new(()))?;
    let mut runtime = None;
    if !p.start_args.contains_key("debugoutput") {
        // the file opens in the executor: a missing file is no error here
        // (a host's hook opens it)
        p.load_object(config, "aio_executor")?;
        if let Some(h) = pheaters(p)?.borrow().hooks {
            runtime = (h.host_sensor)(p, config, &name, &path)?;
        }
    }
    Ok(Sensor { name: config.get_name().into(), sensor_type: "temperature_host".into(), sensor_pin: None, report_time_delta: 1.0, convert: Convert::Host { path }, runtime })
}

// temperature_combined.PrinterSensorCombined.__init__
fn temperature_combined(p: &mut Printer, config: &ConfigWrapper) -> Result<Sensor> {
    let name = last_word(config.get_name());
    let sensor_list = match config.getlist("sensor_list").val()? {
        PyVal::List(l) | PyVal::Tuple(l) => l.iter().map(|v| v.py_str()).collect(),
        _ => Vec::new(),
    };
    let max_deviation = config.getfloat("maximum_deviation").above(0.).f()?;
    // the values are Python functions; mean's repr has an address
    let algos = Choices::Dict(vec![
        ("min".into(), PyVal::Repr("<built-in function min>".into())),
        ("max".into(), PyVal::Repr("<built-in function max>".into())),
        ("mean".into(), PyVal::Repr("<function mean>".into())),
    ]);
    let method = config.getchoice("combination_method", algos).val()?.py_str();
    let method = ["min", "max", "mean"].into_iter().find(|m| method.contains(&format!(" {m}>"))).unwrap_or("mean").to_string();
    p.add_object(&format!("temperature_combined {name}"), Rc::new(()))?;
    // PrinterSensorCombined._handle_connect's checks (kiln-host's runtime
    // repeats them on the real statuses and keeps the sensors)
    let names = sensor_list.clone();
    let h: Handler = Rc::new(move |p: &mut Printer, _| {
        for n in &names {
            p.lookup_object(n)?;
            match status_temperature(n) {
                None => return Err(Error::config(format!("'{n}' does not have a status."))),
                Some(false) => return Err(Error::config(format!("'{n}' does not report a temperature."))),
                Some(true) => {}
            }
            // tmc drivers report temperature None (a monitor)
            if n.starts_with("tmc") {
                return Err(Error::config(format!("Temperature monitor '{n}' is not supported")));
            }
        }
        Ok(None)
    });
    p.register_event_handler("klippy:connect", h);
    Ok(Sensor {
        name: config.get_name().into(),
        sensor_type: "temperature_combined".into(),
        sensor_pin: None,
        report_time_delta: 0.300,
        convert: Convert::Combined { sensor_list, max_deviation, method },
        runtime: None,
    })
}

// ds18b20.DS18B20.__init__

/// Whether klippy's object `name` has a status with 'temperature' (None:
/// no get_status), for temperature_combined's connect check: heaters,
/// the temperature objects, the TMC drivers (None there: a monitor)
pub fn status_temperature(name: &str) -> Option<bool> {
    if crate::printer::has_no_status(name) {
        return None;
    }
    let first = name.split(' ').next().unwrap_or("");
    let heater = first == "heater_bed" || first == "heater_generic" || (first.starts_with("extruder") && first[8..].bytes().all(|b| b.is_ascii_digit()) && !name.contains(' '));
    let temp = matches!(first, "temperature_sensor" | "temperature_fan" | "temperature_host" | "temperature_combined" | "temperature_probe" | "z_thermal_adjust")
        || first.starts_with("tmc");
    Some(heater || temp)
}

fn last_word(name: &str) -> String {
    name.split(crate::py::isspace).filter(|s| !s.is_empty()).last().unwrap_or("").to_string()
}

/// `" ".join(name.split()[1:])`
fn rest_words(name: &str) -> String {
    name.split(crate::py::isspace).filter(|s| !s.is_empty()).skip(1).collect::<Vec<_>>().join(" ")
}

// ----------------------------------------------------------------------
// PrinterHeaters
// ----------------------------------------------------------------------

/// heaters.PrinterHeaters (the "heaters" object)
#[derive(Default)]
pub struct PrinterHeaters {
    pub sensor_factories: OrderedMap<Factory>,
    pub heaters: OrderedMap<Rc<Heater>>,
    pub gcode_id_to_sensor: OrderedMap<String>,
    pub available_heaters: Vec<String>,
    pub available_sensors: Vec<String>,
    pub available_monitors: Vec<String>,
    pub have_load_sensors: bool,
    /// a runtime host's hooks (kiln-host's heaters), None in
    /// kiln-config-check
    pub hooks: Option<Hooks>,
}

/// The points where a host that ports heaters.py makes its runtime
/// objects, called where the Python makes them
#[derive(Clone, Copy)]
pub struct Hooks {
    /// ppins.setup_pin('adc' or 'pwm', pin) of a heater or an ADC sensor:
    /// the config's pin object in, the runtime's object out (kept in
    /// Sensor.runtime / Heater.runtime)
    pub setup_pin: fn(&mut Printer, &str, &Object) -> Result<Option<Object>>,
    /// PrinterHeaters.setup_heater, the heater made and registered
    /// (Heater.__init__ and register_sensor done)
    pub heater: fn(&mut Printer, &ConfigWrapper, &Rc<Heater>) -> Result<()>,
    /// spi_temperature.SensorBase.__init__ after MCU_SPI_from_config:
    /// the MCU_SPI with the chip's config_cmd sent, the thermocouple oid
    /// and its config callback (kept in Sensor.runtime)
    pub spi_sensor: fn(&mut Printer, &ConfigWrapper, &SpiParams) -> Result<Option<Object>>,
    /// the I2C and 1-wire sensors' __init__ (batch hw): MCU_I2C made
    /// (or DS18B20's oid), the timers and connect handlers
    pub bus_sensor: fn(&mut Printer, &ConfigWrapper, &super::hw::BusSensor) -> Result<Option<Object>>,
    /// temperature_host.Temperature_HOST.__init__ after aio_executor's
    /// load (batch hw): the sample timer, the file opened (its error),
    /// kept in Sensor.runtime; (config, name, sensor_path)
    pub host_sensor: fn(&mut Printer, &ConfigWrapper, &str, &str) -> Result<Option<Object>>,
}

/// The hooks a host set (None: kiln-config alone)
pub fn hooks(p: &Printer) -> Result<Option<Hooks>> {
    Ok(pheaters(p)?.borrow().hooks)
}

// Hooks::setup_pin, when a host set the hooks
fn hook_setup_pin(p: &mut Printer, pin_type: &str, pin: &Object) -> Result<Option<Object>> {
    let hooks = pheaters(p)?.borrow().hooks;
    match hooks {
        Some(h) => (h.setup_pin)(p, pin_type, pin),
        None => Ok(None),
    }
}

pub type Heaters = RefCell<PrinterHeaters>;

fn pheaters(p: &Printer) -> Result<Rc<Heaters>> {
    p.lookup::<Heaters>("heaters")
}

// heaters.load_config (PrinterHeaters.__init__)
fn heaters_load_config(p: &mut Printer, _config: &ConfigWrapper) -> Result<Object> {
    p.lookup_object("gcode")?;
    p.register_command("TURN_OFF_HEATERS")?;
    p.register_command_not_ready("M105")?;
    Ok(Rc::new(RefCell::new(PrinterHeaters::default())))
}

/// The klippy directory (extras' files): start arg "klippy_dir", else
/// $KILN_KLIPPY_DIR, else the oracle sandbox's /opt/klipper/klippy
pub fn klippy_dir(p: &Printer) -> String {
    p.start_args
        .get("klippy_dir")
        .cloned()
        .or_else(|| std::env::var("KILN_KLIPPY_DIR").ok())
        .unwrap_or_else(|| "/opt/klipper/klippy".into())
}

// PrinterHeaters.load_config: the default sensors file
fn heaters_load_sensors(p: &mut Printer, config: &ConfigWrapper) -> Result<()> {
    pheaters(p)?.borrow_mut().have_load_sensors = true;
    let filename = format!("{}/extras/temperature_sensors.cfg", klippy_dir(p));
    let dconfig = p
        .configfile()
        .borrow()
        .read_config(&filename)
        .map_err(|_| Error::config(format!("Cannot load config '{filename}'")))?;
    let _ = config;
    for c in dconfig.get_prefix_sections("") {
        p.load_object(&dconfig, c.get_name())?;
    }
    Ok(())
}

fn add_sensor_factory(p: &Printer, sensor_type: &str, f: Factory) -> Result<()> {
    pheaters(p)?.borrow_mut().sensor_factories.insert(sensor_type, f);
    Ok(())
}

/// PrinterHeaters.setup_heater(config, gcode_id): the Heater (the caller
/// has loaded "heaters": printer.load_object(config, 'heaters'))
pub fn setup_heater(p: &mut Printer, config: &ConfigWrapper, gcode_id: Option<&str>) -> Result<Object> {
    let heater_name = last_word(config.get_name());
    if pheaters(p)?.borrow().heaters.contains(&heater_name) {
        return Err(Error::config(format!("Heater {heater_name} already registered")));
    }
    let sensor = setup_sensor_inner(p, config)?;
    let heater = Rc::new(heater_new(p, config, sensor)?);
    pheaters(p)?.borrow_mut().heaters.insert(&heater_name, heater.clone());
    register_sensor(p, config, gcode_id)?;
    pheaters(p)?.borrow_mut().available_heaters.push(config.get_name().to_string());
    let hooks = pheaters(p)?.borrow().hooks;
    if let Some(h) = hooks {
        (h.heater)(p, config, &heater)?;
    }
    Ok(heater)
}

/// PrinterHeaters.setup_sensor(config)
pub fn setup_sensor(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(setup_sensor_inner(p, config)?))
}

/// pheaters.setup_sensor(config) as the Sensor shape
pub fn setup_sensor_shape(p: &mut Printer, config: &ConfigWrapper) -> Result<Sensor> {
    setup_sensor_inner(p, config)
}

fn setup_sensor_inner(p: &mut Printer, config: &ConfigWrapper) -> Result<Sensor> {
    if !pheaters(p)?.borrow().have_load_sensors {
        heaters_load_sensors(p, config)?;
    }
    let sensor_type = config.get("sensor_type").s()?;
    let f = pheaters(p)?.borrow().sensor_factories.get(&sensor_type).cloned();
    let Some(f) = f else {
        return Err(Error::config(format!("Unknown temperature sensor '{sensor_type}'")));
    };
    create_sensor(p, config, &sensor_type, &f)
}

/// PrinterHeaters.register_sensor(config, psensor, gcode_id)
pub fn register_sensor(p: &mut Printer, config: &ConfigWrapper, gcode_id: Option<&str>) -> Result<()> {
    let sensor_name = config.get_name().to_string();
    pheaters(p)?.borrow_mut().available_sensors.push(sensor_name.clone());
    p.lookup_object("gcode")?;
    p.register_mux_command("TEMPERATURE_WAIT", "SENSOR", sensor_name.as_str())?;
    let gcode_id = match gcode_id {
        Some(g) => g.to_string(),
        None => match config.get("gcode_id").none().os()? {
            Some(g) => g,
            None => return Ok(()),
        },
    };
    let ph = pheaters(p)?;
    let mut ph = ph.borrow_mut();
    if ph.gcode_id_to_sensor.contains(&gcode_id) {
        return Err(Error::config(format!("G-Code sensor id {gcode_id} already registered")));
    }
    ph.gcode_id_to_sensor.insert(&gcode_id, sensor_name);
    Ok(())
}

/// PrinterHeaters.register_monitor(config)
pub fn register_monitor(p: &Printer, config: &ConfigWrapper) -> Result<()> {
    pheaters(p)?.borrow_mut().available_monitors.push(config.get_name().to_string());
    Ok(())
}

/// PrinterHeaters.lookup_heater
pub fn lookup_heater(p: &Printer, heater_name: &str) -> Result<Rc<Heater>> {
    pheaters(p)?.borrow().heaters.get(heater_name).cloned().ok_or_else(|| Error::config(format!("Unknown heater '{heater_name}'")))
}

/// heaters.Heater
#[derive(Debug)]
pub struct Heater {
    pub name: String,
    pub short_name: String,
    pub sensor: Sensor,
    pub min_temp: f64,
    pub max_temp: f64,
    pub min_extrude_temp: f64,
    pub max_power: f64,
    pub smooth_time: f64,
    pub control: Control,
    pub heater_pin: String,
    pub pwm_cycle_time: f64,
    /// sensor.get_report_time_delta()
    pub pwm_delay: f64,
    /// the runtime's PWM object (Hooks::setup_pin), if a host ports it
    pub runtime: Option<Object>,
}

#[derive(Debug, Clone)]
pub enum Control {
    Watermark { max_delta: f64 },
    Pid { kp: f64, ki: f64, kd: f64 },
}

// heaters.Heater.__init__
fn heater_new(p: &mut Printer, config: &ConfigWrapper, sensor: Sensor) -> Result<Heater> {
    let name = config.get_name().to_string();
    let short_name = last_word(&name);
    let min_temp = config.getfloat("min_temp").minval(KELVIN_TO_CELSIUS).f()?;
    let max_temp = config.getfloat("max_temp").above(min_temp).f()?;
    sensor.setup_minmax(min_temp, max_temp)?;
    let pwm_delay = sensor.report_time_delta;
    let min_extrude_temp = config.getfloat("min_extrude_temp").d(170.).minval(min_temp).maxval(max_temp).f()?;
    let max_power = config.getfloat("max_power").d(1.).above(0.).maxval(1.).f()?;
    let smooth_time = config.getfloat("smooth_time").d(1.).above(0.).f()?;
    let algos = Choices::Dict(vec![
        ("watermark".into(), PyVal::Repr("<class 'extras.heaters.ControlBangBang'>".into())),
        ("pid".into(), PyVal::Repr("<class 'extras.heaters.ControlPID'>".into())),
    ]);
    let algo = config.getchoice("control", algos).val()?;
    let control = if algo.py_str().contains("ControlPID") {
        // heaters.ControlPID.__init__
        let kp = config.getfloat("pid_Kp").f()? / 255.;
        let ki = config.getfloat("pid_Ki").f()? / 255.;
        let kd = config.getfloat("pid_Kd").f()? / 255.;
        Control::Pid { kp, ki, kd }
    } else {
        // heaters.ControlBangBang.__init__
        Control::Watermark { max_delta: config.getfloat("max_delta").d(2.0).above(0.).f()? }
    };
    let heater_pin = config.get("heater_pin").s()?;
    let mcu_pwm = p.setup_pin("pwm", &heater_pin)?;
    let runtime = hook_setup_pin(p, "pwm", &mcu_pwm)?;
    let pwm_cycle_time = config.getfloat("pwm_cycle_time").d(0.100).above(0.).maxval(pwm_delay).f()?;
    crate::connect_checks::setup_cycle_time(&mcu_pwm, pwm_cycle_time, false);
    // heaters.MAX_HEAT_TIME
    crate::connect_checks::setup_max_duration(&mcu_pwm, 3.0);
    p.load_object(config, &format!("verify_heater {short_name}"))?;
    p.load_object(config, "pid_calibrate")?;
    p.lookup_object("gcode")?;
    p.register_mux_command("SET_HEATER_TEMPERATURE", "HEATER", short_name.as_str())?;
    Ok(Heater { name, short_name, sensor, min_temp, max_temp, min_extrude_temp, max_power, smooth_time, control, heater_pin, pwm_cycle_time, pwm_delay, runtime })
}

// ----------------------------------------------------------------------
// Sensor modules
// ----------------------------------------------------------------------

// load_config of the modules that only register factories: bme280,
// ds18b20, lm75, spi_temperature, temperature_host, temperature_mcu,
// temperature_combined (load_object(config, "heaters")) and htu21d, sht3x
// (lookup_object("heaters")). They return None.
fn register_factories(p: &mut Printer, config: &ConfigWrapper, names: &[&str], f: Factory, load: bool) -> Result<Object> {
    if load {
        p.load_object(config, "heaters")?;
    } else {
        p.lookup_object("heaters")?;
    }
    for n in names {
        add_sensor_factory(p, n, f.clone())?;
    }
    Ok(Rc::new(()))
}

// aht10.load_config
fn aht10_load_config(p: &mut Printer, _config: &ConfigWrapper) -> Result<Object> {
    p.lookup_object("heaters")?;
    for n in AHT10 {
        add_sensor_factory(p, n, Factory::Bus("AHT"))?;
    }
    Ok(Rc::new(()))
}

// adc_temperature.load_config: the default voltage and resistance sensors
fn adc_temperature_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    p.load_object(config, "heaters")?;
    for (n, params) in VOLTAGE_SENSORS {
        add_sensor_factory(p, n, Factory::LinearVoltage(params.to_vec()))?;
    }
    for (n, params) in RESISTANCE_SENSORS {
        add_sensor_factory(p, n, Factory::LinearResistance(params.to_vec()))?;
    }
    Ok(Rc::new(()))
}

// adc_temperature.load_config_prefix (CustomLinearVoltage /
// CustomLinearResistance)
fn adc_temperature_load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let name = rest_words(config.get_name());
    let resistance = config.get("resistance1").none().os()?.is_some();
    let mut params = Vec::new();
    for i in 1..1000 {
        let Some(t) = config.getfloat(&format!("temperature{i}")).none().of()? else { break };
        let v = config.getfloat(&format!("{}{i}", if resistance { "resistance" } else { "voltage" })).f()?;
        params.push((t, v));
    }
    p.load_object(config, "heaters")?;
    let f = if resistance { Factory::LinearResistance(params) } else { Factory::LinearVoltage(params) };
    add_sensor_factory(p, &name, f)?;
    Ok(Rc::new(()))
}

// thermistor.load_config_prefix (CustomThermistor.__init__)
fn thermistor_load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let name = rest_words(config.get_name());
    let t1 = config.getfloat("temperature1").minval(KELVIN_TO_CELSIUS).f()?;
    let r1 = config.getfloat("resistance1").minval(0.).f()?;
    let beta = config.getfloat("beta").none().above(0.).of()?;
    let params = match beta {
        Some(beta) => ThermistorParams::Beta { t1, r1, beta },
        None => {
            let t2 = config.getfloat("temperature2").minval(KELVIN_TO_CELSIUS).f()?;
            let r2 = config.getfloat("resistance2").minval(0.).f()?;
            let t3 = config.getfloat("temperature3").minval(KELVIN_TO_CELSIUS).f()?;
            let r3 = config.getfloat("resistance3").minval(0.).f()?;
            let mut v = [(t1, r1), (t2, r2), (t3, r3)];
            kiln_py::sort_by(&mut v, |a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            ThermistorParams::Three { t1: v[0].0, r1: v[0].1, t2: v[1].0, r2: v[1].1, t3: v[2].0, r3: v[2].1 }
        }
    };
    p.load_object(config, "heaters")?;
    add_sensor_factory(p, &name, Factory::Thermistor(params))?;
    Ok(Rc::new(()))
}

/// temperature_sensor.PrinterSensorGeneric
#[derive(Debug)]
pub struct PrinterSensorGeneric {
    pub name: String,
    pub sensor: Sensor,
    pub min_temp: f64,
    pub max_temp: f64,
}

// temperature_sensor.PrinterSensorGeneric.__init__
fn temperature_sensor_load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let name = last_word(config.get_name());
    p.load_object(config, "heaters")?;
    let sensor = setup_sensor_inner(p, config)?;
    let min_temp = config.getfloat("min_temp").d(KELVIN_TO_CELSIUS).minval(KELVIN_TO_CELSIUS).f()?;
    let max_temp = config.getfloat("max_temp").d(99999999.9).above(min_temp).f()?;
    sensor.setup_minmax(min_temp, max_temp)?;
    register_sensor(p, config, None)?;
    Ok(Rc::new(PrinterSensorGeneric { name, sensor, min_temp, max_temp }))
}

// query_adc.load_config (QueryADC.__init__)
fn query_adc_load_config(p: &mut Printer, _config: &ConfigWrapper) -> Result<Object> {
    p.lookup_object("gcode")?;
    p.register_command("QUERY_ADC")?;
    Ok(Rc::new(crate::connect_checks::QueryAdc::default()))
}

/// verify_heater.HeaterCheck
#[derive(Debug)]
pub struct HeaterCheck {
    pub heater_name: String,
    pub hysteresis: f64,
    pub max_error: f64,
    pub heating_gain: f64,
    pub check_gain_time: f64,
}

// verify_heater.HeaterCheck.__init__
fn verify_heater_load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let heater_name = config.get_name().split(crate::py::isspace).filter(|s| !s.is_empty()).nth(1).unwrap_or("").to_string();
    // HeaterCheck.handle_connect: lookup_heater (not in batch mode)
    let hn = heater_name.clone();
    let h: Handler = Rc::new(move |p: &mut Printer, _| {
        if p.start_args.contains_key("debugoutput") {
            return Ok(None);
        }
        p.lookup_object("heaters")?;
        lookup_heater(p, &hn)?;
        Ok(None)
    });
    p.register_event_handler("klippy:connect", h);
    let hysteresis = config.getfloat("hysteresis").d(5.).minval(0.).f()?;
    let max_error = config.getfloat("max_error").d(120.).minval(0.).f()?;
    let heating_gain = config.getfloat("heating_gain").d(2.).above(0.).f()?;
    let default_gain_time = if heater_name == "heater_bed" { 60. } else { 20. };
    let check_gain_time = config.getfloat("check_gain_time").d(default_gain_time).minval(1.).f()?;
    Ok(Rc::new(HeaterCheck { heater_name, hysteresis, max_error, heating_gain, check_gain_time }))
}

// heater_bed.PrinterHeaterBed.__init__
fn heater_bed_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    p.load_object(config, "heaters")?;
    let heater = setup_heater(p, config, Some("B"))?;
    p.lookup_object("gcode")?;
    p.register_command("M140")?;
    p.register_command("M190")?;
    Ok(heater)
}

// heater_generic.load_config_prefix
fn heater_generic_load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    p.load_object(config, "heaters")?;
    setup_heater(p, config, None)
}

// pid_calibrate.PIDCalibrate.__init__ (its connect handler registers
// PID_CALIBRATE for every heater)
fn pid_calibrate_load_config(p: &mut Printer, _config: &ConfigWrapper) -> Result<Object> {
    let h: Handler = Rc::new(|p: &mut Printer, _| {
        p.lookup_object("gcode")?;
        let names = pheaters(p)?.borrow().available_heaters.clone();
        for name in names {
            p.register_mux_command("PID_CALIBRATE", "HEATER", last_word(&name).as_str())?;
        }
        Ok(None)
    });
    p.register_event_handler("klippy:connect", h);
    Ok(Rc::new(()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interpolate() {
        assert_eq!(LinearInterpolate::new(&[(1.0, 2.0)]).unwrap_err(), "need at least two samples");
        assert_eq!(LinearInterpolate::new(&[(1.0, 2.0), (1.0, 3.0)]).unwrap_err(), "duplicate value");
        let li = LinearInterpolate::new(&[(0.0, 0.0), (1.0, 10.0)]).unwrap();
        assert_eq!(li.reverse_interpolate(5.0).unwrap(), 0.5);
    }

    #[test]
    fn math_errors() {
        assert_eq!(py_log(0.0).unwrap_err().msg, "expected a positive input, got 0.0");
        assert_eq!(py_sqrt(-1.0).unwrap_err().msg, "expected a nonnegative input, got -1.0");
        assert_eq!(py_pow(-8.0, 1.0 / 3.0).unwrap_err().msg, "math domain error");
        assert_eq!(zdiv(1.0, 0.0).unwrap_err().msg, "division by zero");
    }
}
