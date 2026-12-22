//! Config shapes of batch hw2 (docs/bleeding-edge.md, "Batch hw2"):
//! adc_scaled, ads1x1x, sx1509, z_thermal_adjust, temperature_probe,
//! angle. kiln-host adds their runtime (kiln-host/src/extras/hw2_*.rs).

use std::cell::RefCell;
use std::rc::Rc;

use crate::configfile::ConfigWrapper;
use crate::error::{Error, Result};
use crate::modules::core::{get_printer_mcu, Mcu, McuPin};
use crate::modules::lcp;
use crate::pins::{PinChip, PinParams};
use crate::printer::{Object, Printer, Registry};

pub fn register(r: &mut Registry) {
    r.register("adc_scaled", lcp(|p, c| Ok(adc_scaled_config(p, c)?)));
    r.register("ads1x1x", lcp(|p, c| Ok(ads1x1x_config(p, c)?)));
    r.register("sx1509", lcp(|p, c| Ok(sx1509_config(p, c)?)));
    r.register("z_thermal_adjust", crate::modules::lc(|p, c| Ok(z_thermal_adjust_config(p, c)?)));
    r.register("temperature_probe", lcp(|p, c| Ok(temperature_probe_config(p, c)?)));
}

// ----------------------------------------------------------------------
// adc_scaled.py
// ----------------------------------------------------------------------

/// adc_scaled.REPORT_TIME, SAMPLE_TIME, SAMPLE_COUNT
pub const ADC_SCALED_REPORT_TIME: f64 = 0.300;
pub const ADC_SCALED_SAMPLE_TIME: f64 = 0.001;
pub const ADC_SCALED_SAMPLE_COUNT: i64 = 8;

/// adc_scaled.PrinterADCScaled (its pin chip)
pub struct AdcScaled {
    /// config.get_name().split()[1]
    pub name: String,
    /// the vref and vssa pins' MCU_adc
    pub vref: Object,
    pub vssa: Object,
    pub smooth_time: f64,
    /// self.mcu (the vref pin's)
    pub mcu: Rc<Mcu>,
    /// a runtime host's state of the chip (kiln-host's scaling)
    pub runtime: RefCell<Option<Object>>,
}

/// adc_scaled.MCU_scaled_adc: the MCU_adc it wraps (its setup_* calls
/// go there)
pub struct ScaledAdcPin {
    pub inner: Object,
    pub chip: Rc<AdcScaled>,
}

impl ScaledAdcPin {
    /// The MCU_adc under it
    pub fn mcu_pin(&self) -> Option<&McuPin> {
        self.inner.downcast_ref::<McuPin>()
    }
}

/// The pin chip registered as `name` (PrinterADCScaled.setup_pin)
struct AdcScaledChip(Rc<AdcScaled>);

impl PinChip for AdcScaledChip {
    // PrinterADCScaled.setup_pin
    fn setup_pin(&self, pin_type: &str, params: &PinParams) -> Result<Object> {
        if pin_type != "adc" {
            return Err(Error::config("adc_scaled only supports adc pins"));
        }
        // MCU_scaled_adc.__init__: main.mcu.setup_pin('adc', pin_params)
        let inner = self.0.mcu.setup_pin("adc", params)?;
        Ok(Rc::new(ScaledAdcPin { inner, chip: self.0.clone() }))
    }

    // MCU_scaled_adc.__init__: query_adc.register_adc(main.name + ":" +
    // pin, self._mcu_adc)
    fn after_setup(&self, p: &mut Printer, obj: &Object) -> Result<()> {
        let Some(sp) = obj.downcast_ref::<ScaledAdcPin>() else { return Ok(()) };
        let qa = p.lookup_object("query_adc")?;
        let pin = sp.mcu_pin().map(|m| m.pin.clone()).unwrap_or_default();
        crate::connect_checks::register_adc(&qa, &format!("{}:{pin}", self.0.name));
        Ok(())
    }
}

// PrinterADCScaled._config_pin
fn adc_scaled_pin(p: &mut Printer, config: &ConfigWrapper, cname: &str, name: &str) -> Result<Object> {
    let pin_name = config.get(&format!("{name}_pin")).s()?;
    let mcu_adc = p.setup_pin("adc", &pin_name)?;
    crate::connect_checks::setup_adc_sample(&mcu_adc, ADC_SCALED_SAMPLE_COUNT);
    let qa = p.load_object(config, "query_adc")?;
    crate::connect_checks::register_adc(&qa, &format!("{cname}:{name}"));
    Ok(mcu_adc)
}

// adc_scaled.PrinterADCScaled.__init__
#[optimize(size)]
pub fn adc_scaled_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Rc<AdcScaled>> {
    let name = config.get_name().split(crate::py::isspace).filter(|s| !s.is_empty()).nth(1).unwrap_or("").to_string();
    let vref = adc_scaled_pin(p, config, &name, "vref")?;
    let vssa = adc_scaled_pin(p, config, &name, "vssa")?;
    let smooth_time = config.getfloat("smooth_time").d(2.).above(0.).f()?;
    // self.mcu = self.mcu_vref.get_mcu(): another chip's pin (a second
    // adc_scaled's) has no MCU object kiln-config can compare
    let mcu_of = |o: &Object| o.downcast_ref::<McuPin>().map(|m| m.mcu.clone());
    let (Some(m1), Some(m2)) = (mcu_of(&vref), mcu_of(&vssa)) else {
        return Err(Error::not_ported("adc_scaled vref or vssa on a pin that is not an MCU pin"));
    };
    if m1 != m2 {
        return Err(Error::config("vref and vssa must be on same mcu"));
    }
    let mcu = get_printer_mcu(p, &m1)?;
    let chip = Rc::new(AdcScaled { name: name.clone(), vref, vssa, smooth_time, mcu, runtime: RefCell::new(None) });
    let pins = p.pins()?;
    pins.borrow_mut().register_chip(&p.shared, &name, Rc::new(AdcScaledChip(chip.clone())))?;
    Ok(chip)
}

// ----------------------------------------------------------------------
// ads1x1x.py
// ----------------------------------------------------------------------

/// ads1x1x.ADS1X1X_CHIP_TYPE
pub const ADS1X1X_CHIP_TYPE: [(&str, i64); 6] = [("ADS1013", 3), ("ADS1014", 4), ("ADS1015", 5), ("ADS1113", 13), ("ADS1114", 14), ("ADS1115", 15)];
/// ads1x1x.ADS1X1X_CHIP_ADDR
const ADS1X1X_CHIP_ADDR: [(&str, i64); 4] = [("GND", 0x48), ("VCC", 0x49), ("SDA", 0x4a), ("SCL", 0x4b)];
/// ads1x1x.ADS1X1X_PGA
const ADS1X1X_PGA: [(&str, i64); 6] = [("6.144V", 0x0000), ("4.096V", 0x0200), ("2.048V", 0x0400), ("1.024V", 0x0600), ("0.512V", 0x0800), ("0.256V", 0x0A00)];
/// ads1x1x.ADS1X1X_MUX
const ADS1X1X_MUX: [(&str, i64); 8] = [
    ("DIFF01", 0x0000),
    ("DIFF03", 0x1000),
    ("DIFF13", 0x2000),
    ("DIFF23", 0x3000),
    ("AIN0", 0x4000),
    ("AIN1", 0x5000),
    ("AIN2", 0x6000),
    ("AIN3", 0x7000),
];

/// ads1x1x.ADS1X1X_chip
pub struct Ads1x1x {
    /// config.get_name().split()[-1]
    pub name: String,
    pub chip: i64,
    pub pga: std::cell::Cell<i64>,
    pub adc_voltage: std::cell::Cell<f64>,
    pub bus: RefCell<Option<crate::modules::probe::BusConfig>>,
    /// self._pins in insertion order
    pub pins: RefCell<Vec<Rc<AdsPin>>>,
    /// a runtime host's state of the chip (kiln-host's sampling)
    pub runtime: RefCell<Option<Object>>,
}

/// ads1x1x.ADS1X1X_pin
pub struct AdsPin {
    pub chip: Rc<Ads1x1x>,
    pub pin: String,
    pub pcfg: i64,
}

struct AdsChip(Rc<Ads1x1x>);

impl PinChip for AdsChip {
    // ADS1X1X_chip.setup_pin
    fn setup_pin(&self, pin_type: &str, params: &PinParams) -> Result<Object> {
        let pin = &params.pin;
        if pin_type == "adc" {
            let Some(&(_, mux)) = ADS1X1X_MUX.iter().find(|(n, _)| n == pin) else {
                return Err(Error::pins(format!("ADS1x1x pin {pin} is not valid")));
            };
            // OS_SINGLE, the multiplexer, the PGA, single mode,
            // comparator traditional, active low, non-latching, queue none
            let mut pcfg = 0x8000;
            pcfg |= mux & 0x7000;
            pcfg |= self.0.pga.get() & 0x0E00;
            pcfg |= 0x0100;
            pcfg |= 0x0003;
            let pin_obj = Rc::new(AdsPin { chip: self.0.clone(), pin: pin.clone(), pcfg });
            if self.0.pins.borrow().iter().any(|p| &p.pin == pin) {
                return Err(Error::pins(format!("pin {pin} for chip {} is used multiple times", self.0.name)));
            }
            self.0.pins.borrow_mut().push(pin_obj.clone());
            return Ok(pin_obj);
        }
        Err(Error::pins(format!("Wrong pin or incompatible type: {pin} with type {pin_type}! ")))
    }
}

// ads1x1x.ADS1X1X_chip.__init__
#[optimize(size)]
pub fn ads1x1x_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Rc<Ads1x1x>> {
    use crate::configfile::Choices;
    let name = config.get_name().split(crate::py::isspace).filter(|s| !s.is_empty()).last().unwrap_or("").to_string();
    let chip = config.getchoice("chip", Choices::dict(&ADS1X1X_CHIP_TYPE)).i()?;
    let mut address = 0x48;
    if config.get("address_pin").none().os()?.is_some() {
        address = config.getchoice("address_pin", Choices::dict(&ADS1X1X_CHIP_ADDR)).i()?;
    }
    let c = Rc::new(Ads1x1x {
        name: name.clone(),
        chip,
        pga: 0.into(),
        adc_voltage: 0.0.into(),
        bus: RefCell::new(None),
        pins: RefCell::new(Vec::new()),
        runtime: RefCell::new(None),
    });
    let pins = p.pins()?;
    pins.borrow_mut().register_chip(&p.shared, &name, Rc::new(AdsChip(c.clone())))?;
    c.pga.set(config.getchoice("pga", Choices::dict(&ADS1X1X_PGA)).d("4.096V").i()?);
    c.adc_voltage.set(config.getfloat("adc_voltage").d(3.3).above(0.).f()?);
    let bus = crate::modules::probe::mcu_i2c_from_config(p, config, Some(address), 100000)?;
    *c.bus.borrow_mut() = Some(bus);
    p.add_object(&format!("ads1x1x {name}"), c.clone())?;
    Ok(c)
}

// ----------------------------------------------------------------------
// sx1509.py
// ----------------------------------------------------------------------

/// sx1509's word registers
pub const SX_REG_RESET: u8 = 0x7D;
pub const SX_REG_CLOCK: u8 = 0x1E;
pub const SX_REG_MISC: u8 = 0x1F;
const SX_REG_DIR: u8 = 0x0E;
const SX_REG_DATA: u8 = 0x10;
const SX_REG_PULLUP: u8 = 0x06;
const SX_REG_PULLDOWN: u8 = 0x08;
const SX_REG_INPUT_DISABLE: u8 = 0x00;
const SX_REG_ANALOG_DRIVER_ENABLE: u8 = 0x20;
/// sx1509.REG_I_ON (byte registers)
pub const SX_REG_I_ON: [u8; 16] = [0x2A, 0x2D, 0x30, 0x33, 0x36, 0x3B, 0x40, 0x45, 0x4A, 0x4D, 0x50, 0x53, 0x56, 0x5B, 0x5F, 0x65];

/// sx1509.SX1509: the register cache (reg_dict, then reg_i_on_dict, in
/// insertion order; Python ints, only the low 16 bits are ever sent)
pub struct Sx1509 {
    /// config.get_name().split()[1]
    pub name: String,
    pub bus: crate::modules::probe::BusConfig,
    /// the I2C bus's MCU
    pub mcu: Rc<Mcu>,
    pub regs: RefCell<Vec<(u8, i64, bool)>>,
    /// a runtime host's state of the chip (kiln-host's writes)
    pub runtime: RefCell<Option<Object>>,
}

impl Sx1509 {
    fn reg(&self, reg: u8, f: impl Fn(i64) -> i64) {
        if let Some(e) = self.regs.borrow_mut().iter_mut().find(|e| e.0 == reg) {
            e.1 = f(e.1);
        }
    }
    /// SX1509.clear_bits_in_register
    pub fn clear_bits(&self, reg: u8, bitmask: i64) {
        self.reg(reg, |v| v & !bitmask);
    }
    /// SX1509.set_bits_in_register
    pub fn set_bits(&self, reg: u8, bitmask: i64) {
        self.reg(reg, |v| v | bitmask);
    }
    /// SX1509.set_register
    pub fn set_register(&self, reg: u8, value: i64) {
        self.reg(reg, |_| value);
    }
    /// SX1509.send_register's data bytes
    pub fn register_bytes(&self, reg: u8) -> Vec<u8> {
        let mut data = vec![reg];
        if let Some(&(_, v, word)) = self.regs.borrow().iter().find(|e| e.0 == reg) {
            if word {
                data.push(((v >> 8) & 0xFF) as u8);
            }
            data.push((v & 0xFF) as u8);
        }
        data
    }
}

/// SX1509_digital_out / SX1509_pwm
pub struct SxPin {
    pub chip: Rc<Sx1509>,
    pub is_pwm: bool,
    pub pin: String,
    pub invert: bool,
    /// 1 << sxpin (0 past bit 62: only the low 16 bits matter)
    pub bitmask: i64,
    /// the pwm pin's REG_I_ON register
    pub i_on_reg: u8,
    pub max_duration: std::cell::Cell<f64>,
    pub hardware_pwm: std::cell::Cell<bool>,
    pub cycle_time: std::cell::Cell<f64>,
    /// _start_value (digital: 0 or 1)
    pub start_value: std::cell::Cell<f64>,
}

impl SxPin {
    /// setup_max_duration
    pub fn setup_max_duration(&self, max_duration: f64) {
        self.max_duration.set(max_duration);
    }
    /// SX1509_pwm.setup_cycle_time
    pub fn setup_cycle_time(&self, cycle_time: f64, hardware_pwm: bool) {
        if self.is_pwm {
            self.cycle_time.set(cycle_time);
            self.hardware_pwm.set(hardware_pwm);
        }
    }
    /// setup_start_value
    pub fn setup_start_value(&self, start_value: f64, shutdown_value: f64) {
        let _ = shutdown_value;
        if !self.is_pwm {
            let sv = (start_value != 0.) ^ self.invert;
            self.start_value.set(sv as i64 as f64);
            if sv {
                self.chip.set_bits(SX_REG_DATA, self.bitmask);
            } else {
                self.chip.clear_bits(SX_REG_DATA, self.bitmask);
            }
            return;
        }
        let mut sv = start_value;
        if self.invert {
            sv = 1. - sv;
        }
        let sv = kiln_motion::py::max2(0., kiln_motion::py::min2(1., sv));
        self.start_value.set(sv);
        // ~int(255 * self._start_value) & 0xFF
        self.chip.set_register(self.i_on_reg, !((255. * sv) as i64) & 0xFF);
    }
    /// _build_config's errors
    fn build_config(&self) -> Result<()> {
        if self.is_pwm && !self.hardware_pwm.get() {
            return Err(Error::pins("SX1509_pwm must have hardware_pwm enabled"));
        }
        if self.max_duration.get() != 0. {
            return Err(Error::pins("SX1509 pins are not suitable for heaters"));
        }
        Ok(())
    }
}

struct SxChip(Rc<Sx1509>);

impl PinChip for SxChip {
    // SX1509.setup_pin
    fn setup_pin(&self, pin_type: &str, params: &PinParams) -> Result<Object> {
        let head: String = params.pin.chars().take(4).collect();
        if !((pin_type == "digital_out" || pin_type == "pwm") && head == "PIN_") {
            return Err(Error::pins(format!("Wrong pin or incompatible type: {head} with type {pin_type}! ")));
        }
        let is_pwm = pin_type == "pwm";
        // int(pin_params['pin'].split('_')[1])
        let part = params.pin.split('_').nth(1).unwrap_or("");
        let Ok(sxpin) = crate::py::parse_int(part) else {
            return Err(Error::internal("ValueError", format!("invalid literal for int() with base 10: {}", crate::py::repr_str(part))));
        };
        if sxpin < 0 {
            return Err(Error::internal("ValueError", "negative shift count"));
        }
        let bitmask = if sxpin < 63 { 1i64 << sxpin } else { 0 };
        let mut i_on_reg = 0;
        if is_pwm {
            // REG_I_ON[self._sxpin]
            let Some(&r) = SX_REG_I_ON.get(sxpin as usize).filter(|_| sxpin < 16) else {
                return Err(Error::internal("IndexError", "list index out of range"));
            };
            i_on_reg = r;
        }
        let invert = params.invert != 0;
        let pin = Rc::new(SxPin {
            chip: self.0.clone(),
            is_pwm,
            pin: params.pin.clone(),
            invert,
            bitmask,
            i_on_reg,
            max_duration: 2.0.into(),
            hardware_pwm: false.into(),
            cycle_time: 0.0.into(),
            start_value: (invert as i64 as f64).into(),
        });
        // self._mcu.register_config_callback(self._build_config)
        let pc = pin.clone();
        self.0.mcu.cfg.borrow_mut().register_config_callback(crate::connect_checks::Callback::Check(Rc::new(move || pc.build_config())));
        let c = &self.0;
        if is_pwm {
            c.set_bits(SX_REG_INPUT_DISABLE, bitmask);
            c.clear_bits(SX_REG_PULLUP, bitmask);
            c.clear_bits(SX_REG_DIR, bitmask);
            c.set_bits(SX_REG_ANALOG_DRIVER_ENABLE, bitmask);
            c.clear_bits(SX_REG_DATA, bitmask);
        } else {
            // Set direction to output
            c.clear_bits(SX_REG_DIR, bitmask);
        }
        Ok(pin)
    }
}

// sx1509.SX1509.__init__
#[optimize(size)]
pub fn sx1509_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Rc<Sx1509>> {
    let name = config.get_name().split(crate::py::isspace).filter(|s| !s.is_empty()).nth(1).unwrap_or("").to_string();
    let bus = crate::modules::probe::mcu_i2c_from_config(p, config, None, 400000)?;
    let mut regs: Vec<(u8, i64, bool)> = vec![
        (SX_REG_DIR, 0xFFFF, true),
        (SX_REG_DATA, 0, true),
        (SX_REG_PULLUP, 0, true),
        (SX_REG_PULLDOWN, 0, true),
        (SX_REG_INPUT_DISABLE, 0, true),
        (SX_REG_ANALOG_DRIVER_ENABLE, 0, true),
    ];
    regs.extend(SX_REG_I_ON.iter().map(|&r| (r, 0, false)));
    let mcu = get_printer_mcu(p, &bus.chip_name)?;
    let c = Rc::new(Sx1509 { name: name.clone(), bus, mcu, regs: RefCell::new(regs), runtime: RefCell::new(None) });
    let pins = p.pins()?;
    pins.borrow_mut().register_chip(&p.shared, &format!("sx1509_{name}"), Rc::new(SxChip(c.clone())))?;
    Ok(c)
}

// ----------------------------------------------------------------------
// z_thermal_adjust.py, temperature_probe.py
// ----------------------------------------------------------------------

const KELVIN_TO_CELSIUS: f64 = -273.15;

/// z_thermal_adjust.ZThermalAdjuster
pub struct ZThermalAdjust {
    pub temp_coeff: f64,
    pub off_above_z: f64,
    pub max_z_adjust_mm: f64,
    pub smooth_time: f64,
    pub min_temp: f64,
    pub max_temp: f64,
    pub sensor: crate::modules::heaters::Sensor,
}

// z_thermal_adjust.ZThermalAdjuster.__init__
#[optimize(size)]
pub fn z_thermal_adjust_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Rc<ZThermalAdjust>> {
    p.lookup_object("gcode")?;
    let temp_coeff = config.getfloat("temp_coeff").d(0).minval(-1).maxval(1).f()?;
    let off_above_z = config.getfloat("z_adjust_off_above").d(99999999.).f()?;
    let max_z_adjust_mm = config.getfloat("max_z_adjustment").d(99999999.).f()?;
    let smooth_time = config.getfloat("smooth_time").d(2.).above(0.).f()?;
    let min_temp = config.getfloat("min_temp").minval(KELVIN_TO_CELSIUS).f()?;
    let max_temp = config.getfloat("max_temp").above(min_temp).f()?;
    p.load_object(config, "heaters")?;
    let sensor = crate::modules::heaters::setup_sensor_shape(p, config)?;
    sensor.setup_minmax(min_temp, max_temp)?;
    crate::modules::heaters::register_sensor(p, config, None)?;
    p.register_command("SET_Z_THERMAL_ADJUST")?;
    Ok(Rc::new(ZThermalAdjust { temp_coeff, off_above_z, max_z_adjust_mm, smooth_time, min_temp, max_temp, sensor }))
}

/// temperature_probe.TemperatureProbe
pub struct TemperatureProbe {
    pub name: String,
    /// self.name.split(None, 1)[-1]
    pub pname: String,
    pub speed: Option<f64>,
    pub horizontal_move_z: f64,
    pub resting_z: f64,
    pub cal_pos: Option<Vec<f64>>,
    pub cal_bed_temp: Option<f64>,
    pub cal_extruder_temp: Option<f64>,
    pub cal_extruder_z: f64,
    pub smooth_time: f64,
    pub min_temp: f64,
    pub max_temp: f64,
    pub sensor: crate::modules::heaters::Sensor,
    /// EddyDriftCompensation with a [probe_eddy_current NAME] of its name
    pub drift: Option<EddyDrift>,
}

/// temperature_probe.Polynomial2d: c*x*x + b*x + a
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Poly2d {
    pub a: f64,
    pub b: f64,
    pub c: f64,
}

impl Poly2d {
    // Polynomial2d.__call__
    pub fn call(&self, xval: f64) -> f64 {
        self.c * xval * xval + self.b * xval + self.a
    }

    // Polynomial2d.__str__: "%f, %f, %f"
    pub fn to_str(&self) -> String {
        format!("{}, {}, {}", kiln_py::fmt_f(self.a, 6), kiln_py::fmt_f(self.b, 6), kiln_py::fmt_f(self.c, 6))
    }

    // Polynomial2d.__repr__
    pub fn repr(&self) -> String {
        let mut parts = vec!["y(x) =".to_string()];
        let deg = 2;
        for (i, &coef) in [self.c, self.b, self.a].iter().enumerate() {
            // if round(coef, 8) == int(coef): coef = int(coef)
            let mut coef = coef;
            if coef.is_finite() && kiln_py::round_ndigits(coef, 8) == coef.trunc() {
                coef = coef.trunc();
            }
            if coef.abs() < 1e-10 {
                continue;
            }
            let cur_deg = deg - i;
            let x_str = if cur_deg > 1 { format!("x^{cur_deg}") } else { "x".repeat(cur_deg) };
            if parts.len() == 1 {
                parts.push(format!("{}{x_str}", kiln_py::fmt_f(coef, 6)));
            } else {
                let sym = if coef < 0. { "-" } else { "+" };
                parts.push(format!("{sym} {}{x_str}", kiln_py::fmt_f(coef.abs(), 6)));
            }
        }
        parts.join(" ")
    }
}

/// temperature_probe.EddyDriftCompensation's config
#[derive(Clone, Debug)]
pub struct EddyDrift {
    /// config.get_name() (the temperature_probe's section)
    pub name: String,
    pub cal_temp: f64,
    pub max_valid_temp: f64,
    pub dc_min_temp: f64,
    /// shared with each DriftView (no copy per sensor batch)
    pub drift_calibration: Option<std::rc::Rc<[Poly2d]>>,
    pub min_freq: f64,
    pub enabled: bool,
    /// logging.info lines of __init__, in order
    pub log: Vec<String>,
}

// EddyDriftCompensation._check_calibration: the error text
pub fn check_drift_calibration(name: &str, calibration: &[Poly2d], start_temp: f64, end_temp: f64) -> std::result::Result<(), Error> {
    // int(start_temp), int(end_temp) + 1
    let start = start_temp.trunc() as i64;
    let end = end_temp.trunc() as i64 + 1;
    for temp in start..end {
        let t = temp as f64;
        let Some(first) = calibration.first() else {
            return Err(Error::internal("IndexError", "list index out of range"));
        };
        let mut last_freq = first.call(t);
        for (i, poly) in calibration[1..].iter().enumerate() {
            let next_freq = poly.call(t);
            if next_freq >= last_freq {
                // invalid polynomial
                return Err(Error::config(format!(
                    "{name}: invalid calibration detected, curve at index {} overlaps previous curve at temp {temp}C.",
                    i + 1
                )));
            }
            last_freq = next_freq;
        }
    }
    Ok(())
}

// EddyDriftCompensation.__init__
#[optimize(size)]
fn eddy_drift_config(config: &ConfigWrapper) -> Result<EddyDrift> {
    let name = config.get_name().to_string();
    let cal_temp = config.getfloat("calibration_temp").d(0.).f()?;
    let max_valid_temp = config.getfloat("max_validation_temp").d(60.).f()?;
    let dc_min_temp = config.getfloat("drift_calibration_min_temp").d(0.).f()?;
    let dc = config.getlists("drift_calibration").none().seps(&[",", "\n"]).parser(crate::configfile::ListParser::Float).val()?;
    let mut min_freq = 999999999999.;
    let mut drift_calibration = None;
    let mut log = Vec::new();
    if !matches!(dc, crate::PyVal::None) {
        let rows = crate::modules::probe::float_rows(&dc);
        for coefs in &rows {
            if coefs.len() != 3 {
                return Err(Error::config("Invalid polynomial in drift calibration"));
            }
        }
        let cal: Vec<Poly2d> = rows.iter().map(|c| Poly2d { a: c[0], b: c[1], c: c[2] }).collect();
        check_drift_calibration(&name, &cal, dc_min_temp, max_valid_temp)?;
        let Some(low_poly) = cal.last() else {
            return Err(Error::internal("IndexError", "list index out of range"));
        };
        // min([low_poly(temp) for temp in range(121)])
        min_freq = (0..121).map(|t| low_poly.call(t as f64)).fold(f64::NAN, |m, v| if m.is_nan() || v < m { v } else { m });
        let cal_str = cal.iter().map(Poly2d::repr).collect::<Vec<_>>().join("\n");
        log.push(format!(
            "{name}: loaded temperature drift calibration. Min Temp: {}, Min Freq: {}\n{cal_str}",
            kiln_py::fmt_f(dc_min_temp, 2),
            kiln_py::fmt_f(min_freq, 6)
        ));
        drift_calibration = Some(cal.into());
    } else {
        log.push(format!("{name}: No drift calibration configured, disabling temperature drift compensation"));
    }
    let has_dc = drift_calibration.is_some();
    let mut enabled = has_dc;
    if cal_temp < 1e-6 && has_dc {
        enabled = false;
        log.push(format!("{name}: No temperature saved for eddy probe calibration, disabling temperature drift compensation."));
    }
    Ok(EddyDrift { name, cal_temp, max_valid_temp, dc_min_temp, drift_calibration, min_freq, enabled, log })
}

// temperature_probe.TemperatureProbe.__init__
#[optimize(size)]
pub fn temperature_probe_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Rc<TemperatureProbe>> {
    let name = config.get_name().to_string();
    p.lookup_object("gcode")?;
    let speed = config.getfloat("speed").none().above(0.).of()?;
    let horizontal_move_z = config.getfloat("horizontal_move_z").d(2.).above(0.).f()?;
    let resting_z = config.getfloat("resting_z").d(0.4).above(0.).f()?;
    let cal_pos = config.getfloatlist("calibration_position").none().count(3).val()?;
    let cal_pos = (!matches!(cal_pos, crate::PyVal::None)).then(|| crate::modules::probe::floats_of(&cal_pos));
    let cal_bed_temp = config.getfloat("calibration_bed_temp").none().above(50.).of()?;
    let cal_extruder_temp = config.getfloat("calibration_extruder_temp").none().above(50.).of()?;
    let cal_extruder_z = config.getfloat("extruder_heating_z").d(50.).above(0.).f()?;
    let smooth_time = config.getfloat("smooth_time").d(2.).above(0.).f()?;
    let min_temp = config.getfloat("min_temp").d(KELVIN_TO_CELSIUS).minval(KELVIN_TO_CELSIUS).f()?;
    let max_temp = config.getfloat("max_temp").d(99999999.9).above(min_temp).f()?;
    p.load_object(config, "heaters")?;
    let sensor = crate::modules::heaters::setup_sensor_shape(p, config)?;
    sensor.setup_minmax(min_temp, max_temp)?;
    crate::modules::heaters::register_sensor(p, config, None)?;
    // self.name.split(None, 1)[-1]
    let pname = match name.split_once(crate::py::isspace) {
        Some((_, rest)) => rest.trim_start_matches(crate::py::isspace).to_string(),
        None => name.clone(),
    };
    p.register_mux_command("TEMPERATURE_PROBE_CALIBRATE", "PROBE", pname.as_str())?;
    p.register_mux_command("TEMPERATURE_PROBE_ENABLE", "PROBE", pname.as_str())?;
    // Register Drift Compensation Helper with probe
    let full_probe_name = format!("probe_eddy_current {pname}");
    let mut drift = None;
    if config.has_section(&full_probe_name) {
        // pprobe = self.printer.load_object(config, full_probe_name);
        // EddyDriftCompensation(config, self); kiln-host registers it
        // with the probe (pprobe.register_drift_compensation)
        p.load_object(config, &full_probe_name)?;
        drift = Some(eddy_drift_config(config)?);
    }
    Ok(Rc::new(TemperatureProbe {
        name,
        pname,
        speed,
        horizontal_move_z,
        resting_z,
        cal_pos,
        cal_bed_temp,
        cal_extruder_temp,
        cal_extruder_z,
        smooth_time,
        min_temp,
        max_temp,
        sensor,
        drift,
    }))
}
