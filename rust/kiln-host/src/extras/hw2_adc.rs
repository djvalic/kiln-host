//! Batch hw2's ADC chips: adc_scaled.py (PrinterADCScaled, its vref and
//! vssa readings smoothed, MCU_scaled_adc's scaling in mcu_pins.rs's
//! McuAdc::report) and ads1x1x.py (ADS1X1X_chip and ADS1X1X_pin: an
//! I2C ADC sampled on reactor timers with blocking reads; a pin is an
//! McuAdc without an MCU object, so the thermistor code is the same).
//!
//! The config reads are kiln-config's (modules/hw2.rs).

use std::cell::{Cell, RefCell};
use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::core::McuPin;
use kiln_config::modules::hw2::{self as shw2, AdsPin, ScaledAdcPin};
use kiln_config::printer::{Object, Printer};
use kiln_config::Result;

use kiln_motion::py;
use kiln_reactor::NOW;
use kiln_serial::log;

use super::bus::McuI2c;
use crate::load;
use crate::mcu_pins::{AdcScale, McuAdc};
use crate::printer::Host;

#[optimize(size)]
fn push_raw(p: &Printer, name: String, adc: Rc<McuAdc>) {
    load::build(p).borrow_mut().x.pkg_hw2.raw_adcs.push((name, adc));
}

// adc_scaled.load_config_prefix (PrinterADCScaled.__init__: the vref and
// vssa MCU_adc with their callbacks, made where _config_pin makes them)
#[optimize(size)]
pub fn adc_scaled_load(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let mut marks = load::gen_marks(p);
    let c = shw2::adc_scaled_config(p, config)?;
    let mcu = load::mcu_index(p, &c.mcu.name)?;
    let scale = Rc::new(AdcScale {
        last_vref: (0., 0.).into(),
        last_vssa: (0., 0.).into(),
        inv_smooth_time: 1. / c.smooth_time,
    });
    for (obj, vssa, what) in [(&c.vref, false, "vref"), (&c.vssa, true, "vssa")] {
        let pin = obj.downcast_ref::<McuPin>().map(|m| m.pin.clone()).unwrap_or_default();
        let adc = McuAdc::new(mcu, &pin);
        let sc = scale.clone();
        adc.setup_adc_callback(Rc::new(move |_, samples| sc.update(vssa, samples)));
        adc.setup_adc_sample(shw2::ADC_SCALED_REPORT_TIME, shw2::ADC_SCALED_SAMPLE_TIME, shw2::ADC_SCALED_SAMPLE_COUNT, 1, 0., 1., 0);
        load::register_gen_at(p, mcu, &mut marks, adc.clone());
        push_raw(p, format!("{}:{what}", c.name), adc);
    }
    *c.runtime.borrow_mut() = Some(scale);
    Ok(c)
}

/// MCU_scaled_adc.__init__'s MCU_adc (the heaters' setup_pin hook): the
/// MCU_adc of the pin with the chip's scaling
#[optimize(size)]
pub fn scaled_setup_pin(p: &mut Printer, sp: &ScaledAdcPin) -> Result<Option<Rc<McuAdc>>> {
    let Some(mp) = sp.mcu_pin() else { return Ok(None) };
    let Some(scale) = sp.chip.runtime.borrow().clone().and_then(|o| o.downcast::<AdcScale>().ok()) else { return Ok(None) };
    let mcu = load::mcu_index(p, &mp.mcu)?;
    let adc = McuAdc::new(mcu, &mp.pin);
    let _ = adc.scale.set(scale);
    load::register_gen(p, mcu, adc.clone());
    push_raw(p, format!("{}:{}", sp.chip.name, mp.pin), adc.clone());
    Ok(Some(adc))
}

// ----------------------------------------------------------------------
// ads1x1x.py
// ----------------------------------------------------------------------

/// ads1x1x.ADS1X1X_chip at runtime
pub struct AdsRt {
    pub name: String,
    pub chip: i64,
    pub pga: i64,
    pub adc_voltage: f64,
    pub mcu: usize,
    pub i2c: Rc<McuI2c>,
    pub mutex: kiln_reactor::Mutex,
    /// self._pins' values in insertion order
    pub pins: RefCell<Vec<AdsPinRt>>,
    /// self.delay (set by handle_report_time_update)
    pub delay: Cell<f64>,
}

/// ads1x1x.ADS1X1X_pin at runtime: setup_adc_sample's values and the
/// callback are its McuAdc's
pub struct AdsPinRt {
    pub adc: Rc<McuAdc>,
    pub pcfg: Cell<i64>,
    pub invalid_count: Cell<i64>,
}

/// ads1x1x.isADS101X
#[optimize(size)]
fn is_ads101x(chip: i64) -> bool {
    matches!(chip, 3..=5)
}

/// ADS101X_SAMPLES_PER_SECOND / ADS111X_SAMPLES_PER_SECOND sorted by rate
const ADS101X_RATES: [(i64, i64); 7] = [(128, 0x00), (250, 0x20), (490, 0x40), (920, 0x60), (1600, 0x80), (2400, 0xa0), (3300, 0xc0)];
const ADS111X_RATES: [(i64, i64); 8] = [(8, 0x00), (16, 0x20), (32, 0x40), (64, 0x60), (128, 0x80), (250, 0xa0), (475, 0xc0), (860, 0xe0)];

/// ADS1X1X_PGA_VALUE
#[optimize(size)]
fn pga_value(pga: i64) -> f64 {
    match pga {
        0x0000 => 6.144,
        0x0200 => 4.096,
        0x0400 => 2.048,
        0x0600 => 1.024,
        0x0800 => 0.512,
        _ => 0.256,
    }
}

impl AdsRt {
    // ADS1X1X_chip.calculate_sample_rate
    #[optimize(size)]
    fn calculate_sample_rate(&self) -> (i64, i64) {
        let pins = self.pins.borrow();
        let pin_count = pins.len() as f64;
        let mut lowest_report_time = 1.;
        for pin in pins.iter() {
            lowest_report_time = py::min2(lowest_report_time, pin.adc.report_time.get());
        }
        let sample_rate = 1. / lowest_report_time * pin_count;
        let rates: &[(i64, i64)] = if is_ads101x(self.chip) { &ADS101X_RATES } else { &ADS111X_RATES };
        for &(rate_number, bits) in rates {
            if sample_rate <= rate_number as f64 {
                return (rate_number, bits);
            }
        }
        log::warning(&format!("ADS1X1X: requested sample rate {} is higher than supported by {}.", py::repr(sample_rate), self.name));
        *rates.last().unwrap()
    }

    // ADS1X1X_chip.handle_report_time_update
    #[optimize(size)]
    fn handle_report_time_update(&self) {
        let (sample_rate, sample_rate_bits) = self.calculate_sample_rate();
        for pin in self.pins.borrow().iter() {
            pin.pcfg.set((pin.pcfg.get() & !0x00E0) | (sample_rate_bits & 0x00E0));
        }
        self.delay.set(1. / sample_rate as f64);
    }
}

// ads1x1x.load_config_prefix (ADS1X1X_chip.__init__)
#[optimize(size)]
pub fn ads1x1x_load(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let c = shw2::ads1x1x_config(p, config)?;
    let bus = c.bus.borrow().clone().expect("ads1x1x bus");
    let mcu = load::mcu_index(p, &bus.chip_name)?;
    let i2c = Rc::new(McuI2c::new(mcu, &bus));
    load::register_gen(p, mcu, i2c.clone());
    let mutex = load::build(p).borrow().reactor.mutex(false);
    let rt = Rc::new(AdsRt {
        name: c.name.clone(),
        chip: c.chip,
        pga: c.pga.get(),
        adc_voltage: c.adc_voltage.get(),
        mcu,
        i2c,
        mutex,
        pins: RefCell::new(Vec::new()),
        delay: Cell::new(0.),
    });
    *c.runtime.borrow_mut() = Some(rt.clone());
    let i = {
        let b = load::build(p);
        let mut b = b.borrow_mut();
        b.x.pkg_hw2.ads.push(rt);
        b.x.pkg_hw2.ads.len() - 1
    };
    // ADS1X1X_chip._handle_connect
    load::on_with(p, "klippy:connect", move |h, _| {
        let rt = h.pkg_hw2.ads[i].clone();
        if let Err((ty, m)) = rt.i2c.i2c_write(h, &[0x06, 0x00, 0x00], 0) {
            log::exception("ADS1X1X: error while resetting device", ty, &m);
        }
        Ok(())
    });
    Ok(c)
}

/// ADS1X1X_chip.setup_pin's ADS1X1X_pin (the heaters' setup_pin hook):
/// an McuAdc without an MCU object, sampled by the chip
#[optimize(size)]
pub fn ads_setup_pin(p: &mut Printer, ap: &AdsPin) -> Result<Option<Rc<McuAdc>>> {
    let Some(rt) = ap.chip.runtime.borrow().clone().and_then(|o| o.downcast::<AdsRt>().ok()) else { return Ok(None) };
    let adc = McuAdc::new(rt.mcu, &ap.pin);
    let weak = Rc::downgrade(&rt);
    let _ = adc.chip_hook.set(Rc::new(move || {
        if let Some(rt) = weak.upgrade() {
            rt.handle_report_time_update();
        }
    }));
    let j = rt.pins.borrow().len();
    rt.pins.borrow_mut().push(AdsPinRt { adc: adc.clone(), pcfg: Cell::new(ap.pcfg), invalid_count: Cell::new(0) });
    let i = load::build(p).borrow().x.pkg_hw2.ads.iter().position(|r| Rc::ptr_eq(r, &rt)).expect("ads1x1x chip");
    // ADS1X1X_pin._handle_connect
    load::on_with(p, "klippy:connect", move |h, _| {
        h.reactor.register_timer("_ads_process_sample", Rc::new(move |h: &mut Host, et| h.ads_process_sample(i, j, et)), NOW);
        Ok(())
    });
    Ok(Some(adc))
}

/// A Python exception (type, text)
type PyErr = (&'static str, String);

impl Host {
    #[optimize(size)]
    fn ads_pause(&mut self, delay: f64) {
        let t = self.monotonic() + delay;
        self.pause(t);
    }

    // ADS1X1X_chip._read_register
    #[optimize(size)]
    fn ads_read_register(&mut self, rt: &AdsRt, reg: u8) -> std::result::Result<i64, PyErr> {
        let params = rt.i2c.i2c_read(self, &[reg], 2, true)?;
        let Some(buff) = params else {
            return Err(("TypeError", "'NoneType' object is not subscriptable".into()));
        };
        if buff.len() < 2 {
            return Err(("IndexError", "bytearray index out of range".into()));
        }
        Ok((buff[0] as i64) << 8 | buff[1] as i64)
    }

    // ADS1X1X_chip._write_register
    #[optimize(size)]
    fn ads_write_register(&mut self, rt: &AdsRt, reg: u8, data: i64) -> std::result::Result<(), PyErr> {
        let d = [reg, ((data >> 8) & 0xFF) as u8, (data & 0xFF) as u8];
        rt.i2c.i2c_write(self, &d, 0)
    }

    // ADS1X1X_chip.sample's body inside the mutex (None: a timeout or an
    // exception, logged)
    #[optimize(size)]
    fn ads_sample_locked(&mut self, rt: &AdsRt, pcfg: i64) -> std::result::Result<Option<i64>, PyErr> {
        self.ads_write_register(rt, 0x01, pcfg)?;
        let delay = rt.delay.get();
        self.ads_pause(delay);
        let start_time = self.monotonic();
        // is_ready: the OS bit of CONFIG
        while self.ads_read_register(rt, 0x01)? & 0x8000 != 0x8000 {
            self.ads_pause(0.001);
            // if we waited twice the expected time, mark this an error
            if start_time + delay < self.monotonic() {
                log::warning("ADS1X1X: timeout during sampling");
                return Ok(None);
            }
        }
        self.ads_read_register(rt, 0x00).map(Some)
    }

    // ADS1X1X_chip.sample
    #[optimize(size)]
    fn ads_sample(&mut self, rt: &AdsRt, pcfg: i64) -> Option<i64> {
        let m = rt.mutex.clone();
        if let Err(e) = m.lock(self) {
            crate::printer::not_ported_pause_pub(&e);
        }
        let r = match self.ads_sample_locked(rt, pcfg) {
            Ok(v) => v,
            Err((ty, msg)) => {
                log::exception(&format!("ADS1X1X: error while sampling: {msg}"), ty, &msg);
                None
            }
        };
        m.unlock();
        r
    }

    // ADS1X1X_pin.check_invalid
    #[optimize(size)]
    fn ads_check_invalid(&mut self, pin: &AdsPinRt) {
        if pin.invalid_count.get() > pin.adc.range_check_count.get() {
            self.invoke_shutdown("ADS1X1X temperature check failed");
        }
    }

    // ADS1X1X_pin._process_sample
    #[optimize(size)]
    pub fn ads_process_sample(&mut self, i: usize, j: usize, eventtime: f64) -> f64 {
        let rt = self.pkg_hw2.ads[i].clone();
        let (adc, pcfg) = {
            let pins = rt.pins.borrow();
            (pins[j].adc.clone(), pins[j].pcfg.get())
        };
        let sample = self.ads_sample(&rt, pcfg);
        let pins = rt.pins.borrow();
        let pin = &pins[j];
        match sample {
            Some(mut sample) => {
                // The sample is encoded in the top 12 or full 16 bits
                let mut target_value = if is_ads101x(rt.chip) {
                    sample >>= 4;
                    sample as f64 / 2047.0
                } else {
                    sample as f64 / 32767.0
                };
                target_value *= pga_value(rt.pga) / rt.adc_voltage;
                if target_value > adc.max_sample.get() || target_value < adc.min_sample.get() {
                    pin.invalid_count.set(pin.invalid_count.get() + 1);
                    log::warning("ADS1X1X: temperature outside range");
                    self.ads_check_invalid(pin);
                } else {
                    pin.invalid_count.set(0);
                }
                // Publish result
                let systime = self.monotonic();
                let measured_time = self.pkg_h.estimated_print_time_of(rt.mcu, systime);
                drop(pins);
                let _ = adc.report(self, &[(measured_time, target_value)]);
            }
            None => {
                pin.invalid_count.set(pin.invalid_count.get() + 1);
                self.ads_check_invalid(pin);
            }
        }
        eventtime + adc.report_time.get()
    }
}
