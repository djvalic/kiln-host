//! adc_temperature.py at runtime: PrinterADCtoTemperature (the MCU_adc
//! callback, setup_minmax's ADC sampling) and calc_temp of LinearVoltage
//! (AD5X's [adc_temperature ifs_raw_adc]) and LinearResistance. The
//! tables, LinearInterpolate's slopes and calc_adc are the config shape's
//! (kiln-config modules/heaters.rs).

use std::rc::Rc;

use kiln_config::modules::heaters::{Convert, LinearInterpolate, Sensor as SensorConfig};
use kiln_motion::py;

use crate::mcu_pins::McuAdc;

pub const SAMPLE_TIME: f64 = 0.001;
pub const SAMPLE_COUNT: i64 = 8;
pub const REPORT_TIME: f64 = 0.300;
pub const RANGE_CHECK_COUNT: i64 = 4;

// adc_temperature.LinearInterpolate.interpolate
#[optimize(size)]
pub fn interpolate(li: &LinearInterpolate, key: f64) -> Result<f64, String> {
    // bisect.bisect (bisect_right)
    let (mut lo, mut hi) = (0, li.keys.len());
    while lo < hi {
        let mid = (lo + hi) / 2;
        if key < li.keys[mid] {
            hi = mid;
        } else {
            lo = mid + 1;
        }
    }
    let Some(&(gain, offset)) = li.slopes.get(lo) else {
        return Err("IndexError: list index out of range".into());
    };
    Ok(key * gain + offset)
}

/// A sensor's adc_convert.calc_temp
#[optimize(size)]
pub fn calc_temp(convert: &Convert, adc: f64) -> Result<f64, String> {
    match convert {
        Convert::Thermistor { pullup, inline_resistor, c1, c2, c3 } => {
            super::thermistor::calc_temp(*pullup, *inline_resistor, *c1, *c2, *c3, adc)
        }
        // LinearVoltage: self.calc_temp = li.interpolate
        Convert::Linear(li) => interpolate(li, adc),
        // LinearResistance.calc_temp
        Convert::LinearResistance { pullup, li } => {
            let adc = py::max2(0.00001, py::min2(0.99999, adc));
            let r = pullup * adc / (1.0 - adc);
            interpolate(li, r)
        }
        Convert::None | Convert::Mcu { .. } | Convert::Host { .. } | Convert::Combined { .. } | Convert::Spi(_) | Convert::Bus(_) => Err("kiln-host: calc_temp of a sensor that is not ported".into()),
    }
}

/// PrinterADCtoTemperature: the converter and its MCU_adc
pub struct AdcSensor {
    pub convert: Convert,
    pub mcu_adc: Rc<McuAdc>,
    /// temperature_mcu: (base_temperature, slope) from mcu_identify, and
    /// setup_minmax's (min_temp, max_temp)
    pub mcu_cal: std::cell::Cell<(f64, f64)>,
    pub minmax: std::cell::Cell<(f64, f64)>,
}

impl AdcSensor {
    /// The runtime sensor of a config Sensor whose ADC kiln-host made
    /// (None: a sensor type not ported)
    #[optimize(size)]
    pub fn of(s: &SensorConfig) -> Option<AdcSensor> {
        let mcu_adc = s.runtime.clone()?.downcast::<McuAdc>().ok()?;
        if matches!(s.convert, Convert::None) {
            return None;
        }
        Some(AdcSensor {
            convert: s.convert.clone(),
            mcu_adc,
            mcu_cal: std::cell::Cell::new((0., 0.)),
            minmax: std::cell::Cell::new((0., 0.)),
        })
    }

    // PrinterADCtoTemperature.setup_minmax (its setup_adc_sample; the
    // config shape made the same calc_adc calls and their errors)
    #[optimize(size)]
    pub fn setup_minmax(&self, cfg: &SensorConfig, min_temp: f64, max_temp: f64) -> kiln_config::Result<()> {
        if let Convert::Mcu { .. } = cfg.convert {
            // PrinterTemperatureMCU.setup_minmax: kept for mcu_identify
            self.minmax.set((min_temp, max_temp));
            return Ok(());
        }
        let a = cfg.calc_adc(min_temp)?;
        let b = cfg.calc_adc(max_temp)?;
        // sorted(arange): b first only when b < a
        let (min_adc, max_adc) = if b < a { (b, a) } else { (a, b) };
        self.mcu_adc.setup_adc_sample(REPORT_TIME, SAMPLE_TIME, SAMPLE_COUNT, 1, min_adc, max_adc, RANGE_CHECK_COUNT);
        Ok(())
    }

    // PrinterADCtoTemperature.adc_callback: (read_time, temp) for the
    // temperature callback
    #[optimize(size)]
    pub fn adc_callback(&self, samples: &[(f64, f64)]) -> Result<(f64, f64), String> {
        let (read_time, read_value) = *samples.last().ok_or("IndexError: list index out of range")?;
        let temp = if let Convert::Mcu { .. } = self.convert {
            // PrinterTemperatureMCU.adc_callback
            let (base, slope) = self.mcu_cal.get();
            base + read_value * slope
        } else {
            calc_temp(&self.convert, read_value)?
        };
        Ok((read_time + SAMPLE_COUNT as f64 * SAMPLE_TIME, temp))
    }
}

/// temperature_mcu's debug_read query
const DEBUG_READ: &str = "debug_read order=%c addr=%u";

/// calc_base(temp, adc): temp - adc * slope
#[optimize(size)]
fn calc_base(temp: f64, adc: f64, slope: f64) -> f64 {
    temp - adc * slope
}

// Python float division (ZeroDivisionError as klippy's exception)
#[optimize(size)]
fn fdiv(a: f64, b: f64) -> kiln_config::Result<f64> {
    if b == 0. {
        return Err(kiln_config::Error::internal("ZeroDivisionError", "float division by zero"));
    }
    Ok(a / b)
}

impl crate::printer::Host {
    /// PrinterTemperatureMCU.read16 / read32 (debug_read order 1 / 2)
    #[optimize(size)]
    fn temperature_mcu_read(&mut self, mcu_i: usize, order: i64, addr: i64) -> kiln_config::Result<f64> {
        let m = super::live_m::mcu_of(self, mcu_i);
        let cmd = super::live_m::encode(&m, DEBUG_READ, &[order, addr]).map_err(|e| kiln_config::Error::internal("error", e))?;
        let p = super::live_m::query(self, mcu_i, vec![cmd], "debug_result", None, None, 0, 0).map_err(|e| kiln_config::Error::internal("error", e))?;
        Ok(p.int("val").unwrap_or(0) as f64)
    }

    /// handle_mcu_identify's cfg_funcs: (base_temperature, slope) for the
    /// MCU type (the first prefix that matches, '' config_unknown)
    #[optimize(size)]
    fn temperature_mcu_config(&mut self, mcu_i: usize, mcu_type: &str) -> kiln_config::Result<(f64, f64)> {
        let t = mcu_type;
        let k = |slope: f64, temp: f64, adc: f64| Ok((calc_base(temp, adc, slope), slope));
        // config_stm32f4 (and f0x2's addresses)
        let f4 = |h: &mut Self, a1: i64, a2: i64| -> kiln_config::Result<(f64, f64)> {
            let cal_adc_30 = h.temperature_mcu_read(mcu_i, 1, a1)? / 4095.;
            let cal_adc_110 = h.temperature_mcu_read(mcu_i, 1, a2)? / 4095.;
            let slope = fdiv(110. - 30., cal_adc_110 - cal_adc_30)?;
            Ok((calc_base(30., cal_adc_30, slope), slope))
        };
        // config_samd21 (and samd51's address)
        let samd = |h: &mut Self, addr: i64| -> kiln_config::Result<(f64, f64)> {
            let get1v = |val: i64| {
                let val = if val & 0x80 != 0 { 0x100 - val } else { val };
                1. - val as f64 / 1000.
            };
            let cal1 = h.temperature_mcu_read(mcu_i, 2, addr)? as i64;
            let cal2 = h.temperature_mcu_read(mcu_i, 2, addr + 4)? as i64;
            let room_temp = (cal1 & 0xff) as f64 + ((cal1 >> 8) & 0xf) as f64 / 10.;
            let hot_temp = ((cal1 >> 12) & 0xff) as f64 + ((cal1 >> 20) & 0xf) as f64 / 10.;
            let room_1v = get1v((cal1 >> 24) & 0xff);
            let hot_1v = get1v(cal2 & 0xff);
            let room_adc = ((cal2 >> 8) & 0xfff) as f64 * room_1v / (3.3 * 4095.);
            let hot_adc = ((cal2 >> 20) & 0xfff) as f64 * hot_1v / (3.3 * 4095.);
            let slope = fdiv(hot_temp - room_temp, hot_adc - room_adc)?;
            Ok((calc_base(room_temp, room_adc, slope), slope))
        };
        // config_stm32g0 (also g4, l4)
        let g0 = |h: &mut Self| -> kiln_config::Result<(f64, f64)> {
            let cal_adc_30 = h.temperature_mcu_read(mcu_i, 1, 0x1FFF75A8)? * 3.0 / (3.3 * 4095.);
            let cal_adc_130 = h.temperature_mcu_read(mcu_i, 1, 0x1FFF75CA)? * 3.0 / (3.3 * 4095.);
            let slope = fdiv(130. - 30., cal_adc_130 - cal_adc_30)?;
            Ok((calc_base(30., cal_adc_30, slope), slope))
        };
        // config_stm32h723 / config_stm32h7
        let h7 = |h: &mut Self, div: f64, hot: f64| -> kiln_config::Result<(f64, f64)> {
            let cal_adc_30 = h.temperature_mcu_read(mcu_i, 1, 0x1FF1E820)? / div;
            let cal_adc_hot = h.temperature_mcu_read(mcu_i, 1, 0x1FF1E840)? / div;
            let slope = fdiv(hot - 30., cal_adc_hot - cal_adc_30)?;
            Ok((calc_base(30., cal_adc_30, slope), slope))
        };
        if t.starts_with("rp2") {
            k(3.3 / -0.001721, 27., 0.706 / 3.3)
        } else if t.starts_with("sam3") {
            k(3.3 / 0.002650, 27., 0.8 / 3.3)
        } else if t.starts_with("sam4") {
            k(3.3 / 0.004700, 27., 1.44 / 3.3)
        } else if t.starts_with("same70") {
            k(3.3 / 0.002330, 25., 0.72 / 3.3)
        } else if t.starts_with("samd21") {
            samd(self, 0x00806030)
        } else if t.starts_with("samd51") || t.starts_with("same5") {
            samd(self, 0x00800100)
        } else if t.starts_with("stm32f1") {
            k(3.3 / -0.004300, 25., 1.43 / 3.3)
        } else if t.starts_with("stm32f2") {
            k(3.3 / 0.002500, 25., 0.76 / 3.3)
        } else if t.starts_with("stm32f4") {
            f4(self, 0x1FFF7A2C, 0x1FFF7A2E)
        } else if t.starts_with("stm32f042") || (!t.starts_with("stm32f070") && t.starts_with("stm32f072")) {
            f4(self, 0x1FFFF7B8, 0x1FFFF7C2)
        } else if t.starts_with("stm32f070") {
            // config_stm32f070
            let slope = 3.3 / -0.004300;
            let cal_adc_30 = self.temperature_mcu_read(mcu_i, 1, 0x1FFFF7B8)? / 4095.;
            Ok((calc_base(30., cal_adc_30, slope), slope))
        } else if t.starts_with("stm32g0") || t.starts_with("stm32g4") || t.starts_with("stm32l4") {
            g0(self)
        } else if t.starts_with("stm32h723") {
            h7(self, 4095., 130.)
        } else if t.starts_with("stm32h7") {
            h7(self, 65535., 110.)
        } else {
            // config_unknown
            Err(kiln_config::Error::config(format!("MCU temperature not supported on {mcu_type}")))
        }
    }

    // temperature_mcu.PrinterTemperatureMCU.handle_mcu_identify: the
    // MCU's calibration by its type (the AD5X's boards are stm32f103:
    // config_stm32f1; stage 17: every type of cfg_funcs, with debug_read
    // for those whose factory calibration is in the chip, e.g. an EBB42's
    // stm32g0b1)
    #[optimize(size)]
    pub fn temperature_mcu_identify(&mut self, i: usize) -> kiln_config::Result<()> {
        let Some(s) = self.pkg_h.sensors[i].sensor.adc() else { return Ok(()) };
        let Convert::Mcu { temp1, adc1, temp2, adc2 } = s.convert.clone() else { return Ok(()) };
        let mcu_i = s.mcu_adc.mcu;
        let mcu_type = self.parsers.get(mcu_i).and_then(|p| p.get_constant("MCU").ok()).unwrap_or_default();
        let mcu_name = self.w.borrow().mcus[mcu_i].name.clone();
        // self.debug_read_cmd = mcu.lookup_query_command(...)
        if let Some(m) = self.w.borrow().mcus[mcu_i].mcu.clone() {
            let mp = m.serial.get_msgparser();
            for f in [DEBUG_READ, "debug_result val=%u"] {
                mp.lookup_command(f).map_err(|e| kiln_config::Error::internal("error", e.0))?;
            }
        }
        let (base, slope) = self.temperature_mcu_config(mcu_i, &mcu_type)?;
        let (mut base, mut slope) = (base, slope);        kiln_serial::log::info(&format!(
            "mcu_temperature '{mcu_name}' nominal base={} slope={}",
            py::fmt_f(base, 6),
            py::fmt_f(slope, 6)
        ));
        // Setup manual base/slope override
        if let (Some(t1), Some(a1)) = (temp1, adc1) {
            if let (Some(t2), Some(a2)) = (temp2, adc2) {
                if a2 - a1 == 0. {
                    return Err(kiln_config::Error::internal("error", "ZeroDivisionError: division by zero"));
                }
                slope = (t2 - t1) / (a2 - a1);
            }
            base = t1 - a1 * slope;
        }
        let Some(s) = self.pkg_h.sensors[i].sensor.adc() else { return Ok(()) };
        s.mcu_cal.set((base, slope));
        // Setup min/max checks: calc_adc = (temp - base) / slope
        let (min_t, max_t) = s.minmax.get();
        let a = (min_t - base) / slope;
        let b = (max_t - base) / slope;
        let (min_adc, max_adc) = if b < a { (b, a) } else { (a, b) };
        s.mcu_adc.setup_adc_sample(REPORT_TIME, SAMPLE_TIME, SAMPLE_COUNT, 1, min_adc, max_adc, RANGE_CHECK_COUNT);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[optimize(size)]
    fn interpolate_bisect() {
        // ifs_raw_adc: (0 V, 0) .. (5 V, 4095) at adc_voltage 5
        let li = LinearInterpolate { keys: vec![1.0, 9999999999999.0], slopes: vec![(4095.0, 0.0), (4095.0, 0.0)] };
        assert_eq!(interpolate(&li, 0.5).unwrap(), 2047.5);
        assert_eq!(interpolate(&li, 1.0).unwrap(), 4095.0);
        assert!(interpolate(&li, f64::NAN).is_err());
    }
}
