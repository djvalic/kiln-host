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
        Convert::None => Err("kiln-host: calc_temp of a sensor that is not ported".into()),
    }
}

/// PrinterADCtoTemperature: the converter and its MCU_adc
pub struct AdcSensor {
    pub convert: Convert,
    pub mcu_adc: Rc<McuAdc>,
}

impl AdcSensor {
    /// The runtime sensor of a config Sensor whose ADC kiln-host made
    /// (None: a sensor type not ported)
    pub fn of(s: &SensorConfig) -> Option<AdcSensor> {
        let mcu_adc = s.runtime.clone()?.downcast::<McuAdc>().ok()?;
        if matches!(s.convert, Convert::None) {
            return None;
        }
        Some(AdcSensor { convert: s.convert.clone(), mcu_adc })
    }

    // PrinterADCtoTemperature.setup_minmax (its setup_adc_sample; the
    // config shape made the same calc_adc calls and their errors)
    pub fn setup_minmax(&self, cfg: &SensorConfig, min_temp: f64, max_temp: f64) -> kiln_config::Result<()> {
        let a = cfg.calc_adc(min_temp)?;
        let b = cfg.calc_adc(max_temp)?;
        // sorted(arange): b first only when b < a
        let (min_adc, max_adc) = if b < a { (b, a) } else { (a, b) };
        self.mcu_adc.setup_adc_sample(REPORT_TIME, SAMPLE_TIME, SAMPLE_COUNT, 1, min_adc, max_adc, RANGE_CHECK_COUNT);
        Ok(())
    }

    // PrinterADCtoTemperature.adc_callback: (read_time, temp) for the
    // temperature callback
    pub fn adc_callback(&self, samples: &[(f64, f64)]) -> Result<(f64, f64), String> {
        let (read_time, read_value) = *samples.last().ok_or("IndexError: list index out of range")?;
        let temp = calc_temp(&self.convert, read_value)?;
        Ok((read_time + SAMPLE_COUNT as f64 * SAMPLE_TIME, temp))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interpolate_bisect() {
        // ifs_raw_adc: (0 V, 0) .. (5 V, 4095) at adc_voltage 5
        let li = LinearInterpolate { keys: vec![1.0, 9999999999999.0], slopes: vec![(4095.0, 0.0), (4095.0, 0.0)] };
        assert_eq!(interpolate(&li, 0.5).unwrap(), 2047.5);
        assert_eq!(interpolate(&li, 1.0).unwrap(), 4095.0);
        assert!(interpolate(&li, f64::NAN).is_err());
    }
}
