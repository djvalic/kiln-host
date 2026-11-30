//! thermistor.py at runtime: Thermistor.calc_temp (Steinhart-Hart, beta
//! as c3 = 0). The coefficients and calc_adc are the config shape's
//! (kiln-config modules/heaters.rs printer_thermistor), the sensor
//! factories too ([thermistor NAME] and klippy's temperature_sensors.cfg,
//! e.g. Generic 3950).
//!
//! The math functions are glibc's libm, as CPython's math.log and float
//! `**` call log() and pow() (black_box: LLVM must not fold or expand
//! them).

use std::hint::black_box;

pub const KELVIN_TO_CELSIUS: f64 = -273.15;

unsafe extern "C" {
    fn log(x: f64) -> f64;
    fn pow(x: f64, y: f64) -> f64;
}

/// math.log(x): ValueError for x <= 0 (CPython's text)
pub fn py_log(x: f64) -> Result<f64, String> {
    if x > 0.0 {
        return Ok(unsafe { log(black_box(x)) });
    }
    if x.is_nan() {
        return Ok(x);
    }
    Err(format!("ValueError: expected a positive input, got {}", kiln_motion::py::repr(x)))
}

/// float `x**y` with a float result (CPython float_pow: libm pow; the
/// operands here are finite or nan, no domain error is reachable for an
/// integer exponent)
pub fn py_pow(x: f64, y: f64) -> f64 {
    unsafe { pow(black_box(x), black_box(y)) }
}

// thermistor.Thermistor.calc_temp
pub fn calc_temp(pullup: f64, inline_resistor: f64, c1: f64, c2: f64, c3: f64, adc: f64) -> Result<f64, String> {
    // Calculate temperature from adc
    let adc = kiln_motion::py::max2(0.00001, kiln_motion::py::min2(0.99999, adc));
    let r = pullup * adc / (1.0 - adc);
    let ln_r = py_log(r - inline_resistor)?;
    let inv_t = c1 + c2 * ln_r + c3 * py_pow(ln_r, 3.0);
    if inv_t == 0.0 {
        return Err("ZeroDivisionError: float division by zero".into());
    }
    Ok(1.0 / inv_t + KELVIN_TO_CELSIUS)
}

#[cfg(test)]
mod tests {
    use super::*;

    unsafe extern "C" {
        fn exp(x: f64) -> f64;
    }

    // glibc's log, pow(x, 3.) and exp over the thermistor range and over
    // spread doubles: digests to compare between builds (x86-64 and the
    // MIPS build under qemu): cargo test libm_digest -- --ignored --nocapture
    #[test]
    #[ignore]
    fn libm_digest() {
        let fnv = |h: &mut u64, x: f64| {
            for b in x.to_bits().to_le_bytes() {
                *h = (*h ^ b as u64).wrapping_mul(0x100000001b3);
            }
        };
        let (mut hl, mut hp, mut he) = (0xcbf29ce484222325u64, 0xcbf29ce484222325u64, 0xcbf29ce484222325u64);
        let n = 2_000_000;
        for i in 1..n {
            // calc_temp's r over the ADC range, its ln and ln**3
            let adc = i as f64 / n as f64;
            let r = 4700. * adc / (1.0 - adc);
            let l = py_log(r).unwrap();
            fnv(&mut hl, l);
            fnv(&mut hp, py_pow(l, 3.0));
            fnv(&mut he, unsafe { exp(black_box(l)) });
        }
        let mut x = 0x9e3779b97f4a7c15u64;
        for _ in 0..2_000_000 {
            // xorshift: positive doubles between 1e-300 and 1e300
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            let v = f64::from_bits((x >> 2) | 0x0010000000000000) % 1e300 + 1e-300;
            fnv(&mut hl, py_log(v).unwrap());
            let e = (x >> 11) as f64 / (1u64 << 53) as f64 * 1400. - 700.;
            fnv(&mut he, unsafe { exp(black_box(e)) });
            fnv(&mut hp, py_pow(v.ln(), 3.0));
        }
        println!("libm digest: log {hl:016x} pow3 {hp:016x} exp {he:016x}");
        // KILN_LIBM_DUMP=FILE: every thermistor-range value as hex lines
        if let Ok(path) = std::env::var("KILN_LIBM_DUMP") {
            use std::io::Write;
            let mut f = std::io::BufWriter::new(std::fs::File::create(path).unwrap());
            for i in 1..n {
                let adc = i as f64 / n as f64;
                let r = 4700. * adc / (1.0 - adc);
                let l = py_log(r).unwrap();
                let e = unsafe { exp(black_box(l)) };
                writeln!(f, "{i} {:016x} {:016x} {:016x} {:016x}", r.to_bits(), l.to_bits(), py_pow(l, 3.0).to_bits(), e.to_bits()).unwrap();
            }
        }
    }

    #[test]
    fn errors() {
        assert_eq!(py_log(0.0).unwrap_err(), "ValueError: expected a positive input, got 0.0");
        assert!(py_log(f64::NAN).unwrap().is_nan());
        // inline resistor above the resistance: math.log of a negative
        assert!(calc_temp(4700., 1e9, 0., 0., 0., 0.5).unwrap_err().starts_with("ValueError: expected a positive input, got -"));
    }
}
