//! Batch hw: extras/probe_eddy_current.py with ldc1612.py and the
//! trigger_analog.py objects it makes (PrinterEddyProbe.__init__'s config
//! reads, commands and objects in klippy's order). kiln-host's
//! eddy.rs runs it. Next to Kiln's [probe] (ad5x.cfg) klippy stops at
//! "gcode command Z_OFFSET_APPLY_PROBE already registered".

use std::rc::Rc;

use crate::configfile::{Choices, ConfigWrapper};
use crate::error::{Error, Result};
use crate::modules::probe::{homing_via_probe_helper, lookup_minimum_z, mcu_i2c_from_config, probe_command_helper, probe_parameter_helper, BusConfig, ProbeParams};
use crate::printer::{Printer, Registry};
use crate::py::PyVal;

#[optimize(size)]
pub fn register(r: &mut Registry) {
    r.register("probe_eddy_current", crate::modules::lcp(|p, c| {
        let o: crate::printer::Object = Rc::new(eddy_config(p, c)?);
        p.add_object("probe", o.clone())?;
        // Register tap as a manual probe provider
        p.load_object(c, "manual_probe")?;
        Ok(o)
    }));
}

/// ldc1612.DEFAULT_LDC1612_FREQ, DRIVECUR, LDC1612_ADDR
const DEFAULT_LDC1612_FREQ: i64 = 12000000;
const DRIVECUR: i64 = 15;
const LDC1612_ADDR: i64 = 0x2a;

/// ldc1612.LDC1612 (the config values)
#[derive(Clone, Debug)]
pub struct Ldc1612 {
    /// config.get_name().split()[-1]
    pub name: String,
    pub bus: BusConfig,
    pub clock_freq: i64,
    pub sensor_div: i64,
    pub freq_conv: f64,
    /// DriveCurrentCalibrate.drive_cur
    pub drive_cur: i64,
    /// intb_pin's pin on the chip's MCU
    pub intb_pin: Option<String>,
}

/// probe_eddy_current.PrinterEddyProbe (the config values)
pub struct EddyProbe {
    /// EddyCalibration's cal_freqs, cal_zpos (sorted by frequency)
    pub cal_freqs: Vec<f64>,
    pub cal_zpos: Vec<f64>,
    pub sensor: Ldc1612,
    pub x_offset: f64,
    pub y_offset: f64,
    pub params: ProbeParams,
    pub descend_z: f64,
    pub z_min_position: f64,
    pub tap_z_offset: f64,
    pub tap_threshold: f64,
}

// EddyCalibration.__init__: [list(map(float, d.strip().split(':', 1)))
// for d in cal.split(',')], sorted by (freq, z)
#[optimize(size)]
fn parse_calibrate(cal: &str) -> Result<(Vec<f64>, Vec<f64>)> {
    let mut pairs = Vec::new();
    for d in cal.split(',') {
        let mut vals = Vec::new();
        for v in kiln_motion::py::strip(d).splitn(2, ':') {
            let Ok(f) = kiln_motion::py::parse_float(v) else {
                return Err(Error::not_ported("a probe_eddy_current calibrate entry that is not a number (klippy's ValueError)"));
            };
            vals.push(f);
        }
        if vals.len() != 2 {
            return Err(Error::not_ported("a probe_eddy_current calibrate entry without z:freq (klippy's IndexError)"));
        }
        pairs.push((vals[1], vals[0]));
    }
    // sorted() of (freq, z) tuples: by freq, then z
    kiln_py::sort_float_pairs(&mut pairs);
    Ok((pairs.iter().map(|c| c.0).collect(), pairs.iter().map(|c| c.1).collect()))
}

// ldc1612.LDC1612.__init__ (with DriveCurrentCalibrate)
#[optimize(size)]
fn ldc1612_config(p: &mut Printer, config: &ConfigWrapper, cal_freqs: &[f64]) -> Result<Ldc1612> {
    let name = kiln_motion::py::split(config.get_name()).last().unwrap().to_string();
    // DriveCurrentCalibrate.__init__
    let drive_cur = config.getint("reg_drive_current").d(DRIVECUR).minval(0).maxval(31).i()?;
    p.lookup_object("gcode")?;
    p.register_mux_command("LDC_CALIBRATE_DRIVE_CURRENT", "CHIP", name.as_str())?;
    let bus = mcu_i2c_from_config(p, config, Some(LDC1612_ADDR), 400000)?;
    let clock_freq = config.getint("frequency").d(DEFAULT_LDC1612_FREQ).minval(2000000).maxval(40000000).i()?;
    // Determine sensor divider (want 4*max_hz < clock_ref)
    let max_hz = config.getfloat("max_sensor_hz").d(5000000.).minval(3000000.).maxval(20000000.).f()?;
    let sensor_div = (4. * max_hz / clock_freq as f64).ceil() as i64;
    let freq_conv = (clock_freq * sensor_div) as f64 / (1i64 << 28) as f64;
    if !cal_freqs.is_empty() {
        let mx = kiln_motion::py::max_of(cal_freqs);
        if mx > max_hz {
            p.shared.runtime_warning(&format!("ldc1612 {name}: Should set 'max_sensor_hz' to at least {}", mx.ceil() as i64));
        }
    }
    // Configure intb and mcu object
    let mut intb_pin = None;
    if !config.get("intb_pin").none().val()?.is_none() {
        let desc = config.get("intb_pin").s()?;
        let pin_params = p.lookup_pin(&desc, false, false, None)?;
        if pin_params.chip_name != bus.chip_name {
            return Err(Error::config("ldc1612 intb_pin must be on same mcu"));
        }
        crate::connect_checks::add_config_cmd(&*pin_params.chip, format!("config_ldc1612_with_intb intb_pin={}", pin_params.pin));
        intb_pin = Some(pin_params.pin.clone());
    }
    // BatchBulkHelper.add_mux_endpoint
    p.register_mux_endpoint("ldc1612/dump_ldc1612", "sensor", name.as_str())?;
    Ok(Ldc1612 { name, bus, clock_freq, sensor_div, freq_conv, drive_cur, intb_pin })
}

// probe_eddy_current.PrinterEddyProbe.__init__
#[optimize(size)]
pub fn eddy_config(p: &mut Printer, config: &ConfigWrapper) -> Result<EddyProbe> {
    // EddyCalibration
    let (cal_freqs, cal_zpos) = match config.get("calibrate").none().os()? {
        Some(cal) => parse_calibrate(&cal)?,
        None => (Vec::new(), Vec::new()),
    };
    // EddyCalibrationTool
    let cname = kiln_motion::py::split(config.get_name()).last().unwrap().to_string();
    p.lookup_object("gcode")?;
    p.register_mux_command("PROBE_EDDY_CURRENT_CALIBRATE", "CHIP", cname.as_str())?;
    p.register_command("Z_OFFSET_APPLY_PROBE")?;
    // Sensor type
    config.getchoice("sensor_type", Choices::Dict(vec![(PyVal::from("ldc1612"), PyVal::from("ldc1612"))])).s()?;
    let sensor = ldc1612_config(p, config, &cal_freqs)?;
    // MCU_trigger_analog, LookupZSteppers: objects and an event handler
    // EddyProbeOffsets
    let x_offset = config.getfloat("x_offset").d(0.).f()?;
    let y_offset = config.getfloat("y_offset").d(0.).f()?;
    // EddyParameterHelper
    let params = probe_parameter_helper(p, config)?;
    // EddyDescend
    let descend_z = if !config.get("z_offset").none().nv().val()?.is_none() && config.get("descend_z").none().nv().val()?.is_none() {
        config.deprecate("z_offset", None);
        config.getfloat("z_offset").above(0.).f()?
    } else {
        config.getfloat("descend_z").above(0.).f()?
    };
    let z_min_position = lookup_minimum_z(config)?;
    homing_via_probe_helper(p, descend_z)?;
    // EddyTap
    lookup_minimum_z(config)?;
    let tap_z_offset = config.getfloat("tap_z_offset").d(0.).f()?;
    let tap_threshold = config.getfloat("tap_threshold").d(0.).above(0.).f()?;
    // EddyTapCalibration
    p.register_command("PROBE_EDDY_CURRENT_TAP_CALIBRATE")?;
    // ProbeCommandHelper(can_set_z_offset=False)
    probe_command_helper(p, config, false)?;
    Ok(EddyProbe { cal_freqs, cal_zpos, sensor, x_offset, y_offset, params, descend_z, z_min_position, tap_z_offset, tap_threshold })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[optimize(size)]
    fn calibrate_sorted_by_frequency() {
        let (f, z) = parse_calibrate("\n0.050:3200000.5,0.010:3300000.0,\n 0.100:3100000").unwrap();
        assert_eq!(f, vec![3100000., 3200000.5, 3300000.]);
        assert_eq!(z, vec![0.1, 0.05, 0.01]);
    }
}
