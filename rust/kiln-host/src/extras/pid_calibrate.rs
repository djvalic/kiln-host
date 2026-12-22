//! extras/pid_calibrate.py at the pin: PIDCalibrate (PID_CALIBRATE) and
//! ControlAutoTune, the relay test that is the heater's control while it
//! runs (heaters.rs's Control::AutoTune). Stage 7 package U2.
//!
//! In batch mode set_temperature doesn't wait (debugoutput), so the test
//! never ran when it returns: "pid_calibrate interrupted", as in klippy.

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::py;

use super::heaters::Control;
use crate::gcode::{cerr, internal, is_internal, CResult};
use crate::printer::Host;

/// heaters.PID_PARAM_BASE
const PID_PARAM_BASE: f64 = 255.;
/// pid_calibrate.TUNE_PID_DELTA
const TUNE_PID_DELTA: f64 = 2.5;

/// What ControlAutoTune calls on its heater
pub trait TuneHeater {
    /// heater.alter_target(target_temp)
    fn alter_target(&mut self, target_temp: f64);
    /// heater.set_pwm(read_time, value)
    fn set_pwm(&mut self, read_time: f64, value: f64) -> CResult;
    /// heater.get_pwm_delay()
    fn get_pwm_delay(&self) -> f64;
    /// logging.info (the heater replay's trace or kiln-host's log)
    fn log_info(&self, msg: &str);
}

// pid_calibrate.load_config (PIDCalibrate.__init__: the shape registers
// PID_CALIBRATE per heater at klippy:connect; kiln-host's handler after it)
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("pid_calibrate").load_config.unwrap())(p, config)?;
    // (the heater replay loads heaters.py too: no G-code there)
    super::pkg_h::on_host(p, "klippy:connect", |h| {
        if h.printer.gcode.mux.contains("PID_CALIBRATE") {
            h.printer.gcode.set_mux_handlers("PID_CALIBRATE", Cmd::Ported("PID_CALIBRATE"))?;
        }
        Ok(())
    });
    Ok(o)
}

/// pid_calibrate.ControlAutoTune
pub struct ControlAutoTune {
    heater_max_power: f64,
    calibrate_temp: f64,
    // Heating control
    heating: bool,
    peak: f64,
    peak_time: f64,
    // Peak recording
    peaks: Vec<(f64, f64)>,
    // Sample recording
    last_pwm: f64,
    pwm_samples: Vec<(f64, f64)>,
    temp_samples: Vec<(f64, f64)>,
}

/// Python's `a / b` for floats (ZeroDivisionError)
fn div(a: f64, b: f64) -> Result<f64, kiln_motion::CommandError> {
    if b == 0. {
        return Err(internal("ZeroDivisionError: division by zero"));
    }
    Ok(a / b)
}

impl ControlAutoTune {
    // ControlAutoTune.__init__
    pub fn new(heater_max_power: f64, target: f64) -> ControlAutoTune {
        ControlAutoTune {
            heater_max_power,
            calibrate_temp: target,
            heating: false,
            peak: 0.,
            peak_time: 0.,
            peaks: Vec::new(),
            last_pwm: 0.,
            pwm_samples: Vec::new(),
            temp_samples: Vec::new(),
        }
    }

    // ControlAutoTune.set_pwm
    fn set_pwm(&mut self, heater: &mut dyn TuneHeater, read_time: f64, value: f64) -> CResult {
        if value != self.last_pwm {
            self.pwm_samples.push((read_time + heater.get_pwm_delay(), value));
            self.last_pwm = value;
        }
        heater.set_pwm(read_time, value)
    }

    // ControlAutoTune.temperature_update
    pub fn temperature_update(&mut self, read_time: f64, temp: f64, target_temp: f64, heater: &mut dyn TuneHeater) -> CResult {
        self.temp_samples.push((read_time, temp));
        // Check if the temperature has crossed the target and
        // enable/disable the heater if so.
        if self.heating && temp >= target_temp {
            self.heating = false;
            self.check_peaks(heater)?;
            heater.alter_target(self.calibrate_temp - TUNE_PID_DELTA);
        } else if !self.heating && temp <= target_temp {
            self.heating = true;
            self.check_peaks(heater)?;
            heater.alter_target(self.calibrate_temp);
        }
        // Check if this temperature is a peak and record it if so
        if self.heating {
            self.set_pwm(heater, read_time, self.heater_max_power)?;
            if temp < self.peak {
                self.peak = temp;
                self.peak_time = read_time;
            }
        } else {
            self.set_pwm(heater, read_time, 0.)?;
            if temp > self.peak {
                self.peak = temp;
                self.peak_time = read_time;
            }
        }
        Ok(())
    }

    /// len(self.peaks) (ad5x_setup's progress)
    pub fn peaks_len(&self) -> usize {
        self.peaks.len()
    }

    // ControlAutoTune.check_busy
    pub fn check_busy(&self, _eventtime: f64, _smoothed_temp: f64, _target_temp: f64) -> bool {
        self.heating || self.peaks.len() < 12
    }

    // ControlAutoTune.check_peaks
    fn check_peaks(&mut self, heater: &dyn TuneHeater) -> CResult {
        self.peaks.push((self.peak_time, self.peak));
        if self.heating {
            self.peak = 9999999.;
        } else {
            self.peak = -9999999.;
        }
        if self.peaks.len() < 4 {
            return Ok(());
        }
        self.calc_pid(self.peaks.len() - 1, &|m| heater.log_info(m))?;
        Ok(())
    }

    // ControlAutoTune.calc_pid
    fn calc_pid(&self, pos: usize, log_info: &dyn Fn(&str)) -> Result<(f64, f64, f64), kiln_motion::CommandError> {
        let temp_diff = self.peaks[pos].1 - self.peaks[pos - 1].1;
        let time_diff = self.peaks[pos].0 - self.peaks[pos - 2].0;
        // Use Astrom-Hagglund method to estimate Ku and Tu
        let amplitude = 0.5 * temp_diff.abs();
        let power_amplitude = 0.5 * self.heater_max_power;
        let ku = div(4. * power_amplitude, std::f64::consts::PI * amplitude)?;
        let tu = time_diff;
        // Use Ziegler-Nichols method to generate PID parameters
        let ti = 0.5 * tu;
        let td = 0.125 * tu;
        let kp = 0.6 * ku * PID_PARAM_BASE;
        let ki = div(kp, ti)?;
        let kd = kp * td;
        let f = |v: f64| py::fmt_f(v, 6);
        log_info(&format!(
            "Autotune: raw={}/{} Ku={} Tu={}  Kp={} Ki={} Kd={}",
            f(temp_diff),
            f(self.heater_max_power),
            f(ku),
            f(tu),
            f(kp),
            f(ki),
            f(kd)
        ));
        Ok((kp, ki, kd))
    }

    // ControlAutoTune.calc_final_pid
    pub fn calc_final_pid(&self, log_info: &dyn Fn(&str)) -> Result<(f64, f64, f64), kiln_motion::CommandError> {
        let mut cycle_times: Vec<(f64, usize)> =
            (4..self.peaks.len()).map(|pos| (self.peaks[pos].0 - self.peaks[pos - 2].0, pos)).collect();
        // sorted(): tuples by time, then pos
        kiln_py::sort_by(&mut cycle_times, |a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal).then(a.1.cmp(&b.1)));
        let Some(&(_, midpoint_pos)) = cycle_times.get(cycle_times.len() / 2) else {
            return Err(internal("IndexError: list index out of range"));
        };
        self.calc_pid(midpoint_pos, log_info)
    }

    // ControlAutoTune.write_file (the text written)
    pub fn file_text(&self) -> String {
        let f = |v: f64| py::fmt_f(v, 3);
        let mut out: Vec<String> = self.pwm_samples.iter().map(|&(time, value)| format!("pwm: {} {}", f(time), f(value))).collect();
        out.extend(self.temp_samples.iter().map(|&(time, temp)| format!("{} {}", f(time), f(temp))));
        out.join("\n")
    }

    // ControlAutoTune.write_file
    pub fn write_file(&self, filename: &str) -> CResult {
        std::fs::write(filename, self.file_text()).map_err(|e| {
            let kind = if e.kind() == std::io::ErrorKind::PermissionDenied { "Permission" } else { "OS" };
            internal(format!("{kind}Error: {}", kiln_serial::sys::py_oserror(&e, filename)))
        })
    }
}

// PIDCalibrate.cmd_PID_CALIBRATE
pub fn cmd_pid_calibrate(h: &mut Host, gcmd: &GCodeCommand) -> CResult {
    let heater_name = gcmd.get("HEATER", None)?.unwrap();
    let target = gcmd.get_float("TARGET", None, Check::NONE)?.unwrap();
    let write_file = gcmd.get_int("WRITE_FILE", Some(Some(0)), Check::NONE)?.unwrap();
    // pheaters.lookup_heater (the mux values are the heaters' names)
    let Some(i) = h.pkg_h.heater_index(&heater_name) else {
        return Err(internal(format!("Unknown heater '{heater_name}'")));
    };
    h.mh.th.get_last_move_time();
    let max_power = h.pkg_h.heaters[i].max_power;
    let calibrate = Control::AutoTune(Box::new(ControlAutoTune::new(max_power, target)));
    let old_control = h.pkg_h.heaters[i].set_control(calibrate);
    let r = h.heaters_set_temperature(i, target, true);
    if let Err(e) = r {
        // only a command error restores the control
        if !is_internal(&e) {
            h.pkg_h.heaters[i].set_control(old_control);
        }
        return Err(e);
    }
    // `calibrate` is the command's own (ad5x_setup's HeaterOff may have
    // replaced it as the heater's control meanwhile)
    let calibrate = match h.pkg_h.heaters[i].set_control(old_control) {
        Control::AutoTune(c) | Control::Off(Some(c)) => c,
        _ => unreachable!("the heater's control is the calibration's"),
    };
    if write_file != 0 {
        calibrate.write_file("/tmp/heattest.txt")?;
    }
    if calibrate.check_busy(0., 0., 0.) {
        return Err(cerr("pid_calibrate interrupted"));
    }
    // Log and report results
    let (kp, ki, kd) = {
        let st = &h.pkg_h;
        calibrate.calc_final_pid(&|m| st.log("INFO", m))?
    };
    let f6 = |v: f64| py::fmt_f(v, 6);
    h.pkg_h.log("INFO", &format!("Autotune: final: Kp={} Ki={} Kd={}", f6(kp), f6(ki), f6(kd)));
    let f3 = |v: f64| py::fmt_f(v, 3);
    h.respond_info(
        &format!(
            "PID parameters: pid_Kp={} pid_Ki={} pid_Kd={}\nThe SAVE_CONFIG command will update the printer config file\nwith these parameters and restart the printer.",
            f3(kp),
            f3(ki),
            f3(kd)
        ),
        true,
    );
    // Store results for SAVE_CONFIG
    let cfgname = h.pkg_h.heaters[i].name.clone();
    h.configfile_set(&cfgname, "control", "pid");
    h.configfile_set(&cfgname, "pid_Kp", &f3(kp));
    h.configfile_set(&cfgname, "pid_Ki", &f3(ki));
    h.configfile_set(&cfgname, "pid_Kd", &f3(kd));
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;

    #[derive(Default)]
    struct Stub {
        target: f64,
        pwm: Vec<(f64, f64)>,
        log: RefCell<Vec<String>>,
    }

    impl TuneHeater for Stub {
        fn alter_target(&mut self, t: f64) {
            self.target = t;
        }
        fn set_pwm(&mut self, read_time: f64, value: f64) -> CResult {
            self.pwm.push((read_time, value));
            Ok(())
        }
        fn get_pwm_delay(&self) -> f64 {
            0.3
        }
        fn log_info(&self, msg: &str) {
            self.log.borrow_mut().push(msg.to_string());
        }
    }

    // pid_calibrate.py's ControlAutoTune driven by a triangle wave around
    // 200: the Autotune lines and the final values as CPython prints them
    // for the same samples (pid_calibrate.py with a stub heater:
    // heater_max_power 1.0, pwm delay 0.3, a sample every 0.5 s)
    #[test]
    fn autotune_as_python() {
        let mut c = ControlAutoTune::new(1.0, 200.);
        let mut s = Stub { target: 200., ..Default::default() };
        let mut t = 0.;
        let mut temp: f64 = 190.;
        let mut up = true;
        while c.check_busy(0., 0., 0.) {
            let target = s.target;
            c.temperature_update(t, temp, target, &mut s).unwrap();
            // the heater follows its pwm a little late
            if up && temp > 203. {
                up = false;
            } else if !up && temp < 195.5 {
                up = true;
            }
            temp += if up { 0.7 } else { -0.45 };
            t += 0.5;
            assert!(t < 1000.);
        }
        let log = s.log.borrow().clone();
        assert_eq!(c.peaks.len(), 12);
        assert_eq!(log.len(), 9);
        assert_eq!(log[0], "Autotune: raw=-8.100000/1.000000 Ku=0.157190 Tu=18.500000  Kp=24.050080 Ki=2.600009 Kd=55.615811");
        let fl = RefCell::new(String::new());
        let fin = c.calc_final_pid(&|m| *fl.borrow_mut() = m.to_string()).unwrap();
        assert_eq!(*fl.borrow(), "Autotune: raw=8.400000/1.000000 Ku=0.151576 Tu=15.000000  Kp=23.191149 Ki=3.092153 Kd=43.483404");
        let f = |v: f64| py::fmt_f(v, 3);
        assert_eq!((f(fin.0), f(fin.1), f(fin.2)), ("23.191".into(), "3.092".into(), "43.483".into()));
        assert_eq!(c.pwm_samples[..2], [(0.3, 1.0), (7.8, 0.0)]);
        assert!(c.file_text().starts_with("pwm: 0.300 1.000\npwm: 7.800 0.000\n"));
    }
}
