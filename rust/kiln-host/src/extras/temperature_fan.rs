//! extras/temperature_fan.py (stage 12): TemperatureFan, a Fan driven by a
//! temperature sensor through ControlBangBang (watermark) or ControlPID,
//! SET_TEMPERATURE_FAN_TARGET (a mux command on TEMPERATURE_FAN). The
//! config is kiln-config's shape (modules/optional.rs); the sensor is
//! package H's (temperature_sensor.rs `attach`: its reports reach
//! `control_callback`), the fan package O's (fan.rs).
//!
//! In batch mode no sensor reports arrive (temperature 0, no fan
//! request), as in klippy's batch runs; the control runs in live mode on
//! the sensor's reports.

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::optional::{self as sopt, FanControl};
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::py;

use super::fan;
use super::pkg_o::{self, Obj};
use crate::gcode::{cerr, CResult};
use crate::printer::Host;
use crate::pyval::PyVal;

/// temperature_fan.MAX_FAN_TIME, AMBIENT_TEMP
const MAX_FAN_TIME: f64 = 5.0;
const AMBIENT_TEMP: f64 = 25.;

/// ControlPID's state
#[derive(Clone, Debug, Default)]
pub struct Pid {
    pub temp_integ_max: f64,
    pub prev_temp: f64,
    pub prev_temp_time: f64,
    pub prev_temp_deriv: f64,
    pub prev_temp_integ: f64,
}

/// temperature_fan.TemperatureFan (Rt.temp_fans)
pub struct TemperatureFan {
    pub name: String,
    /// its Fan (Rt.fans)
    pub fan: usize,
    /// its sensor (package H's sensors; last_temp and target_temp there)
    pub sensor: usize,
    pub min_temp: f64,
    pub max_temp: f64,
    pub speed_delay: f64,
    pub max_speed_conf: f64,
    pub max_speed: f64,
    pub min_speed_conf: f64,
    pub min_speed: f64,
    pub target_temp_conf: f64,
    pub control: FanControl,
    /// ControlBangBang.heating
    pub heating: bool,
    pub pid: Pid,
    pub next_speed_time: f64,
    pub last_speed_value: f64,
}

// temperature_fan.load_config_prefix (TemperatureFan.__init__)
pub fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    // the Fan's pins come before the sensor's in klippy's config callbacks
    let mut marks = crate::load::gen_marks(p);
    let c = sopt::temperature_fan_config(p, config)?;
    let Some(f) = fan::fan_new_marked(p, &c.fan, config.get_name(), Some(&mut marks))? else { return Ok(Rc::new(c)) };
    let rt = pkg_o::rt(p);
    let j = rt.borrow().temp_fans.len();
    let Some(si) = super::temperature_sensor::attach(p, config, &c.sensor, &c.name, c.min_temp, c.max_temp, Some(j))? else {
        return Ok(Rc::new(c));
    };
    // self.speed_delay = self.sensor.get_report_time_delta()
    let speed_delay = c.sensor.report_time_delta;
    let pid = match c.control {
        // ControlPID.__init__
        FanControl::Pid { ki, .. } => Pid {
            temp_integ_max: if py::truthy(ki) { c.max_speed / ki } else { 0. },
            prev_temp: AMBIENT_TEMP,
            ..Pid::default()
        },
        FanControl::Watermark { .. } => Pid::default(),
    };
    {
        let b = crate::load::build(p);
        b.borrow_mut().x.pkg_h.sensors[si].target = c.target_temp;
    }
    let mut r = rt.borrow_mut();
    r.temp_fans.push(TemperatureFan {
        name: c.name.clone(),
        fan: f,
        sensor: si,
        min_temp: c.min_temp,
        max_temp: c.max_temp,
        speed_delay,
        max_speed_conf: c.max_speed,
        max_speed: c.max_speed,
        min_speed_conf: c.min_speed,
        min_speed: c.min_speed,
        target_temp_conf: c.target_temp,
        control: c.control.clone(),
        heating: false,
        pid,
        next_speed_time: 0.,
        last_speed_value: 0.,
    });
    r.objs.push((config.get_name().to_string(), Obj::TempFan(j)));
    drop(r);
    p.gcode.set_mux_handler("SET_TEMPERATURE_FAN_TARGET", &kiln_config::PyVal::Str(c.name.clone()), Cmd::Ported("SET_TEMPERATURE_FAN_TARGET"))?;
    // pheaters.register_sensor(config, self)
    p.gcode.set_mux_handler("TEMPERATURE_WAIT", &kiln_config::PyVal::Str(config.get_name().to_string()), Cmd::Ported("TEMPERATURE_WAIT"))?;
    Ok(Rc::new(c))
}

// TemperatureFan.set_tf_speed
fn set_tf_speed(h: &mut Host, j: usize, read_time: f64, mut value: f64) -> CResult {
    let (fan, speed_time) = {
        let target = {
            let si = h.pkg_o.rt.borrow().temp_fans[j].sensor;
            h.pkg_h.sensors[si].target
        };
        let mut r = h.pkg_o.rt.borrow_mut();
        let tf = &mut r.temp_fans[j];
        if value <= 0. {
            value = 0.;
        } else if value < tf.min_speed {
            value = tf.min_speed;
        }
        if target <= 0. {
            value = 0.;
        }
        if (read_time < tf.next_speed_time || !py::truthy(tf.last_speed_value)) && (value - tf.last_speed_value).abs() < 0.05 {
            // No significant change in value - can suppress update
            return Ok(());
        }
        let speed_time = read_time + tf.speed_delay;
        tf.next_speed_time = speed_time + 0.75 * MAX_FAN_TIME;
        tf.last_speed_value = value;
        (tf.fan, speed_time)
    };
    fan::set_speed(h, fan, value, Some(speed_time))
}

/// The control's temperature_callback (ControlBangBang or ControlPID)
pub fn control_callback(h: &mut Host, j: usize, read_time: f64, temp: f64) -> CResult {
    let (control, si) = {
        let r = h.pkg_o.rt.borrow();
        (r.temp_fans[j].control.clone(), r.temp_fans[j].sensor)
    };
    // self.temperature_fan.get_temp(read_time)
    let target_temp = h.pkg_h.sensors[si].target;
    match control {
        // ControlBangBang.temperature_callback
        FanControl::Watermark { max_delta } => {
            let (heating, max_speed) = {
                let mut r = h.pkg_o.rt.borrow_mut();
                let tf = &mut r.temp_fans[j];
                if tf.heating && temp >= target_temp + max_delta {
                    tf.heating = false;
                } else if !tf.heating && temp <= target_temp - max_delta {
                    tf.heating = true;
                }
                (tf.heating, tf.max_speed)
            };
            if heating { set_tf_speed(h, j, read_time, 0.) } else { set_tf_speed(h, j, read_time, max_speed) }
        }
        // ControlPID.temperature_callback
        FanControl::Pid { kp, ki, kd, min_deriv_time } => {
            let (s, max_speed, min_speed) = {
                let r = h.pkg_o.rt.borrow();
                (r.temp_fans[j].pid.clone(), r.temp_fans[j].max_speed, r.temp_fans[j].min_speed)
            };
            let time_diff = read_time - s.prev_temp_time;
            // Calculate change of temperature
            let temp_diff = temp - s.prev_temp;
            let temp_deriv = if time_diff >= min_deriv_time {
                temp_diff / time_diff
            } else {
                (s.prev_temp_deriv * (min_deriv_time - time_diff) + temp_diff) / min_deriv_time
            };
            // Calculate accumulated temperature "error"
            let temp_err = target_temp - temp;
            let temp_integ = s.prev_temp_integ + temp_err * time_diff;
            let temp_integ = py::max2(0., py::min2(s.temp_integ_max, temp_integ));
            // Calculate output
            let co = kp * temp_err + ki * temp_integ - kd * temp_deriv;
            let bounded_co = py::max2(0., py::min2(max_speed, co));
            set_tf_speed(h, j, read_time, py::max2(min_speed, max_speed - bounded_co))?;
            // Store state for next measurement
            let mut r = h.pkg_o.rt.borrow_mut();
            let s = &mut r.temp_fans[j].pid;
            s.prev_temp = temp;
            s.prev_temp_time = read_time;
            s.prev_temp_deriv = temp_deriv;
            if co == bounded_co {
                s.prev_temp_integ = temp_integ;
            }
            Ok(())
        }
    }
}

/// TemperatureFan.get_status
pub fn get_status(h: &Host, j: usize, eventtime: f64) -> PyVal {
    let r = h.pkg_o.rt.borrow();
    let tf = &r.temp_fans[j];
    let s = &h.pkg_h.sensors[tf.sensor];
    let PyVal::Dict(mut d) = r.fans[tf.fan].get_status(eventtime) else { unreachable!() };
    d.push((PyVal::str("temperature"), PyVal::Float(py::round_ndigits(s.last_temp, 2))));
    d.push((PyVal::str("target"), PyVal::Float(s.target)));
    PyVal::Dict(d)
}

/// TemperatureFan.cmd_SET_TEMPERATURE_FAN_TARGET
pub fn cmd_set_temperature_fan_target(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let j = {
        let r = h.pkg_o.rt.borrow();
        pkg_o::mux_index(h, &r.temp_fans, |t| &t.name)?
    };
    let (conf, min_t, max_t, min_s, max_s, si) = {
        let r = h.pkg_o.rt.borrow();
        let t = &r.temp_fans[j];
        (t.target_temp_conf, t.min_temp, t.max_temp, t.min_speed, t.max_speed, t.sensor)
    };
    let temp = gcmd.get_float("TARGET", Some(Some(conf)), Check::NONE)?.unwrap();
    // set_temp
    if py::truthy(temp) && (temp < min_t || temp > max_t) {
        return Err(cerr(format!(
            "Requested temperature ({}) out of range ({}:{})",
            py::fmt_f(temp, 1),
            py::fmt_f(min_t, 1),
            py::fmt_f(max_t, 1)
        )));
    }
    h.pkg_h.sensors[si].target = temp;
    let min_speed = gcmd.get_float("MIN_SPEED", Some(Some(min_s)), Check::NONE)?.unwrap();
    let max_speed = gcmd.get_float("MAX_SPEED", Some(Some(max_s)), Check::NONE)?.unwrap();
    if min_speed > max_speed {
        return Err(cerr(format!(
            "Requested min speed ({}) is greater than max speed ({})",
            py::fmt_f(min_speed, 1),
            py::fmt_f(max_speed, 1)
        )));
    }
    // set_min_speed, set_max_speed
    for (speed, is_min) in [(min_speed, true), (max_speed, false)] {
        if py::truthy(speed) && !(0. ..=1.).contains(&speed) {
            return Err(cerr(format!(
                "Requested {} speed ({}) out of range (0.0 : 1.0)",
                if is_min { "min" } else { "max" },
                py::fmt_f(speed, 1)
            )));
        }
        let mut r = h.pkg_o.rt.borrow_mut();
        if is_min {
            r.temp_fans[j].min_speed = speed;
        } else {
            r.temp_fans[j].max_speed = speed;
        }
    }
    Ok(())
}
