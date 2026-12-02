//! extras/controller_fan.py (stage 12): ControllerFan, a Fan on while a
//! stepper is enabled or a heater has a target, at idle_speed for
//! idle_timeout seconds after. The config and handle_connect's checks are
//! kiln-config's shape (modules/optional.rs); the fan is package O's
//! (fan.rs), the heaters package H's.
//!
//! The 1 s callback is a reactor timer from klippy:ready (monotonic() +
//! PIN_MIN_TIME): a wall-clock timer, registered in live mode only as
//! heater_fan's (heater_fan.rs). In klippy's batch runs it could run at a
//! wall-clock time; the oracle's controller_fan files keep it from
//! sending (fan_speed and idle_speed 0, see p27's fixture).

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::optional as sopt;
use kiln_config::printer::{Object, Printer};

use super::fan;
use super::pkg_o::{self, Obj};
use crate::load;
use crate::printer::Host;

/// controller_fan.PIN_MIN_TIME
const PIN_MIN_TIME: f64 = 0.100;

/// controller_fan.ControllerFan (Rt.controller_fans)
pub struct ControllerFan {
    /// stepper names (None until connect: every stepper)
    pub stepper_names: Option<Vec<String>>,
    pub heater_names: Vec<String>,
    /// package H's heaters (klippy:connect)
    pub heaters: Vec<usize>,
    pub fan: usize,
    pub fan_speed: f64,
    pub idle_speed: f64,
    pub idle_timeout: i64,
    pub last_on: i64,
    pub last_speed: f64,
}

// controller_fan.load_config_prefix (ControllerFan.__init__)
pub fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = sopt::controller_fan_config(p, config)?;
    let Some(f) = fan::fan_new(p, &c.fan, config.get_name())? else { return Ok(Rc::new(c)) };
    let rt = pkg_o::rt(p);
    let i = {
        let mut r = rt.borrow_mut();
        let i = r.controller_fans.len();
        r.controller_fans.push(ControllerFan {
            stepper_names: c.stepper_names.clone(),
            heater_names: c.heater_names.clone(),
            heaters: Vec::new(),
            fan: f,
            fan_speed: c.fan_speed,
            idle_speed: c.idle_speed,
            idle_timeout: c.idle_timeout,
            last_on: c.idle_timeout,
            last_speed: 0.,
        });
        r.objs.push((config.get_name().to_string(), Obj::Fan(f)));
        i
    };
    load::on_with(p, "klippy:connect", move |h, _| handle_connect(h, i));
    load::on_with(p, "klippy:ready", move |h, _| {
        // reactor.register_timer(self.callback, monotonic() + PIN_MIN_TIME)
        // (live mode, the module doc)
        if super::live_m::is_live(h) {
            let waketime = h.monotonic() + PIN_MIN_TIME;
            h.reactor.register_timer("controller_callback", Rc::new(move |h: &mut Host, e| callback(h, i, e)), waketime);
        }
        Ok(())
    });
    Ok(Rc::new(c))
}

// ControllerFan.handle_connect (the shape checked the names)
fn handle_connect(h: &mut Host, i: usize) -> kiln_config::Result<()> {
    let names = h.pkg_o.rt.borrow().controller_fans[i].heater_names.clone();
    let mut heaters = Vec::new();
    for n in &names {
        heaters.push(super::heater_fan::heater_temps(h, n)?);
    }
    // stepper_enable.get_steppers()
    let all: Vec<String> = {
        let w = h.w.borrow();
        w.enable_lines.iter().map(|e| w.steppers[e.stepper].name.clone()).collect()
    };
    let mut r = h.pkg_o.rt.borrow_mut();
    let cf = &mut r.controller_fans[i];
    cf.heaters = heaters;
    if cf.stepper_names.is_none() {
        cf.stepper_names = Some(all);
    }
    Ok(())
}

// ControllerFan.callback
fn callback(h: &mut Host, i: usize, eventtime: f64) -> f64 {
    let (names, heaters) = {
        let r = h.pkg_o.rt.borrow();
        let cf = &r.controller_fans[i];
        (cf.stepper_names.clone().unwrap_or_default(), cf.heaters.clone())
    };
    let mut active = false;
    {
        let w = h.w.borrow();
        for n in &names {
            // stepper_enable.lookup_enable(name).is_motor_enabled()
            if let Some(s) = w.stepper_by_name(n) {
                active |= w.enable_lines[w.enable_line(s)].is_enabled;
            }
        }
    }
    for &k in &heaters {
        let (_, target_temp) = h.pkg_h.sensor_get_temp(super::pkg_h::SensorRef::Heater(k), eventtime);
        if target_temp != 0. {
            active = true;
        }
    }
    let (speed, fan, changed) = {
        let mut r = h.pkg_o.rt.borrow_mut();
        let cf = &mut r.controller_fans[i];
        let mut speed = 0.;
        if active {
            cf.last_on = 0;
            speed = cf.fan_speed;
        } else if cf.last_on < cf.idle_timeout {
            speed = cf.idle_speed;
            cf.last_on += 1;
        }
        let changed = speed != cf.last_speed;
        if changed {
            cf.last_speed = speed;
        }
        (speed, cf.fan, changed)
    };
    if changed && let Err(e) = fan::set_speed(h, fan, speed, None) {
        kiln_serial::log::error(&format!("Unhandled exception during run: {}", e.0));
    }
    eventtime + 1.
}
