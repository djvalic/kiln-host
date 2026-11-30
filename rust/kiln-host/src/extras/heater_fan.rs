//! extras/heater_fan.py: PrinterHeaterFan, a Fan switched on while one of
//! its heaters has a target or is above heater_temp.
//!
//! The heaters are package H's (Host.pkg_h.heaters, by index):
//! `heater_temps` is pheaters.lookup_heater (keyed by the short name, as
//! PrinterHeaters.heaters), `heater.get_temp(eventtime)` is H's
//! `sensor_get_temp`.
//!
//! The 1 s callback is a reactor timer at reactor.monotonic() + 0.1 s from
//! klippy:ready: a wall-clock timer, which never fires in kiln-host's
//! batch model (sched.rs). In klippy's batch runs of the oracle files it
//! reads target 0 and temperature 0 whenever it runs and sends nothing
//! (h02 is laid out for that), so not running it is the same stream.

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::heaters_fan;
use kiln_config::printer::{Object, Printer};

use super::fan;
use super::pkg_o::{self, Obj};
use crate::gcode::CResult;
use crate::load;
use crate::printer::Host;

/// heater_fan.PIN_MIN_TIME
pub const PIN_MIN_TIME: f64 = 0.100;

/// pheaters.lookup_heater(name) as heater_fan sees it: package H's heater
/// index (the error is klippy's text; connect_checks' ready lookup raises
/// it first)
pub fn heater_temps(h: &Host, name: &str) -> kiln_config::Result<usize> {
    h.pkg_h.heater_index(name).ok_or_else(|| kiln_config::Error::config(format!("Unknown heater '{name}'")))
}

/// heater_fan.PrinterHeaterFan
pub struct HeaterFan {
    pub heater_names: Vec<String>,
    pub heater_temp: f64,
    /// package H's heaters (Host.pkg_h.heaters)
    pub heaters: Vec<usize>,
    /// its Fan (Rt.fans)
    pub fan: usize,
    pub fan_speed: f64,
    pub last_speed: f64,
    /// handle_ready's reactor.register_timer(self.callback, monotonic() +
    /// PIN_MIN_TIME): its first waketime (not run, see the module doc)
    pub timer_waketime: Option<f64>,
}

// heater_fan.load_config_prefix (PrinterHeaterFan.__init__)
pub fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    // the shape registers handle_ready's lookup (connect_checks: klippy's
    // "Unknown heater" text), the runtime part follows it
    let c = heaters_fan::heater_fan_config(p, config)?;
    let Some(f) = fan::fan_new(p, &c.fan, config.get_name())? else { return Ok(Rc::new(c)) };
    let rt = pkg_o::rt(p);
    let i = {
        let mut r = rt.borrow_mut();
        let i = r.heater_fans.len();
        r.heater_fans.push(HeaterFan {
            heater_names: c.heater_names.clone(),
            heater_temp: c.heater_temp,
            heaters: Vec::new(),
            fan: f,
            fan_speed: c.fan_speed,
            last_speed: 0.,
            timer_waketime: None,
        });
        r.objs.push((config.get_name().to_string(), Obj::Fan(f)));
        i
    };
    load::on_with(p, "klippy:ready", move |h, _| handle_ready(h, i));
    Ok(Rc::new(c))
}

/// PrinterHeaterFan.handle_ready
pub fn handle_ready(h: &mut Host, i: usize) -> kiln_config::Result<()> {
    let names = h.pkg_o.rt.borrow().heater_fans[i].heater_names.clone();
    let mut heaters = Vec::new();
    for n in &names {
        heaters.push(heater_temps(h, n)?);
    }
    let waketime = pkg_o::monotonic(h) + PIN_MIN_TIME;
    let mut r = h.pkg_o.rt.borrow_mut();
    r.heater_fans[i].heaters = heaters;
    r.heater_fans[i].timer_waketime = Some(waketime);
    drop(r);
    // ---- M ----
    // reactor.register_timer(self.callback, reactor.monotonic()+PIN_MIN_TIME)
    // (live mode; batch mode doesn't model the wall-clock timer)
    if super::live_m::is_live(h) {
        h.reactor.register_timer(
            "callback",
            Rc::new(move |h: &mut Host, eventtime| match callback(h, i, eventtime) {
                Ok(t) => t,
                Err(e) => {
                    kiln_serial::log::error(&format!("Unhandled exception during run: {}", e.0));
                    eventtime + 1.
                }
            }),
            waketime,
        );
    }
    // ---- M end ----
    Ok(())
}

/// The speed PrinterHeaterFan.callback wants for these (current_temp,
/// target_temp) pairs
pub fn wanted_speed(temps: &[(f64, f64)], heater_temp: f64, fan_speed: f64) -> f64 {
    let mut speed = 0.;
    for &(current_temp, target_temp) in temps {
        if target_temp != 0. || current_temp > heater_temp {
            speed = fan_speed;
        }
    }
    speed
}

/// PrinterHeaterFan.callback(eventtime): returns the next waketime
pub fn callback(h: &mut Host, i: usize, eventtime: f64) -> Result<f64, kiln_motion::CommandError> {
    let (speed, fan, last_speed) = {
        let r = h.pkg_o.rt.borrow();
        let hf = &r.heater_fans[i];
        let temps: Vec<(f64, f64)> =
            hf.heaters.iter().map(|&k| h.pkg_h.sensor_get_temp(super::pkg_h::SensorRef::Heater(k), eventtime)).collect();
        (wanted_speed(&temps, hf.heater_temp, hf.fan_speed), hf.fan, hf.last_speed)
    };
    if speed != last_speed {
        h.pkg_o.rt.borrow_mut().heater_fans[i].last_speed = speed;
        set_speed(h, fan, speed)?;
    }
    Ok(eventtime + 1.)
}

fn set_speed(h: &mut Host, fan: usize, speed: f64) -> CResult {
    fan::set_speed(h, fan, speed, None)
}
