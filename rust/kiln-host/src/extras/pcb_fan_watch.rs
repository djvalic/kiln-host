//! Kiln's klipper/extras/pcb_fan_watch.py (ported from Kiln v1.0.1-next
//! c783e3df, v1.1.0's ae0ee9a3 since stage 8 S0): the board fan
//! (fan_generic pcb_fan) on while a motor is enabled, a heater has a target
//! or a print job runs (print_stats' state "printing"), off after
//! idle_timeout seconds idle, from a reactor timer (it runs whatever the
//! G-code mutex is doing). The config reads are kiln-config's shape.
//!
//! The timer (`poll` seconds from klippy:ready) is a wall-clock timer:
//! registered in live mode only, as kiln-host's other wall-clock timers
//! (the batch clock jumps to the next timer). Its decisions are
//! `Watch::step`, tested against test_pcb_fan_watch.py's cases.

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::kiln::{self as shape, Plain};
use kiln_config::printer::{Object, Printer};
use kiln_config::PyVal as CPyVal;
use kiln_reactor::NEVER;

use super::fan;
use crate::load;
use crate::printer::Host;

/// pcb_fan_watch.PCBFanWatch (Host.pkg_km2.pcb)
pub struct Watch {
    pub fan_name: String,
    pub heater_names: Vec<String>,
    pub idle_limit: f64,
    pub poll: f64,
    /// fan_generic's Fan (Rt.fans), klippy:connect
    pub fan: Option<usize>,
    /// package H's heaters, klippy:connect
    pub heaters: Vec<usize>,
    pub idle_start: Option<f64>,
}

/// What the callback does to the fan
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Act {
    Keep,
    On,
    Off,
}

impl Watch {
    /// PCBFanWatch.callback's decision for one pass (not shut down)
    #[optimize(size)]
    pub fn step(&mut self, eventtime: f64, busy: bool, speed: f64) -> Act {
        if busy {
            self.idle_start = None;
            if speed < 1.0 {
                return Act::On;
            }
        } else if speed > 0. {
            match self.idle_start {
                None => self.idle_start = Some(eventtime),
                Some(t) if eventtime - t >= self.idle_limit => {
                    self.idle_start = None;
                    return Act::Off;
                }
                Some(_) => {}
            }
        } else {
            self.idle_start = None;
        }
        Act::Keep
    }
}

// pcb_fan_watch.load_config (PCBFanWatch.__init__)
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = shape::pcb_fan_watch_load_config(p, config)?;
    let c = o.clone().downcast::<Plain>().map_err(|_| load::not_ported("pcb_fan_watch object"))?;
    let val = |k: &str| c.values.iter().find(|(n, _)| n == k).map(|(_, v)| v.clone());
    let f = |k: &str, d: f64| match val(k) {
        Some(CPyVal::Float(x)) => x,
        _ => d,
    };
    let heater_names = match val("heater") {
        Some(CPyVal::Tuple(v)) | Some(CPyVal::List(v)) => v.iter().map(|x| x.py_str()).collect(),
        _ => Vec::new(),
    };
    let w = Watch {
        fan_name: val("fan").map(|v| v.py_str()).unwrap_or_default(),
        heater_names,
        idle_limit: f("idle_timeout", 30.),
        poll: f("poll", 1.),
        fan: None,
        heaters: Vec::new(),
        idle_start: None,
    };
    super::modules(p).borrow_mut().x.pkg_km2.pcb = Some(w);
    load::on(p, "klippy:connect", handle_connect);
    load::on(p, "klippy:ready", |h, _| {
        handle_ready(h);
        Ok(())
    });
    Ok(o)
}

// PCBFanWatch.handle_connect
#[optimize(size)]
fn handle_connect(h: &mut Host, _: &[kiln_config::printer::EventArg]) -> kiln_config::Result<()> {
    let name = h.pkg_km2.pcb.as_ref().unwrap().fan_name.clone();
    // lookup_object('fan_generic ' + name).fan
    let fan = {
        let r = h.pkg_o.rt.borrow();
        r.generics.iter().find(|g| g.fan_name == name).map(|g| g.fan)
    };
    let fan = fan.ok_or_else(|| kiln_config::Error::config(format!("Unknown config object 'fan_generic {name}'")))?;
    let mut heaters = Vec::new();
    for n in h.pkg_km2.pcb.as_ref().unwrap().heater_names.clone() {
        heaters.push(super::heater_fan::heater_temps(h, &n)?);
    }
    let w = h.pkg_km2.pcb.as_mut().unwrap();
    w.fan = Some(fan);
    w.heaters = heaters;
    Ok(())
}

// PCBFanWatch.handle_ready: register_timer(callback, monotonic() + poll),
// live mode only (the module doc)
#[optimize(size)]
fn handle_ready(h: &mut Host) {
    if !super::live_m::is_live(h) {
        return;
    }
    let waketime = h.monotonic() + h.pkg_km2.pcb.as_ref().unwrap().poll;
    h.reactor.register_timer("pcb_callback", Rc::new(callback), waketime);
}

// PCBFanWatch.is_busy
#[optimize(size)]
fn is_busy(h: &mut Host, eventtime: f64) -> bool {
    let motors = h.w.borrow().enable_lines.iter().any(|e| e.is_enabled);
    let heat = h.pkg_km2.pcb.as_ref().unwrap().heaters.iter().any(|&i| h.pkg_h.heaters[i].target_temp > 0.);
    // a print job running, not idle_timeout's "Printing" (Kiln ae0ee9a3)
    let printing = h.print_stats_state(eventtime).as_deref() == Some("printing");
    motors || heat || printing
}

// PCBFanWatch.callback
#[optimize(size)]
fn callback(h: &mut Host, eventtime: f64) -> f64 {
    if h.printer.in_shutdown_state {
        return NEVER;
    }
    let Some(f) = h.pkg_km2.pcb.as_ref().unwrap().fan else { return NEVER };
    let speed = h.pkg_o.rt.borrow().fans[f].last_req_value;
    let busy = is_busy(h, eventtime);
    let act = h.pkg_km2.pcb.as_mut().unwrap().step(eventtime, busy, speed);
    let r = match act {
        Act::Keep => Ok(()),
        Act::On => fan::set_speed(h, f, 1.0, None),
        Act::Off => fan::set_speed(h, f, 0., None),
    };
    if let Err(e) = r {
        kiln_serial::log::exception("Unhandled exception during run", "Exception", &e.0);
    }
    eventtime + h.pkg_km2.pcb.as_ref().unwrap().poll
}

#[cfg(test)]
mod tests {
    use super::*;

    #[optimize(size)]
    fn w(idle: f64) -> Watch {
        Watch { fan_name: "pcb_fan".into(), heater_names: vec![], idle_limit: idle, poll: 1., fan: None, heaters: vec![], idle_start: None }
    }

    // test_pcb_fan_watch.py test_busy_motor_turns_fan_on_within_one_poll,
    // test_idle_turns_fan_off_only_after_idle_timeout,
    // test_busy_resets_idle_count, test_fan_already_full_is_not_rewritten
    #[test]
    #[optimize(size)]
    fn pcb_fan_watch_steps() {
        let mut a = w(30.);
        assert_eq!(a.step(1., true, 0.), Act::On);
        assert_eq!(a.step(2., true, 1.), Act::Keep);
        // idle from 3 s: off at 33 s, not at 32
        assert_eq!(a.step(3., false, 1.), Act::Keep);
        assert_eq!(a.step(32., false, 1.), Act::Keep);
        assert_eq!(a.step(33., false, 1.), Act::Off);
        assert_eq!(a.idle_start, None);
        // a busy pass in the idle spell starts the count again
        let mut b = w(30.);
        b.step(0., false, 1.);
        b.step(20., true, 1.);
        assert_eq!(b.step(21., false, 1.), Act::Keep);
        assert_eq!(b.step(40., false, 1.), Act::Keep);
        assert_eq!(b.step(51., false, 1.), Act::Off);
        // fan off and idle: nothing, no count
        let mut c = w(0.);
        assert_eq!(c.step(5., false, 0.), Act::Keep);
        assert_eq!(c.idle_start, None);
        // idle_timeout 0: off at the second idle pass
        assert_eq!(c.step(6., false, 0.5), Act::Keep);
        assert_eq!(c.step(7., false, 0.5), Act::Off);
    }
}
