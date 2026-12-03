//! Kiln's klipper/extras/adc_filament_sensor.py (the AD5X toolhead
//! filament sensor on an analog input) at runtime: the check timer on the
//! query_adc ADC, the RunoutHelper (filament_switch_sensor.rs), its status
//! under both names and the two commands. The config reads are
//! kiln-config's shape (modules/kiln.rs), the ADC name check at connect
//! is its connect check; the ADC itself is package H's MCU_adc
//! ("temperature_sensor filamentValue" on the AD5X).
//!
//! The check timer (`_check`, registered at NOW in klippy:connect, then
//! every check_interval) is a reactor timer: the first timer pass after
//! ready (after the first G-code read) reads the ADC.
//! In batch mode no ADC report arrives: get_last_value() is (0., 0.), so
//! that first check finds filament present (0.0 <= present_below), and
//! nothing changes after it.

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::kiln::{self as shape, AdcFilamentSensor as SensorConfig};
use kiln_config::printer::{Object, Printer};
use kiln_config::{PyVal as CPyVal, Result};
use kiln_motion::py;

use super::filament_switch_sensor::{Event, RunoutHelper};
use crate::load;
use crate::mcu_pins::McuAdc;
use crate::printer::Host;

/// adc_filament_sensor.AdcFilamentSensor
pub struct AdcFilamentSensor {
    /// config.get_name(), and the "filament_switch_sensor NAME" alias
    pub full_name: String,
    pub alias: String,
    pub adc_name: String,
    pub below: f64,
    pub above: f64,
    pub interval: f64,
    pub value: Option<f64>,
    /// query_adc's MCU_adc (klippy:connect)
    pub adc: Option<Rc<McuAdc>>,
    /// the check timer (None: not registered)
    pub timer: Option<kiln_reactor::Timer<Host>>,
    pub runout_helper: RunoutHelper,
}

// adc_filament_sensor.load_config_prefix (AdcFilamentSensor.__init__)
pub fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let o = shape::adc_filament_sensor_load_config_prefix(p, config)?;
    let c = o.clone().downcast::<SensorConfig>().map_err(|_| load::not_ported("adc_filament_sensor object"))?;
    let name = c.runout_helper.name.clone();
    let i = {
        let b = super::modules(p);
        let mut b = b.borrow_mut();
        let st = &mut b.x.pkg_e;
        st.filament_sensors.push(AdcFilamentSensor {
            full_name: config.get_name().to_string(),
            alias: format!("filament_switch_sensor {}", py::split(config.get_name()).last().copied().unwrap_or("")),
            adc_name: c.adc_name.clone(),
            below: c.below,
            above: c.above,
            interval: c.interval,
            value: None,
            adc: None,
            timer: None,
            runout_helper: RunoutHelper::new(&c.runout_helper),
        });
        st.filament_sensors.len() - 1
    };
    for cmd in ["QUERY_FILAMENT_SENSOR", "SET_FILAMENT_SENSOR"] {
        p.gcode.set_mux_handler(cmd, &CPyVal::Str(name.clone()), Cmd::Ported(cmd))?;
    }
    // RunoutHelper._handle_ready
    load::on_with(p, "klippy:ready", move |h, _| {
        let now = h.monotonic();
        h.pkg_e.filament_sensors[i].runout_helper.handle_ready(now);
        Ok(())
    });
    // AdcFilamentSensor._handle_connect (after the shape's name check)
    load::on_with(p, "klippy:connect", move |h, _| {
        let adc = h.query_adc(&h.pkg_e.filament_sensors[i].adc_name.clone());
        let s = &mut h.pkg_e.filament_sensors[i];
        s.adc = Some(adc.ok_or_else(|| load::not_ported(format!("adc_filament_sensor's ADC '{}' (no MCU_adc of kiln-host)", s.adc_name)))?);
        // reactor.register_timer(self._check, reactor.NOW)
        let t = h.reactor.register_timer(
            "_check",
            Rc::new(move |h: &mut Host, eventtime| h.adc_filament_check(i, eventtime)),
            kiln_reactor::NOW,
        );
        h.pkg_e.filament_sensors[i].timer = Some(t);
        Ok(())
    });
    Ok(o)
}

impl Host {
    /// query_adc.QueryADC.adc[name]: the MCU_adc of a sensor or heater
    /// kiln-host made (package H's)
    pub fn query_adc(&self, name: &str) -> Option<Rc<McuAdc>> {
        if let Some(s) = self.pkg_h.sensors.iter().find(|s| s.full_name == name) {
            return s.sensor.adc().map(|a| a.mcu_adc.clone());
        }
        self.pkg_h.heaters.iter().find(|ht| ht.name == name).and_then(|ht| ht.sensor.adc()).map(|a| a.mcu_adc.clone())
    }

    // AdcFilamentSensor._check
    fn adc_filament_check(&mut self, i: usize, eventtime: f64) -> f64 {
        let (value, present) = {
            let s = &self.pkg_e.filament_sensors[i];
            let value = s.adc.as_ref().map(|a| a.get_last_value().1).unwrap_or(0.);
            (value, value <= s.below || value >= s.above)
        };
        self.pkg_e.filament_sensors[i].value = Some(value);
        let ev = if self.pkg_e.filament_sensors[i].runout_helper.note_filament_present(eventtime, present) {
            // idle_timeout.get_status(reactor.monotonic())["state"]
            let now = self.monotonic();
            let is_printing = self.idle.is_some() && self.idle_timeout_state(now) == "Printing";
            self.pkg_e.filament_sensors[i].runout_helper.event(present, is_printing)
        } else {
            None
        };
        if let Some(ev) = ev {
            // RunoutHelper.note_filament_present: the event logged, then
            // reactor.register_callback(its handler)
            let now = self.monotonic();
            let s = &mut self.pkg_e.filament_sensors[i];
            s.runout_helper.min_event_systime = kiln_reactor::NEVER;
            let name = s.runout_helper.name.clone();
            match ev {
                Event::Insert => {
                    kiln_serial::log::info(&format!("Filament Sensor {name}: insert event detected, Time {}", py::fmt_f(now, 2)));
                    self.reactor.register_callback(&format!("_insert_event_handler [{name}]"), move |h: &mut Host, _| h.runout_insert_event_handler(i), kiln_reactor::NOW);
                }
                Event::Runout => {
                    kiln_serial::log::info(&format!("Filament Sensor {name}: runout event detected, Time {}", py::fmt_f(now, 2)));
                    self.reactor.register_callback(&format!("_runout_event_handler [{name}]"), move |h: &mut Host, et| h.runout_event_handler(i, et), kiln_reactor::NOW);
                }
            }
        }
        eventtime + self.pkg_e.filament_sensors[i].interval
    }

    // ---- M: RunoutHelper's event callbacks ----

    // RunoutHelper._runout_event_handler
    fn runout_event_handler(&mut self, i: usize, eventtime: f64) {
        // Pausing from inside an event requires that the pause portion
        // of pause_resume execute immediately.
        let mut pause_prefix = "";
        let rh = &self.pkg_e.filament_sensors[i].runout_helper;
        if rh.runout_pause {
            let delay = rh.pause_delay;
            self.send_pause_command();
            pause_prefix = "PAUSE\n";
            self.pause(eventtime + delay);
        }
        let tpl = self.pkg_e.filament_sensors[i].runout_helper.runout_gcode.clone();
        self.runout_exec_gcode(i, pause_prefix, "runout_gcode", &tpl);
    }

    // RunoutHelper._insert_event_handler
    fn runout_insert_event_handler(&mut self, i: usize) {
        let tpl = self.pkg_e.filament_sensors[i].runout_helper.insert_gcode.clone();
        self.runout_exec_gcode(i, "", "insert_gcode", &tpl);
    }

    // RunoutHelper._exec_gcode(prefix, template)
    fn runout_exec_gcode(&mut self, i: usize, prefix: &str, option: &str, script: &str) {
        let name = format!("{}:{option}", self.pkg_e.filament_sensors[i].full_name);
        let r = super::pkg_j::render(self, &name, script, super::pkg_j::Ctx::Plain)
            .and_then(|s| self.run_script(&format!("{prefix}{s}\nM400")));
        if let Err(e) = r {
            super::pkg_j::log_exception("Script running error", &e.0);
        }
        let delay = self.pkg_e.filament_sensors[i].runout_helper.event_delay;
        self.pkg_e.filament_sensors[i].runout_helper.min_event_systime = self.monotonic() + delay;
    }
}
