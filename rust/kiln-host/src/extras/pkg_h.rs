//! Wave 2 package H: its G-code commands, status objects and runtime
//! state (docs/bleeding-edge.md, "Stage 4 S0" and "Stage 4 H"). Only
//! package H edits this file; its modules go in their own files, declared
//! in mod.rs's "H" block: heaters.rs, heater_bed.rs, thermistor.rs,
//! adc_temperature.rs, temperature_sensor.rs, verify_heater.rs.
//!
//! The heater state is reached from a runtime event or an MCU_adc
//! response through its context: the Host (kiln-host's batch run) or the
//! heater replay (`kiln-host --heater-replay`, heater_replay.rs), which
//! drives the same modules with a stub reactor and stub MCUs.

use std::any::Any;
use std::rc::Rc;
use std::sync::Arc;

use kiln_config::modules::heaters::Heaters as HeatersConfig;
use kiln_config::printer::{EventArg, Printer};
use kiln_motion::gcode::GCodeCommand;

use super::heaters::Heater;
use super::temperature_sensor::SensorGeneric;
use super::verify_heater::HeaterCheck;
use crate::gcode::CResult;
use crate::mcu_pins::McuIo;
use crate::printer::Host;
use crate::pyval::PyVal;

/// reactor.NEVER, reactor.NOW
pub const NEVER: f64 = 9999999999999999.;
pub const NOW: f64 = 0.;

/// A sensor of gcode_id_to_sensor / TEMPERATURE_WAIT
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SensorRef {
    Heater(usize),
    Generic(usize),
}

/// A reactor timer of the package's modules
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Timer {
    /// verify_heater's check_event of State.checks[i]
    Check(usize),
}

/// The heater replay's trace of what the modules do (logging, every
/// Heater.set_pwm -> MCU_pwm.set_pwm call); None: kiln-host's log
pub trait Trace {
    fn log(&self, level: &str, msg: &str);
    fn set_pwm(&self, heater: &str, print_time: f64, value: f64);
}

/// The MCUs' estimated_print_time(eventtime)
#[derive(Clone, Copy, Debug, Default)]
pub enum Clock {
    /// batch mode: klippy's dummy_estimated_print_time, 0
    #[default]
    Batch,
    /// eventtime - offset (the heater replay's stub clock)
    Offset(f64),
}

/// The package's runtime state (Host.pkg_h; Modules.pkg_h while the
/// config loads)
#[derive(Default)]
pub struct State {
    /// heaters.Heater in creation order (PrinterHeaters.heaters)
    pub heaters: Vec<Heater>,
    /// temperature_sensor objects in creation order
    pub sensors: Vec<SensorGeneric>,
    /// verify_heater objects in creation order
    pub checks: Vec<HeaterCheck>,
    /// sorted(gcode_id_to_sensor.items()) (made at klippy:ready)
    pub gcode_ids: Vec<(String, SensorRef)>,
    /// PrinterHeaters.has_started
    pub has_started: bool,
    /// PrinterHeaters.get_status's lists (copied at klippy:ready)
    pub available_heaters: Vec<String>,
    pub available_sensors: Vec<String>,
    pub available_monitors: Vec<String>,
    /// per MCU index: the send side (klippy:connect)
    pub ios: Vec<Option<Arc<dyn McuIo>>>,
    pub clock: Clock,
    pub trace: Option<Rc<dyn Trace>>,
    /// start_args 'debugoutput' (batch mode)
    pub fileoutput: bool,
    /// the reactor timers of the package in registration order, with
    /// their waketime (batch mode registers none)
    pub timers: Vec<(Timer, f64)>,
    // ---- M ----
    /// live mode: each MCU's board (Host.w's order), for
    /// estimated_print_time
    pub live_mcus: Vec<Option<Arc<kiln_serial::mcu::Mcu>>>,
    /// live mode: a timer registered becomes a reactor timer (the hook
    /// registers it), kept by its index
    pub live_timer: Option<Rc<dyn Fn(usize, &str, f64) -> kiln_reactor::Timer<Host>>>,
    pub reactor_timers: Vec<Option<kiln_reactor::Timer<Host>>>,
    pub live_reactor: Option<crate::world::HostReactor>,
    // ---- M end ----
}

/// logging.LEVEL(msg) to the trace or kiln-host's log
pub fn log_to(trace: Option<&dyn Trace>, level: &str, msg: &str) {
    match trace {
        Some(t) => t.log(level, msg),
        None => match level {
            "ERROR" => kiln_serial::log::error(msg),
            "WARNING" => kiln_serial::log::warning(msg),
            _ => kiln_serial::log::info(msg),
        },
    }
}

impl State {
    pub fn log(&self, level: &str, msg: &str) {
        log_to(self.trace.as_deref(), level, msg);
    }

    /// mcu.estimated_print_time(eventtime)
    pub fn estimated_print_time(&self, eventtime: f64) -> f64 {
        self.estimated_print_time_of(0, eventtime)
    }

    /// The `mcu` index's estimated_print_time(eventtime) (live mode: that
    /// board's clock; batch mode and the replay: one clock)
    pub fn estimated_print_time_of(&self, mcu: usize, eventtime: f64) -> f64 {
        if let Some(Some(m)) = self.live_mcus.get(mcu) {
            return m.estimated_print_time(eventtime);
        }
        match self.clock {
            Clock::Batch => 0.,
            Clock::Offset(o) => eventtime - o,
        }
    }

    /// reactor.register_timer(callback, waketime): its index
    pub fn register_timer(&mut self, t: Timer, waketime: f64) -> usize {
        self.timers.push((t, waketime));
        let i = self.timers.len() - 1;
        // the callback's name with its object's (HeaterCheck.heater_name)
        let name = match t {
            Timer::Check(c) => format!("check_event [{}]", self.checks[c].heater_name),
        };
        let rt = self.live_timer.as_ref().map(|f| f(i, &name, waketime));
        self.reactor_timers.push(rt);
        i
    }

    /// reactor.update_timer(timer, waketime)
    pub fn update_timer(&mut self, t: usize, waketime: f64) {
        self.timers[t].1 = waketime;
        if let (Some(Some(rt)), Some(r)) = (self.reactor_timers.get(t), self.live_reactor.as_ref()) {
            r.update_timer(rt, waketime);
        }
    }

    /// The sensor callback of an MCU_adc report (PrinterADCtoTemperature
    /// .adc_callback, then the heater's or the sensor's
    /// temperature_callback). An exception is logged, as a serial
    /// callback's.
    pub fn sensor_callback(&mut self, s: SensorRef, samples: &[(f64, f64)]) {
        let r = match s {
            SensorRef::Heater(i) => self.heaters[i].sensor.adc().ok_or_else(|| "kiln-host: not an ADC sensor".to_string()).and_then(|a| a.adc_callback(samples)).and_then(|(read_time, temp)| {
                let mcu = self.heaters[i].out.mcu_pwm.mcu;
                let io = self.ios.get(mcu).cloned().flatten().ok_or("kiln-host: the heater's MCU is not connected")?;
                let trace = self.trace.clone();
                self.heaters[i].temperature_callback(&*io, trace.as_deref(), read_time, temp).map_err(super::heaters::callback_error)
            }),
            SensorRef::Generic(i) => match self.sensors[i].sensor.adc() {
                Some(a) => a.adc_callback(samples).map(|(read_time, temp)| {
                    if let Some(n) = self.sensors[i].temperature_callback(read_time, temp)
                        && let Some(r) = &self.live_reactor
                    {
                        kick_next(r, i, n);
                    }
                }),
                None => Ok(()),
            },
        };
        if let Err(e) = r {
            self.log("ERROR", &format!("Exception in serial callback: {e}"));
        }
    }

    // PrinterHeaters._handle_ready: gcode_id_to_sensor sorted, the status
    // lists (the config shape's PrinterHeaters)
    pub fn ready_lists(&mut self, p: &Printer) -> kiln_config::Result<()> {
        let Ok(ph) = p.lookup::<HeatersConfig>("heaters") else { return Ok(()) };
        let ph = ph.borrow();
        let mut ids = Vec::new();
        for (gcode_id, sensor_name) in ph.gcode_id_to_sensor.iter() {
            let s = if let Some(i) = self.heaters.iter().position(|h| &h.name == sensor_name) {
                SensorRef::Heater(i)
            } else if let Some(i) = self.sensors.iter().position(|s| &s.full_name == sensor_name) {
                SensorRef::Generic(i)
            } else {
                return Err(crate::load::not_ported(format!("the sensor of gcode_id {gcode_id} ({sensor_name})")));
            };
            ids.push((gcode_id.to_string(), s));
        }
        // sorted(items()): by gcode_id (unique keys)
        kiln_py::sort_by(&mut ids, |a, b| a.0.cmp(&b.0));
        self.gcode_ids = ids;
        self.available_heaters = ph.available_heaters.clone();
        self.available_sensors = ph.available_sensors.clone();
        self.available_monitors = ph.available_monitors.clone();
        Ok(())
    }
}

/// The package state of a runtime context (the Host, or the heater
/// replay's)
pub fn state_of(cx: &mut dyn Any) -> &mut State {
    parts(cx).1
}

/// The printer and the package state of a runtime context
pub fn parts(cx: &mut dyn Any) -> (&mut Printer, &mut State) {
    if cx.is::<Host>() {
        let h = cx.downcast_mut::<Host>().unwrap();
        return (&mut h.printer, &mut h.pkg_h);
    }
    #[cfg(feature = "test-harness")]
    {
        let r = cx.downcast_mut::<crate::heater_replay::Replay>().expect("kiln-host: a heater event without its context");
        (&mut r.printer, &mut r.state)
    }
    #[cfg(not(feature = "test-harness"))]
    panic!("kiln-host: a heater event without its context")
}

/// printer.register_event_handler(event, f) for a handler of the
/// package's state (in the Host and in the heater replay)
pub fn on_state(p: &mut Printer, event: &str, f: impl Fn(&Printer, &mut State, &[EventArg]) -> kiln_config::Result<()> + 'static) {
    p.register_ctx_event_handler(
        event,
        Rc::new(move |cx, args| {
            let (p, st) = parts(cx);
            f(p, st, args).map(|_| None)
        }),
    );
}

/// printer.register_event_handler(event, f) for a handler that only
/// kiln-host's batch run has (the boards, the G-code registry): the
/// heater replay skips it
pub fn on_host(p: &mut Printer, event: &str, f: fn(&mut Host) -> kiln_config::Result<()>) {
    p.register_ctx_event_handler(
        event,
        Rc::new(move |cx, _| match cx.downcast_mut::<Host>() {
            Some(h) => f(h).map(|_| None),
            None => Ok(None),
        }),
    );
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    Some(match name {
        "TURN_OFF_HEATERS" => {
            h.pkg_h.turn_off_all_heaters();
            Ok(())
        }
        "M105" => h.cmd_m105(),
        "SET_HEATER_TEMPERATURE" => h.cmd_set_heater_temperature(gcmd),
        "TEMPERATURE_WAIT" => h.cmd_temperature_wait(gcmd),
        "M104" => h.cmd_m104(gcmd, false),
        "M109" => h.cmd_m104(gcmd, true),
        "M140" => h.cmd_m140(gcmd, false),
        "M190" => h.cmd_m140(gcmd, true),
        _ => return None,
    })
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    let _ = eventtime;
    let st = &h.pkg_h;
    if name == "heaters" {
        if !h.printer.has_object("heaters") {
            return None;
        }
        let l = |v: &Vec<String>| PyVal::List(v.iter().map(|s| PyVal::str(s)).collect());
        // PrinterHeaters.get_status: its lists as they are now (filled
        // while the config loads; stage 17: a status before klippy:ready,
        // live-replay l84)
        if let Ok(ph) = h.printer.lookup::<HeatersConfig>("heaters") {
            let ph = ph.borrow();
            return Some(Ok(PyVal::dict(vec![
                ("available_heaters", l(&ph.available_heaters)),
                ("available_sensors", l(&ph.available_sensors)),
                ("available_monitors", l(&ph.available_monitors)),
            ])));
        }
        return Some(Ok(PyVal::dict(vec![
            ("available_heaters", l(&st.available_heaters)),
            ("available_sensors", l(&st.available_sensors)),
            ("available_monitors", l(&st.available_monitors)),
        ])));
    }
    if let Some(i) = st.heater_by_name(name) {
        if name == "extruder" {
            return Some(Ok(h.extruder_status(i)));
        }
        return Some(Ok(st.heaters[i].get_status()));
    }
    // (a temperature_fan's sensor: its status is the fan's, package O's)
    if let Some(s) = st.sensors.iter().find(|s| s.full_name == name && s.fan.is_none()) {
        return Some(Ok(s.get_status()));
    }
    // stage 12: temperature_host and temperature_combined objects
    if let Some(v) = super::sensors::status(h, name) {
        return Some(Ok(v));
    }
    None
}

/// temperature_probe._temp_callback's register_async_callback(
/// self._check_kick_next) for package H's sensor `i` (hw2_tprobe.rs)
pub fn kick_next(r: &crate::world::HostReactor, i: usize, name: &'static str) {
    r.register_async_callback(name, move |h: &mut crate::printer::Host, _| h.tp_check_kick_next(i), kiln_reactor::NOW);
}
