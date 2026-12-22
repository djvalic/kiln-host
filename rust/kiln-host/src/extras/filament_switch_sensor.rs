//! extras/filament_switch_sensor.py's RunoutHelper at runtime: the state,
//! note_filament_present with its runout and insert events (PAUSE, the
//! templates, event_delay, pause_delay), get_status, QUERY_FILAMENT_SENSOR
//! and SET_FILAMENT_SENSOR. The config reads are kiln-config's shape
//! (modules/kiln.rs `runout_helper`). Its sensors: Kiln's
//! adc_filament_sensor (package E) and batch hw's filament_switch_sensor
//! and filament_motion_sensor (hw_filament.rs), each found by a RunoutRef.

use kiln_config::modules::kiln::RunoutHelper as RunoutConfig;
use kiln_motion::gcode::{Check, GCodeCommand};

use kiln_motion::py;

use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;

/// A RunoutHelper's sensor
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RunoutRef {
    /// an adc_filament_sensor (pkg_e.filament_sensors)
    Adc(usize),
    /// a filament_switch_sensor or filament_motion_sensor (pkg_hw.sensors)
    Hw(usize),
}

/// filament_switch_sensor.RunoutHelper
pub struct RunoutHelper {
    pub name: String,
    pub runout_pause: bool,
    pub has_runout_gcode: bool,
    pub has_insert_gcode: bool,
    /// the templates' scripts (gcode_macro.load_template)
    pub runout_gcode: String,
    pub insert_gcode: String,
    pub pause_delay: f64,
    pub event_delay: f64,
    pub min_event_systime: f64,
    pub filament_present: bool,
    /// gcmd.get_int("ENABLE", 1): a Python int, tested for truth
    pub sensor_enabled: i128,
}

/// What note_filament_present asks for: an event kiln-host can't run
pub enum Event {
    Insert,
    Runout,
}

impl RunoutHelper {
    // RunoutHelper.__init__ (internal state)
    pub fn new(c: &RunoutConfig) -> RunoutHelper {
        RunoutHelper {
            name: c.name.clone(),
            runout_pause: c.runout_pause,
            has_runout_gcode: c.runout_gcode.is_some(),
            has_insert_gcode: c.insert_gcode.is_some(),
            runout_gcode: c.runout_gcode.as_ref().map(|t| t.script.clone()).unwrap_or_default(),
            insert_gcode: c.insert_gcode.as_ref().map(|t| t.script.clone()).unwrap_or_default(),
            pause_delay: c.pause_delay,
            event_delay: c.event_delay,
            min_event_systime: super::pkg_h::NEVER,
            filament_present: false,
            sensor_enabled: 1,
        }
    }

    // RunoutHelper._handle_ready
    pub fn handle_ready(&mut self, monotonic: f64) {
        self.min_event_systime = monotonic + 2.;
    }

    // RunoutHelper.note_filament_present, up to the "printing" status:
    // true when klippy goes on to ask idle_timeout (then `event`)
    pub fn note_filament_present(&mut self, eventtime: f64, is_filament_present: bool) -> bool {
        if is_filament_present == self.filament_present {
            return false;
        }
        self.filament_present = is_filament_present;
        if eventtime < self.min_event_systime || self.sensor_enabled == 0 {
            // do not process during the initialization time, duplicates,
            // during the event delay time, while an event is running, or
            // when the sensor is disabled
            return false;
        }
        true
    }

    // RunoutHelper.note_filament_present, the rest: the filament action
    // of the status change (Some: an event klippy logs and registers)
    pub fn event(&self, is_filament_present: bool, is_printing: bool) -> Option<Event> {
        if is_filament_present {
            if !is_printing && self.has_insert_gcode {
                return Some(Event::Insert);
            }
        } else if is_printing && self.has_runout_gcode {
            return Some(Event::Runout);
        }
        None
    }

    // RunoutHelper.get_status
    pub fn get_status(&self) -> PyVal {
        PyVal::dict(vec![("filament_detected", PyVal::Bool(self.filament_present)), ("enabled", PyVal::Bool(self.sensor_enabled != 0))])
    }

    // RunoutHelper.cmd_QUERY_FILAMENT_SENSOR: the message
    pub fn query_msg(&self) -> String {
        if self.filament_present {
            format!("Filament Sensor {}: filament detected", self.name)
        } else {
            format!("Filament Sensor {}: filament not detected", self.name)
        }
    }

    // RunoutHelper.cmd_SET_FILAMENT_SENSOR
    pub fn cmd_set_filament_sensor(&mut self, gcmd: &GCodeCommand) -> CResult {
        self.sensor_enabled = gcmd.get_int("ENABLE", Some(Some(1)), Check::NONE)?.unwrap();
        Ok(())
    }
}

impl Host {
    /// The RunoutHelper of a sensor
    pub fn runout(&mut self, r: RunoutRef) -> &mut RunoutHelper {
        match r {
            RunoutRef::Adc(i) => &mut self.pkg_e.filament_sensors[i].runout_helper,
            RunoutRef::Hw(i) => &mut self.pkg_hw.sensors[i].runout_helper,
        }
    }

    /// The sensor's section name (its templates' names)
    fn runout_section(&self, r: RunoutRef) -> String {
        match r {
            RunoutRef::Adc(i) => self.pkg_e.filament_sensors[i].full_name.clone(),
            RunoutRef::Hw(i) => self.pkg_hw.sensors[i].full_name.clone(),
        }
    }

    /// The RunoutRef of a SENSOR= mux value
    pub fn runout_by_name(&self, name: &str) -> Option<RunoutRef> {
        if let Some(i) = self.pkg_e.filament_sensors.iter().position(|s| s.runout_helper.name == name) {
            return Some(RunoutRef::Adc(i));
        }
        self.pkg_hw.sensors.iter().position(|s| s.runout_helper.name == name).map(RunoutRef::Hw)
    }

    // RunoutHelper.note_filament_present(eventtime, is_filament_present)
    pub fn runout_note_filament_present(&mut self, r: RunoutRef, eventtime: f64, present: bool) {
        if !self.runout(r).note_filament_present(eventtime, present) {
            return;
        }
        // Determine "printing" status
        let now = self.monotonic();
        let is_printing = self.idle.is_some() && self.idle_timeout_state(now) == "Printing";
        // Perform filament action associated with status change (if any)
        let Some(ev) = self.runout(r).event(present, is_printing) else { return };
        let rh = self.runout(r);
        rh.min_event_systime = kiln_reactor::NEVER;
        let name = rh.name.clone();
        match ev {
            Event::Insert => {
                // insert detected
                kiln_serial::log::info(&format!("Filament Sensor {name}: insert event detected, Time {}", py::fmt_f(now, 2)));
                self.reactor.register_callback(&format!("_insert_event_handler [{name}]"), move |h: &mut Host, _| h.runout_insert_event_handler(r), kiln_reactor::NOW);
            }
            Event::Runout => {
                // runout detected
                kiln_serial::log::info(&format!("Filament Sensor {name}: runout event detected, Time {}", py::fmt_f(now, 2)));
                self.reactor.register_callback(&format!("_runout_event_handler [{name}]"), move |h: &mut Host, et| h.runout_event_handler(r, et), kiln_reactor::NOW);
            }
        }
    }

    // RunoutHelper._runout_event_handler
    fn runout_event_handler(&mut self, r: RunoutRef, eventtime: f64) {
        // Pausing from inside an event requires that the pause portion
        // of pause_resume execute immediately.
        let mut pause_prefix = "";
        if self.runout(r).runout_pause {
            let delay = self.runout(r).pause_delay;
            self.send_pause_command();
            pause_prefix = "PAUSE\n";
            self.pause(eventtime + delay);
        }
        let tpl = self.runout(r).runout_gcode.clone();
        self.runout_exec_gcode(r, pause_prefix, "runout_gcode", &tpl);
    }

    // RunoutHelper._insert_event_handler
    fn runout_insert_event_handler(&mut self, r: RunoutRef) {
        let tpl = self.runout(r).insert_gcode.clone();
        self.runout_exec_gcode(r, "", "insert_gcode", &tpl);
    }

    // RunoutHelper._exec_gcode(prefix, template)
    fn runout_exec_gcode(&mut self, r: RunoutRef, prefix: &str, option: &str, script: &str) {
        let name = format!("{}:{option}", self.runout_section(r));
        let res = super::pkg_j::render(self, &name, script, super::pkg_j::Ctx::Plain).and_then(|s| self.run_script(&format!("{prefix}{s}\nM400")));
        if let Err(e) = res {
            super::pkg_j::log_exception("Script running error", &e.0);
        }
        let delay = self.runout(r).event_delay;
        self.runout(r).min_event_systime = self.monotonic() + delay;
    }

    // RunoutHelper.cmd_QUERY_FILAMENT_SENSOR / cmd_SET_FILAMENT_SENSOR
    pub fn filament_sensor_command(&mut self, r: RunoutRef, name: &str, gcmd: &mut GCodeCommand) -> CResult {
        if name == "SET_FILAMENT_SENSOR" {
            return self.runout(r).cmd_set_filament_sensor(gcmd);
        }
        let msg = self.runout(r).query_msg();
        self.respond_info(&msg, true);
        Ok(())
    }
}
