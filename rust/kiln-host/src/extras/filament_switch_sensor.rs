//! extras/filament_switch_sensor.py's RunoutHelper at runtime: the state,
//! note_filament_present, get_status, QUERY_FILAMENT_SENSOR and
//! SET_FILAMENT_SENSOR. The config reads are kiln-config's shape
//! (modules/kiln.rs `runout_helper`). The runout and insert events run
//! Jinja templates (stage 5): reaching one is a kiln-host limit. Batch
//! mode never does: the sensor's value never changes after its first
//! check, which comes before min_event_systime (ready + 2 s).

use kiln_config::modules::kiln::RunoutHelper as RunoutConfig;
use kiln_motion::gcode::{Check, GCodeCommand};

use crate::gcode::CResult;
use crate::pyval::PyVal;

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
