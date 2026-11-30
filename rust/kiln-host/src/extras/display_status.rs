//! extras/display_status.py: M117, M73 and SET_DISPLAY_TEXT, and the
//! display_status status object.

use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::py;

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::misc;
use kiln_config::printer::{Object, Printer};

use crate::load;
use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;

const M73_TIMEOUT: f64 = 5.;

/// `class DisplayStatus`
#[derive(Default)]
pub struct DisplayStatus {
    pub expire_progress: f64,
    pub progress: Option<f64>,
    pub message: Option<String>,
}

// display_status.DisplayStatus.__init__
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = misc::display_status_config(p, config)?;
    load::ported(p, &["M73", "M117", "SET_DISPLAY_TEXT"])?;
    super::modules(p).borrow_mut().x.display = Some(DisplayStatus::default());
    Ok(Rc::new(c))
}

impl Host {
    /// get_status(eventtime)
    pub fn display_status_status(&mut self, eventtime: f64) -> PyVal {
        let d = self.display.as_ref().unwrap();
        let mut progress = d.progress;
        if progress.is_some() && eventtime > d.expire_progress {
            let printing = self.idle_timeout_state(eventtime) == "Printing";
            if !printing {
                self.display.as_mut().unwrap().progress = None;
                progress = None;
            }
        }
        let progress = match progress {
            Some(p) => p,
            None => match &self.vsd {
                Some(v) => v.progress(),
                None => 0.,
            },
        };
        let message = self.display.as_ref().unwrap().message.clone();
        PyVal::dict(vec![("progress", PyVal::Float(progress)), ("message", PyVal::opt_str(&message))])
    }

    /// cmd_M73
    pub fn cmd_m73(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        if let Some(p) = gcmd.get_float("P", Some(None), Check::NONE)? {
            let p = p / 100.;
            let now = self.monotonic();
            let d = self.display.as_mut().unwrap();
            d.progress = Some(py::min2(1., py::max2(0., p)));
            d.expire_progress = now + M73_TIMEOUT;
        }
        Ok(())
    }

    /// cmd_M117
    pub fn cmd_m117(&mut self, gcmd: &mut GCodeCommand) {
        let msg = gcmd.get_raw_command_parameters();
        self.display.as_mut().unwrap().message = if msg.is_empty() { None } else { Some(msg) };
    }

    /// cmd_SET_DISPLAY_TEXT
    pub fn cmd_set_display_text(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let msg = gcmd.get_command_parameters().get("MSG").cloned();
        self.display.as_mut().unwrap().message = msg;
        Ok(())
    }
}
