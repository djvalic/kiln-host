//! extras/firmware_retraction.py: G10/G11 as relative E moves inside a
//! saved G-code state, SET_RETRACTION, GET_RETRACTION.

use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::py;

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::misc;
use kiln_config::printer::{Object, Printer};

use crate::load;
use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;

/// `class FirmwareRetraction`
pub struct FirmwareRetraction {
    pub retract_length: f64,
    pub retract_speed: f64,
    pub unretract_extra_length: f64,
    pub unretract_speed: f64,
    pub unretract_length: f64,
    pub is_retracted: bool,
}

// firmware_retraction.FirmwareRetraction.__init__
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = misc::firmware_retraction_config(p, config)?;
    load::ported(p, &["SET_RETRACTION", "GET_RETRACTION", "G10", "G11"])?;
    super::modules(p).borrow_mut().x.fwr = Some(FirmwareRetraction {
        retract_length: c.retract_length,
        retract_speed: c.retract_speed,
        unretract_extra_length: c.unretract_extra_length,
        unretract_speed: c.unretract_speed,
        unretract_length: c.retract_length + c.unretract_extra_length,
        is_retracted: false,
    });
    Ok(Rc::new(c))
}

impl FirmwareRetraction {

    pub fn get_status(&self) -> PyVal {
        PyVal::dict(vec![
            ("retract_length", PyVal::Float(self.retract_length)),
            ("retract_speed", PyVal::Float(self.retract_speed)),
            ("unretract_extra_length", PyVal::Float(self.unretract_extra_length)),
            ("unretract_speed", PyVal::Float(self.unretract_speed)),
        ])
    }
}

/// Python `"%d" % float` (int() truncation)
fn pct_d(x: f64) -> String {
    format!("{}", x.trunc() as i128)
}

impl Host {
    /// cmd_SET_RETRACTION
    pub fn cmd_set_retraction(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let f = self.fwr.as_ref().unwrap();
        let min0 = Check::minval(0.);
        // minval=1 is an int in the source: its message prints "1"
        let min1 = Check { minval: Some(Num::I(1)), ..Check::NONE };
        let retract_length = gcmd.get_float("RETRACT_LENGTH", Some(Some(f.retract_length)), min0)?.unwrap();
        let retract_speed = gcmd.get_float("RETRACT_SPEED", Some(Some(f.retract_speed)), min1)?.unwrap();
        let unretract_extra_length =
            gcmd.get_float("UNRETRACT_EXTRA_LENGTH", Some(Some(f.unretract_extra_length)), min0)?.unwrap();
        let unretract_speed = gcmd.get_float("UNRETRACT_SPEED", Some(Some(f.unretract_speed)), min1)?.unwrap();
        let f = self.fwr.as_mut().unwrap();
        f.retract_length = retract_length;
        f.retract_speed = retract_speed;
        f.unretract_extra_length = unretract_extra_length;
        f.unretract_speed = unretract_speed;
        f.unretract_length = retract_length + unretract_extra_length;
        f.is_retracted = false;
        Ok(())
    }

    /// cmd_GET_RETRACTION
    pub fn cmd_get_retraction(&mut self) -> CResult {
        let f = self.fwr.as_ref().unwrap();
        let msg = format!(
            "RETRACT_LENGTH={} RETRACT_SPEED={} UNRETRACT_EXTRA_LENGTH={} UNRETRACT_SPEED={}",
            py::fmt_f(f.retract_length, 5),
            py::fmt_f(f.retract_speed, 5),
            py::fmt_f(f.unretract_extra_length, 5),
            py::fmt_f(f.unretract_speed, 5)
        );
        self.respond_info(&msg, true);
        Ok(())
    }

    /// cmd_G10
    pub fn cmd_g10(&mut self) -> CResult {
        let f = self.fwr.as_ref().unwrap();
        if !f.is_retracted {
            let script = format!(
                "SAVE_GCODE_STATE NAME=_retract_state\nG91\nG1 E-{} F{}\nRESTORE_GCODE_STATE NAME=_retract_state",
                py::fmt_f(f.retract_length, 5),
                pct_d(f.retract_speed * 60.)
            );
            self.run_script_from_command(&script)?;
            self.fwr.as_mut().unwrap().is_retracted = true;
        }
        Ok(())
    }

    /// cmd_G11
    pub fn cmd_g11(&mut self) -> CResult {
        let f = self.fwr.as_ref().unwrap();
        if f.is_retracted {
            let script = format!(
                "SAVE_GCODE_STATE NAME=_retract_state\nG91\nG1 E{} F{}\nRESTORE_GCODE_STATE NAME=_retract_state",
                py::fmt_f(f.unretract_length, 5),
                pct_d(f.unretract_speed * 60.)
            );
            self.run_script_from_command(&script)?;
            self.fwr.as_mut().unwrap().is_retracted = false;
        }
        Ok(())
    }
}
