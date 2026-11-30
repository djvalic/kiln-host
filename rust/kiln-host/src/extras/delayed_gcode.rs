//! extras/delayed_gcode.py: timers that run a G-code script, and
//! UPDATE_DELAYED_GCODE (a mux command on ID).
//!
//! The script is a gcode_macro template, rendered through
//! extras/pkg_j.rs; a render error is logged as klippy's "Script running
//! error".

use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::py;

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::misc;
use kiln_config::printer::{Object, Printer};

use crate::load;
use crate::gcode::CResult;
use crate::printer::Host;
use kiln_reactor::NEVER;

/// `class DelayedGcode`
pub struct DelayedGcode {
    pub name: String,
    pub section: String,
    /// the `gcode` option (a template)
    pub timer_gcode: String,
    pub duration: f64,
    pub timer: Option<kiln_reactor::Timer<Host>>,
    pub inside_timer: bool,
    pub repeat: bool,
}

// delayed_gcode.DelayedGcode.__init__
pub fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = misc::delayed_gcode_config(p, config)?;
    p.gcode.set_mux_handler(
        "UPDATE_DELAYED_GCODE",
        &kiln_config::PyVal::Str(c.name.clone()),
        kiln_config::gcode_commands::Cmd::Ported("UPDATE_DELAYED_GCODE"),
    )?;
    let i = {
        let b = super::modules(p);
        let mut b = b.borrow_mut();
        b.x.delayed.push(DelayedGcode {
            name: c.name.clone(),
            section: config.get_name().to_string(),
            timer_gcode: c.timer_gcode.script.clone(),
            duration: c.duration,
            timer: None,
            inside_timer: false,
            repeat: false,
        });
        b.x.delayed.len() - 1
    };
    // _handle_ready: the timer
    load::on_with(p, "klippy:ready", move |h, _| {
        let now = h.monotonic();
        let d = &h.delayed[i];
        let waketime = if py::truthy(d.duration) { now + d.duration } else { NEVER };
        // the name as the live replay's trace has it (DelayedGcode.name)
        let tname = format!("_gcode_timer_event [{}]", d.name);
        let t = h.reactor.register_timer(
            &tname,
            Rc::new(move |h: &mut Host, eventtime| h.delayed_timer_event(i, eventtime)),
            waketime,
        );
        h.delayed[i].timer = Some(t);
        Ok(())
    });
    Ok(Rc::new(c))
}

impl Host {
    /// _gcode_timer_event(eventtime): returns the next waketime
    pub fn delayed_timer_event(&mut self, i: usize, eventtime: f64) -> f64 {
        self.delayed[i].inside_timer = true;
        let name = format!("{}:gcode", self.delayed[i].section);
        let script = self.delayed[i].timer_gcode.clone();
        match super::pkg_j::render(self, &name, &script, super::pkg_j::Ctx::Plain) {
            Ok(script) => {
                let r = self.run_script(&script);
                if let Err(e) = r {
                    // logging.exception (the traceback is Python's)
                    super::pkg_j::log_exception("Script running error", &e.0);
                }
            }
            // the render's gcode.error, caught there (logging.exception)
            Err(e) => super::pkg_j::log_exception("Script running error", &e.0),
        }
        let d = &mut self.delayed[i];
        let mut nextwake = NEVER;
        if d.repeat {
            nextwake = eventtime + d.duration;
        }
        d.inside_timer = false;
        d.repeat = false;
        nextwake
    }

    /// cmd_UPDATE_DELAYED_GCODE
    pub fn cmd_update_delayed_gcode(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let id = self.mux_value.clone().unwrap_or_default();
        let i = self.delayed.iter().position(|d| d.name == id).unwrap();
        let duration = gcmd.get_float("DURATION", None, Check::minval(0.))?.unwrap();
        let now = self.monotonic();
        let d = &mut self.delayed[i];
        d.duration = duration;
        if d.inside_timer {
            d.repeat = duration != 0.;
        } else {
            let waketime = if py::truthy(duration) { now + duration } else { NEVER };
            let t = d.timer.clone().unwrap();
            self.reactor.update_timer(&t, waketime);
        }
        Ok(())
    }
}
