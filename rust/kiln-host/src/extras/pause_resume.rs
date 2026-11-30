//! extras/pause_resume.py: PAUSE (G-code state saved as PAUSE_STATE, the
//! SD print paused or "action:paused"), RESUME (back to the saved position
//! at VELOCITY, the SD print resumed), CLEAR_PAUSE, CANCEL_PRINT. The
//! webhooks endpoints are stage 6.

use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::py;

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::misc;
use kiln_config::printer::{Object, Printer};

use crate::load;
use crate::gcode::CResult;
use crate::printer::Host;

/// `class PauseResume`
pub struct PauseResume {
    pub recover_velocity: f64,
    pub is_paused: bool,
    pub sd_paused: bool,
    pub pause_command_sent: bool,
}

// pause_resume.PauseResume.__init__ (its webhooks endpoints: stage 6)
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = misc::pause_resume_config(p, config)?;
    load::ported(p, &["PAUSE", "RESUME", "CLEAR_PAUSE", "CANCEL_PRINT"])?;
    super::modules(p).borrow_mut().x.pause = Some(PauseResume {
        recover_velocity: c.recover_velocity,
        is_paused: false,
        sd_paused: false,
        pause_command_sent: false,
    });
    Ok(Rc::new(c))
}

impl Host {
    /// is_sd_active()
    fn is_sd_active(&self) -> bool {
        self.vsd.as_ref().is_some_and(|v| v.is_active())
    }

    /// send_pause_command()
    pub fn send_pause_command(&mut self) {
        if !self.pause.as_ref().unwrap().pause_command_sent {
            if self.is_sd_active() {
                // Printing from virtual sd, run pause command
                self.pause.as_mut().unwrap().sd_paused = true;
                self.sd_do_pause();
            } else {
                self.pause.as_mut().unwrap().sd_paused = false;
                self.respond_info("action:paused", true);
            }
            self.pause.as_mut().unwrap().pause_command_sent = true;
        }
    }

    /// cmd_PAUSE
    pub fn cmd_pause(&mut self) -> CResult {
        if self.pause.as_ref().unwrap().is_paused {
            self.respond_info("Print already paused", true);
            return Ok(());
        }
        self.send_pause_command();
        self.run_script_from_command("SAVE_GCODE_STATE NAME=PAUSE_STATE")?;
        self.pause.as_mut().unwrap().is_paused = true;
        Ok(())
    }

    /// send_resume_command()
    fn send_resume_command(&mut self) -> CResult {
        if self.pause.as_ref().unwrap().sd_paused {
            // Printing from virtual sd, run pause command
            self.sd_do_resume()?;
            self.pause.as_mut().unwrap().sd_paused = false;
        } else {
            self.respond_info("action:resumed", true);
        }
        self.pause.as_mut().unwrap().pause_command_sent = false;
        Ok(())
    }

    /// cmd_RESUME
    pub fn cmd_resume(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        if !self.pause.as_ref().unwrap().is_paused {
            self.respond_info("Print is not paused, resume aborted", true);
            return Ok(());
        }
        let rv = self.pause.as_ref().unwrap().recover_velocity;
        let velocity = gcmd.get_float("VELOCITY", Some(Some(rv)), Check::NONE)?.unwrap();
        self.run_script_from_command(&format!(
            "RESTORE_GCODE_STATE NAME=PAUSE_STATE MOVE=1 MOVE_SPEED={}",
            py::fmt_f(velocity, 4)
        ))?;
        self.send_resume_command()?;
        self.pause.as_mut().unwrap().is_paused = false;
        Ok(())
    }

    /// cmd_CLEAR_PAUSE
    pub fn cmd_clear_pause(&mut self) {
        let p = self.pause.as_mut().unwrap();
        p.is_paused = false;
        p.pause_command_sent = false;
    }

    /// cmd_CANCEL_PRINT
    pub fn cmd_cancel_print(&mut self) -> CResult {
        if self.is_sd_active() || self.pause.as_ref().unwrap().sd_paused {
            self.sd_do_cancel();
        } else {
            self.respond_info("action:cancel", true);
        }
        self.cmd_clear_pause();
        Ok(())
    }
}
