//! The G-code commands of this stage wired to the toolhead, as klippy's
//! GCodeDispatch (gcode.py `_process_commands`, `cmd_default`,
//! `_respond_error`, `respond_info`) and ToolHeadCommandHelper
//! (toolhead.py: G4, M400, SET_VELOCITY_LIMIT, M204) do it, with
//! gcode_move's event handlers (toolhead:set_position,
//! toolhead:manual_move, gcode:command_error).

use crate::config::Config;
use crate::error::{CommandError, ConfigError};
use crate::gcode::{self, Check, GCodeCommand, Num};
use crate::gcode_move::{self, GCodeMove, MotionRoot};
use crate::py;
use crate::reactor::{DripCompletion, McuClock, Reactor};
use crate::sink::MoveSink;
use crate::toolhead::{ThHost, ToolHead, ToolheadObserver};

pub struct MotionHost {
    pub th: ToolHead,
    pub gm: GCodeMove,
    /// gcode.respond_raw output
    pub respond: Box<dyn FnMut(&str)>,
}

/// The replay's root: its toolhead pauses through its own reactor
impl ThHost for MotionHost {
    fn th(&mut self) -> &mut ToolHead {
        &mut self.th
    }
    fn pause(&mut self, waketime: f64) -> f64 {
        ThHost::pause(&mut self.th, waketime)
    }
}

impl MotionRoot for MotionHost {
    fn gm(&mut self) -> &mut GCodeMove {
        &mut self.gm
    }
}

impl MotionHost {
    /// Config load, then "klippy:ready" (gcode_move takes the toolhead
    /// position).
    pub fn from_config(
        cfg: &Config,
        reactor: Box<dyn Reactor>,
        mcu: Box<dyn McuClock>,
        sink: Box<dyn MoveSink>,
        observer: Box<dyn ToolheadObserver>,
        respond: Box<dyn FnMut(&str)>,
    ) -> Result<MotionHost, ConfigError> {
        let th = ToolHead::from_config(cfg, reactor, mcu, sink, observer)?;
        let mut gm = GCodeMove::new();
        gm.handle_ready(&th);
        Ok(MotionHost { th, gm, respond })
    }

    /// gcode.respond_info(msg)
    pub fn respond_info(&mut self, msg: &str) {
        let lines: Vec<&str> = py::strip(msg).split('\n').map(py::strip).collect();
        (self.respond)(&format!("// {}", lines.join("\n// ")));
    }

    /// gcode._respond_error(msg)
    pub fn respond_error(&mut self, msg: &str) {
        let lines: Vec<&str> = py::strip(msg).split('\n').collect();
        if lines.len() > 1 {
            self.respond_info(&lines.join("\n"));
        }
        (self.respond)(&format!("!! {}", py::strip(lines[0])));
    }

    /// One line through GCodeDispatch.run_script: on a command error, the
    /// error is reported, "gcode:command_error" resets gcode_move's
    /// position, and the error is returned.
    pub fn run_line(&mut self, line: &str) -> Result<(), CommandError> {
        let mut gcmd = gcode::parse_line(line);
        let r = self.dispatch(&mut gcmd);
        if let Err(e) = &r {
            self.respond_error(&e.0);
            self.gm.reset_last_position(&self.th);
        }
        r
    }

    /// GCodeDispatch's handler lookup for this stage's commands (cmd_default
    /// for the rest); the caller reports errors (see run_line).
    pub fn dispatch(&mut self, gcmd: &mut GCodeCommand) -> Result<(), CommandError> {
        let cmd = gcmd.command.clone();
        let extended = matches!(
            cmd.as_str(),
            "SET_VELOCITY_LIMIT" | "SET_GCODE_OFFSET" | "SAVE_GCODE_STATE" | "RESTORE_GCODE_STATE"
        );
        if extended {
            gcode::get_extended_params(gcmd)?;
        }
        if matches!(cmd.as_str(), "G1" | "G0") {
            return gcode_move::cmd_g1(self, gcmd);
        }
        if cmd == "SET_GCODE_OFFSET" {
            return gcode_move::cmd_set_gcode_offset(self, gcmd);
        }
        if cmd == "RESTORE_GCODE_STATE" {
            return gcode_move::cmd_restore_gcode_state(self, gcmd);
        }
        let gm = &mut self.gm;
        match cmd.as_str() {
            "G20" => gm.cmd_g20(),
            "G21" => Ok(()),
            "M82" => {
                gm.cmd_m82();
                Ok(())
            }
            "M83" => {
                gm.cmd_m83();
                Ok(())
            }
            "G90" => {
                gm.cmd_g90();
                Ok(())
            }
            "G91" => {
                gm.cmd_g91();
                Ok(())
            }
            "G92" => gm.cmd_g92(gcmd),
            "M114" => {
                let s = gm.cmd_m114();
                (self.respond)(&s);
                Ok(())
            }
            "M220" => gm.cmd_m220(gcmd),
            "M221" => gm.cmd_m221(gcmd),
            "SAVE_GCODE_STATE" => gm.cmd_save_gcode_state(gcmd),
            "G4" => self.cmd_g4(gcmd),
            "M400" => {
                self.th.wait_moves();
                Ok(())
            }
            "SET_VELOCITY_LIMIT" => self.cmd_set_velocity_limit(gcmd),
            "M204" => self.cmd_m204(gcmd),
            _ => self.cmd_default(gcmd),
        }
    }

    /// ToolHeadCommandHelper.cmd_G4 (dwell)
    fn cmd_g4(&mut self, gcmd: &GCodeCommand) -> Result<(), CommandError> {
        let delay = gcmd.get_float("P", Some(Some(0.)), Check::minval(0.))?.unwrap() / 1000.;
        self.th.dwell(delay);
        Ok(())
    }

    /// ToolHeadCommandHelper.cmd_SET_VELOCITY_LIMIT
    fn cmd_set_velocity_limit(&mut self, gcmd: &GCodeCommand) -> Result<(), CommandError> {
        let max_velocity = gcmd.get_float("VELOCITY", Some(None), Check::above(0.))?;
        let max_accel = gcmd.get_float("ACCEL", Some(None), Check::above(0.))?;
        let square_corner_velocity = gcmd.get_float("SQUARE_CORNER_VELOCITY", Some(None), Check::minval(0.))?;
        let min_cruise_ratio = gcmd.get_float(
            "MINIMUM_CRUISE_RATIO",
            Some(None),
            Check { minval: Some(Num::F(0.)), below: Some(Num::F(1.)), ..Check::NONE },
        )?;
        let (mv, ma, scv, mcr) =
            self.th.set_max_velocities(max_velocity, max_accel, square_corner_velocity, min_cruise_ratio);
        let msg = format!(
            "max_velocity: {}\nmax_accel: {}\nminimum_cruise_ratio: {}\nsquare_corner_velocity: {}",
            py::fmt_f(mv, 6),
            py::fmt_f(ma, 6),
            py::fmt_f(mcr, 6),
            py::fmt_f(scv, 6)
        );
        // (Kiln: rollover header only, not logged; issue #40)
        if max_velocity.is_none()
            && max_accel.is_none()
            && square_corner_velocity.is_none()
            && min_cruise_ratio.is_none()
        {
            self.respond_info(&msg);
        }
        Ok(())
    }

    /// ToolHeadCommandHelper.cmd_M204
    fn cmd_m204(&mut self, gcmd: &GCodeCommand) -> Result<(), CommandError> {
        // Use S for accel
        let accel = match gcmd.get_float("S", Some(None), Check::above(0.))? {
            Some(a) => a,
            None => {
                // Use minimum of P and T for accel
                let p = gcmd.get_float("P", Some(None), Check::above(0.))?;
                let t = gcmd.get_float("T", Some(None), Check::above(0.))?;
                match (p, t) {
                    (Some(p), Some(t)) => py::min2(p, t),
                    _ => {
                        let m = format!("Invalid M204 command \"{}\"", gcmd.commandline);
                        self.respond_info(&m);
                        return Ok(());
                    }
                }
            }
        };
        self.th.set_max_velocities(None, Some(accel), None, None);
        Ok(())
    }

    /// GCodeDispatch.cmd_default (printer ready, batch input off)
    fn cmd_default(&mut self, gcmd: &GCodeCommand) -> Result<(), CommandError> {
        let cmd = gcmd.command.as_str();
        if cmd == "M105" || cmd == "M21" || cmd.is_empty() {
            return Ok(());
        }
        if !cmd.contains(' ') {
            if (cmd == "M140" || cmd == "M104") && !py::truthy(gcmd.get_float("S", Some(Some(0.)), Check::NONE)?.unwrap()) {
                // Don't warn about requests to turn off heaters when not present
                return Ok(());
            }
            if cmd == "M107"
                || (cmd == "M106" && !py::truthy(gcmd.get_float("S", Some(Some(1.)), Check::NONE)?.unwrap()))
            {
                // Don't warn about requests to turn off fan when fan not present
                return Ok(());
            }
        }
        let m = format!("Unknown command:\"{cmd}\"");
        self.respond_info(&m);
        Ok(())
    }

    /// toolhead.set_position + "toolhead:set_position"
    pub fn set_position(&mut self, newpos: &[f64], homing_axes: &str) -> Result<(), CommandError> {
        self.th.set_position(newpos, homing_axes)?;
        self.gm.reset_last_position(&self.th);
        Ok(())
    }

    /// toolhead.manual_move + "toolhead:manual_move"
    pub fn manual_move(&mut self, coord: &[Option<f64>], speed: f64) -> Result<(), CommandError> {
        self.th.manual_move(coord, speed)?;
        self.gm.reset_last_position(&self.th);
        Ok(())
    }

    /// toolhead.drip_move (homing and probing)
    pub fn drip_move(&mut self, newpos: &[f64], speed: f64, c: &mut dyn DripCompletion) -> Result<(), CommandError> {
        self.th.drip_move(newpos, speed, c)
    }
}
