//! gcode.py's GCodeDispatch (dispatch, mux commands, responses, the
//! not-ready handlers, its event handlers) and GCodeIO's event handlers;
//! klippy.py's state and shutdown are kiln-config's Printer. Line parsing
//! is kiln-motion's gcode.rs.
//!
//! The command registry is kiln-config's (`printer.gcode`): every module's
//! config shape registers its commands as klippy does (names, mux values,
//! when_not_ready, help texts), the runtime modules name the handlers they
//! implement, gcode_macro's rename_existing moves handlers at
//! klippy:connect. So HELP, mux errors and `status['commands']` list
//! klippy's commands. Running an unported command is an error here; a
//! macro runs through extras/pkg_j.rs (kiln-template).

use kiln_config::gcode_commands::{Cmd, Entry};
use kiln_config::printer::Printer;
use kiln_config::PyVal as CPyVal;
use kiln_motion::gcode::{self as mgcode, GCodeCommand};
use kiln_motion::CommandError;
use kiln_serial::log;

use crate::load::on;
use crate::printer::Host;
use crate::pyval;

pub type CResult = Result<(), CommandError>;

/// Marks a Python exception that is not a command error (klippy:
/// 'Internal error on command', shutdown)
pub const INTERNAL: &str = "\u{0}internal:";

pub fn internal(msg: impl Into<String>) -> CommandError {
    CommandError(format!("{INTERNAL}{}", msg.into()))
}

pub fn is_internal(e: &CommandError) -> bool {
    e.0.starts_with(INTERNAL)
}

pub fn cerr(msg: impl Into<String>) -> CommandError {
    CommandError(msg.into())
}

/// extras/error_mcu.py message_shutdown
pub const MESSAGE_SHUTDOWN: &str = "\nOnce the underlying issue is corrected, use the\n\"FIRMWARE_RESTART\" command to reset the firmware, reload the\nconfig, and restart the host software.\nPrinter is shutdown\n";

/// gcode.py `GCodeDispatch`, its runtime part (the command registry is
/// kiln-config's, on the Printer: `printer.gcode`)
pub struct GCodeDispatch {
    pub is_printer_ready: bool,
    pub is_fileinput: bool,
    /// [edge_trace]: responses go to the log ("edge_out: ...")
    pub edge_trace: bool,
    pub software_version: String,
    /// need_ack of the lines being run (innermost last), with the
    /// greenlet that runs each: a gcmd's ack is its own (a callback's
    /// run_script_from_command can pause while the G-code greenlet's
    /// command runs on)
    pub ack: Vec<(kiln_reactor::Gid, bool)>,
}

impl GCodeDispatch {
    pub fn new(is_fileinput: bool, software_version: String) -> GCodeDispatch {
        GCodeDispatch { is_printer_ready: false, is_fileinput, edge_trace: false, software_version, ack: Vec::new() }
    }
}

/// klippy.py: start_args['software_version'], util.get_git_version's
/// fallback for a klippy without git: the .version file next to it
pub fn software_version(p: &Printer) -> String {
    let dir = kiln_config::modules::heaters::klippy_dir(p);
    match std::fs::read_to_string(format!("{dir}/.version")) {
        Ok(v) => v.trim().to_string(),
        Err(_) => "?".to_string(),
    }
}

/// gcode.add_early_printer_objects: GCodeDispatch's and GCodeIO's event
/// handlers, before the config (Printer.__init__)
pub fn add_early_printer_objects(p: &mut Printer) {
    // GCodeDispatch
    on(p, "klippy:ready", |h, _| {
        h.gcode.is_printer_ready = true;
        h.respond_state("Ready");
        Ok(())
    });
    on(p, "klippy:shutdown", |h, _| {
        if !h.gcode.is_printer_ready {
            return Ok(());
        }
        h.gcode.is_printer_ready = false;
        h.respond_state("Shutdown");
        Ok(())
    });
    on(p, "klippy:disconnect", |h, _| {
        h.respond_state("Disconnect");
        Ok(())
    });
    // GCodeIO
    on(p, "klippy:ready", |h, _| {
        h.gcode_io_handle_ready();
        Ok(())
    });
    on(p, "klippy:shutdown", |h, _| {
        if !h.gcode_io_ready {
            return Ok(());
        }
        h.gcode_io_ready = false;
        if h.gcode.is_fileinput {
            h.request_exit("error_exit");
        }
        Ok(())
    });
    on(p, "klippy:analyze_shutdown", |h, _| {
        let log_lines: Vec<(f64, String)> = h.gcode_io.input_log.iter().cloned().collect();
        let mut out = vec![format!("Dumping gcode input {} blocks", log_lines.len())];
        for (t, data) in &log_lines {
            out.push(format!("Read {}: {}", kiln_motion::py::fmt_f(*t, 6), pyval::repr_str(data)));
        }
        log::info(&out.join("\n"));
        Ok(())
    });
}

impl Host {
    // ---- responses (gcode.py) ----

    /// respond_raw(msg): the output handlers (only edge_trace's in batch
    /// mode; GCodeIO registers none for file input)
    pub fn respond_raw(&mut self, msg: &str) {
        // ---- L ----
        // GCodeIO._respond_raw (the -I tty: its output handler comes first)
        crate::live::gcode_io_respond_raw(self, msg);
        crate::live::replay::on_out(msg);
        // ---- L end ----
        if self.gcode.edge_trace {
            for line in msg.split('\n') {
                log::info(&format!("edge_out: {line}"));
            }
        }
        // webhooks' GCodeHelper (registered at its first subscribe_output)
        crate::extras::pkg_w::output(self, msg);
    }

    /// respond_info(msg, log)
    pub fn respond_info(&mut self, msg: &str, log_it: bool) {
        if log_it {
            log::info(msg);
        }
        let s = kiln_motion::py::strip(msg);
        let lines: Vec<&str> = s.split('\n').map(kiln_motion::py::strip).collect();
        self.respond_raw(&format!("// {}", lines.join("\n// ")));
    }

    /// _respond_error(msg)
    pub fn respond_error(&mut self, msg: &str) {
        log::warning(msg);
        let s = kiln_motion::py::strip(msg);
        let lines: Vec<&str> = s.split('\n').collect();
        if lines.len() > 1 {
            self.respond_info(&lines.join("\n"), false);
        }
        self.respond_raw(&format!("!! {}", kiln_motion::py::strip(lines[0])));
        if self.gcode.is_fileinput {
            self.request_exit("error_exit");
        }
    }

    /// _respond_state(state)
    pub fn respond_state(&mut self, state: &str) {
        self.respond_info(&format!("Klipper state: {state}"), false);
    }

    /// gcmd.ack(msg)
    pub fn ack(&mut self, msg: Option<&str>) -> bool {
        let gid = self.reactor.current();
        match self.gcode.ack.iter_mut().rev().find(|(g, _)| *g == gid).map(|(_, a)| a) {
            Some(a) if *a => {
                *a = false;
                let m = match msg {
                    Some(m) if !m.is_empty() => format!("ok {m}"),
                    _ => "ok".to_string(),
                };
                self.respond_raw(&m);
                true
            }
            _ => false,
        }
    }

    /// printer.request_exit(result)
    pub fn request_exit(&mut self, result: &'static str) {
        self.printer.request_exit(result);
    }

    // ---- processing ----

    /// _process_commands(commands, need_ack). With need_ack false the first
    /// error is returned (raised) after it was reported.
    pub fn process_commands(&mut self, lines: &[String], need_ack: bool) -> CResult {
        for line in lines {
            self.process_one(line, need_ack)?;
        }
        Ok(())
    }

    fn process_one(&mut self, line: &str, need_ack: bool) -> CResult {
        let mut gcmd = mgcode::parse_line(line);
        let cmd = gcmd.command.clone();
        let gid = self.reactor.current();
        self.gcode.ack.push((gid, need_ack));
        let handler = self.printer.gcode.handlers(self.gcode.is_printer_ready).get(&cmd).cloned();
        let r = match handler {
            Some(h) => self.call(&h, &mut gcmd),
            None => self.cmd_default(&mut gcmd),
        };
        let mut raise = None;
        if let Err(e) = r {
            if is_internal(&e) {
                let msg = format!("Internal error on command:\"{cmd}\"");
                // logging.exception: the message (the traceback is Python's)
                log::error(&msg);
                self.invoke_shutdown(&msg);
                self.respond_error(&msg);
            } else {
                self.n_errors += 1;
                self.respond_error(&e.0);
                if let Err(e) = self.send_event("gcode:command_error", &[]) {
                    log::error(&format!("gcode:command_error: {}", e.msg));
                }
            }
            if !need_ack {
                raise = Some(e);
            }
        }
        if raise.is_none() {
            self.ack(None);
        }
        if let Some(i) = self.gcode.ack.iter().rposition(|(g, _)| *g == gid) {
            self.gcode.ack.remove(i);
        }
        match raise {
            Some(e) => Err(e),
            None => Ok(()),
        }
    }

    /// The handler, with _get_extended_params for extended commands
    pub fn call(&mut self, h: &Entry, gcmd: &mut GCodeCommand) -> CResult {
        if h.extended {
            mgcode::get_extended_params(gcmd)?;
        }
        self.call_cmd(&h.h, gcmd)
    }

    fn call_cmd(&mut self, h: &Cmd, gcmd: &mut GCodeCommand) -> CResult {
        match h {
            Cmd::Ported(name) => self.builtin(name, gcmd),
            Cmd::Mux(cmd) => self.cmd_mux(&cmd.clone(), gcmd),
            Cmd::Macro(n) => self.run_macro(&n.clone(), gcmd),
            Cmd::Unported(n) => Err(cerr(format!("kiln-host: {n} is not ported yet"))),
            // a module's runtime wrapper around prev (stage 7)
            Cmd::Wrapped(by, prev) => {
                let (by, prev) = (*by, prev.clone());
                match crate::extras::wrapped(self, by, &prev, gcmd) {
                    Some(r) => r,
                    None => Err(cerr(format!("kiln-host: the command wrapper '{by}' is not ported yet"))),
                }
            }
        }
    }

    /// run_script_from_command(script)
    pub fn run_script_from_command(&mut self, script: &str) -> CResult {
        let lines: Vec<String> = script.split('\n').map(str::to_string).collect();
        self.process_commands(&lines, false)
    }

    /// run_script(script): with the G-code mutex
    pub fn run_script(&mut self, script: &str) -> CResult {
        self.gcode_mutex_lock();
        let r = self.run_script_from_command(script);
        self.gcode_mutex_unlock();
        r
    }

    /// gcode.create_gcode_command(command, commandline, params)
    pub fn create_gcode_command(command: &str, commandline: &str, params: Vec<(&str, String)>) -> GCodeCommand {
        GCodeCommand {
            command: command.to_string(),
            commandline: commandline.to_string(),
            params: params.into_iter().map(|(k, v)| (k.to_string(), v)).collect(),
        }
    }

    // ---- the special handlers ----

    /// cmd_default(gcmd)
    pub fn cmd_default(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let cmd = gcmd.command.clone();
        if cmd == "M105" {
            // Don't warn about temperature requests when not ready
            self.ack(Some("T:0"));
            return Ok(());
        }
        if cmd == "M21" {
            // Don't warn about sd card init when not ready
            return Ok(());
        }
        if !self.gcode.is_printer_ready {
            return Err(cerr(self.printer.state_message.clone()));
        }
        if cmd.is_empty() {
            if !gcmd.commandline.is_empty() {
                log::debug(&gcmd.commandline);
            }
            return Ok(());
        }
        if cmd.contains(' ') {
            // Handle M117/M118 gcode with numeric and special characters
            let realcmd = kiln_motion::py::split(&cmd).first().copied().unwrap_or("").to_string();
            if ["M117", "M118", "M23"].contains(&realcmd.as_str())
                && let Some(h) = self.printer.gcode.handlers(self.gcode.is_printer_ready).get(&realcmd).cloned()
            {
                gcmd.command = realcmd;
                return self.call(&h, gcmd);
            }
        } else if (cmd == "M140" || cmd == "M104")
            && !kiln_motion::py::truthy(gcmd.get_float("S", Some(Some(0.)), mgcode::Check::NONE)?.unwrap())
        {
            // Don't warn about requests to turn off heaters when not present
            return Ok(());
        } else if cmd == "M107"
            || (cmd == "M106"
                && (!kiln_motion::py::truthy(gcmd.get_float("S", Some(Some(1.)), mgcode::Check::NONE)?.unwrap())
                    || self.gcode.is_fileinput))
        {
            // Don't warn about requests to turn off fan when fan not present
            return Ok(());
        }
        self.n_unknown += 1;
        self.respond_info(&format!("Unknown command:\"{cmd}\""), true);
        Ok(())
    }

    /// _cmd_mux(command, gcmd)
    fn cmd_mux(&mut self, command: &str, gcmd: &mut GCodeCommand) -> CResult {
        let m = self.printer.gcode.mux.get(command).expect("mux command");
        let key = m.key.clone();
        // the values are str or None (the shapes register them so)
        let values: Vec<(Option<String>, Cmd)> = m
            .values
            .iter()
            .map(|(v, h)| {
                let v = match v {
                    CPyVal::None => None,
                    CPyVal::Str(s) => Some(s.clone()),
                    other => Some(other.py_str()),
                };
                (v, h.clone())
            })
            .collect();
        let has_none = values.iter().any(|(v, _)| v.is_none());
        let key_param = if has_none {
            gcmd.get_command_parameters().get(&key).cloned()
        } else {
            Some(gcmd.get(&key, None)?.unwrap())
        };
        let Some((_, h)) = values.iter().find(|(v, _)| *v == key_param) else {
            let kp = key_param.unwrap_or_default();
            let mut keys = Vec::new();
            let mut guess = String::new();
            for (v, _) in &values {
                let Some(v) = v else { continue };
                keys.push(format!("'{v}'"));
                if !kp.is_empty() && v.contains(kp.as_str()) {
                    guess = format!(". Did you mean '{v}'?");
                }
            }
            if guess.is_empty() {
                guess = format!(". Options: {}", keys.join(", "));
            }
            return Err(cerr(format!("The value '{kp}' is not valid for {key}{guess}")));
        };
        let h = h.clone();
        self.mux_value = key_param;
        self.call_cmd(&h, gcmd)
    }

    /// cmd_M112: emergency stop
    pub fn cmd_m112(&mut self) {
        self.invoke_shutdown("Shutdown due to M112 command");
    }

    /// cmd_M115: firmware version
    fn cmd_m115(&mut self) {
        let msg = format!("FIRMWARE_NAME:Klipper FIRMWARE_VERSION:{}", self.gcode.software_version);
        if !self.ack(Some(&msg)) {
            self.respond_info(&msg, true);
        }
    }

    /// cmd_STATUS
    fn cmd_status(&mut self) -> CResult {
        if self.gcode.is_printer_ready {
            self.respond_state("Ready");
            return Ok(());
        }
        let msg = self.printer.state_message.trim_end_matches(kiln_motion::py::is_space).to_string() + "\nKlipper state: Not ready";
        Err(cerr(msg))
    }

    /// cmd_HELP
    fn cmd_help(&mut self) {
        let mut cmdhelp = Vec::new();
        if !self.gcode.is_printer_ready {
            cmdhelp.push("Printer is not ready - not all commands available.".to_string());
        }
        cmdhelp.push("Available extended commands:".to_string());
        let mut names: Vec<String> = self.printer.gcode.handlers(self.gcode.is_printer_ready).keys().cloned().collect();
        kiln_py::sort(&mut names);
        for cmd in names {
            if let Some(h) = self.printer.gcode.help.get(&cmd) {
                cmdhelp.push(format!("{cmd:<10}: {h}"));
            }
        }
        self.respond_info(&cmdhelp.join("\n"), false);
    }

    /// request_restart(result)
    pub fn request_restart(&mut self, result: &'static str) {
        if self.gcode.is_printer_ready {
            let print_time = self.mh.th.get_last_move_time();
            if result == "exit" {
                log::info(&format!("Exiting (print time {}s)", kiln_motion::py::fmt_f(print_time, 3)));
            }
            // the gcode:request_restart handlers: stepper_enable's
            // motor_off, each Fan's set_speed(0., print_time) (fan.py
            // _handle_request_restart); heaters are turned off by package H
            let arg = kiln_config::printer::EventArg::Val(CPyVal::Float(print_time));
            if let Err(e) = self.send_event("gcode:request_restart", &[arg]) {
                log::error(&format!("request_restart: {}", e.msg));
            }
            kiln_motion::toolhead::dwell(self, 0.500);
            kiln_motion::toolhead::wait_moves(self);
        }
        self.request_exit(result);
    }

    /// klippy.py invoke_shutdown(msg): the klippy:shutdown and
    /// klippy:analyze_shutdown handlers (gcode, gcode_io, the MCUs, the
    /// toolhead, gcode_move, error_mcu, garbage_collection, ...)
    pub fn invoke_shutdown(&mut self, msg: &str) {
        // the modules' printer.invoke_shutdown wrappers (stage 7)
        crate::extras::shutdown_first(self, msg);
        crate::live::replay::on_shutdown(self.printer.in_shutdown_state, msg);
        kiln_config::printer::invoke_shutdown_in(self, |h| &mut h.printer, msg);
    }

    /// gcode_move._handle_analyze_shutdown
    pub fn log_gcode_state(&self) {
        let gm = &self.mh.gm;
        let lst = |v: &[f64]| format!("[{}]", v.iter().map(|x| kiln_motion::py::repr(*x)).collect::<Vec<_>>().join(", "));
        let py_bool = |b: bool| if b { "True" } else { "False" };
        log::info(&format!(
            "gcode state: absolute_coord={} absolute_extrude={} base_position={} last_position={} homing_position={} speed_factor={} extrude_factor={} speed={}",
            py_bool(gm.absolute_coord),
            py_bool(gm.allow_absolute_extrude),
            lst(&gm.base_position),
            lst(&gm.last_position),
            lst(&gm.homing_position),
            kiln_motion::py::repr(gm.speed_factor),
            kiln_motion::py::repr(gm.extrude_factor),
            kiln_motion::py::repr(gm.speed)
        ));
    }

    /// The ported commands by name
    pub fn builtin(&mut self, name: &str, gcmd: &mut GCodeCommand) -> CResult {
        match name {
            // gcode.py
            "M110" => Ok(()),
            "M112" => {
                self.cmd_m112();
                Ok(())
            }
            "M115" => {
                self.cmd_m115();
                Ok(())
            }
            "RESTART" => {
                self.request_restart("restart");
                Ok(())
            }
            "FIRMWARE_RESTART" => {
                self.request_restart("firmware_restart");
                Ok(())
            }
            "ECHO" => {
                let m = gcmd.commandline.clone();
                self.respond_info(&m, false);
                Ok(())
            }
            "STATUS" => self.cmd_status(),
            "HELP" => {
                self.cmd_help();
                Ok(())
            }
            _ => match crate::extras::command(self, name, gcmd) {
                // the wave 2 packages' commands first
                Some(r) => r,
                None => self.module_command(name, gcmd),
            },
        }
    }
}
