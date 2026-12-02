//! klippy/gcode.py GCodeDispatch's command registry: register_command /
//! register_mux_command with the config errors they raise (a name used
//! twice, an invalid extended command name, a mux key or value clash),
//! each command's handler, help text and when_not_ready flag, and the mux
//! tables. The config shapes register commands by name; a runtime port
//! (kiln-host) then names the handlers it implements (`set_handler`,
//! `set_mux_handler`). Parsing and dispatch are the embedder's.

use crate::configfile::Shared;
use crate::error::{Error, Result};
use crate::py::PyVal;
use crate::pyconf::OrderedMap;
use serde_json::json;
use std::collections::HashMap;

/// A command's handler
#[derive(Clone, Debug, PartialEq)]
pub enum Cmd {
    /// a handler of the runtime port, by name
    Ported(&'static str),
    /// GCodeDispatch._cmd_mux for this command (the name it was
    /// registered under, also after a rename)
    Mux(String),
    /// a gcode_macro (its alias)
    Macro(String),
    /// a command of a module without a runtime port (the command name)
    Unported(String),
    /// a runtime port's wrapper (`register_command(cmd, wrapper(prev))`
    /// at run time, ad5x_config's guards): the wrapper by name, and the
    /// handler it calls (prev, with its _get_extended_params)
    Wrapped(&'static str, Box<Entry>),
}

/// A registered handler
#[derive(Clone, Debug, PartialEq)]
pub struct Entry {
    pub h: Cmd,
    /// register_command wrapped it in _get_extended_params
    pub extended: bool,
}

/// mux_commands[cmd] = (key, {value: handler})
#[derive(Clone, Debug)]
pub struct MuxCmd {
    pub key: String,
    pub values: Vec<(PyVal, Cmd)>,
}

#[derive(Default)]
pub struct GCodeCommands {
    /// ready_gcode_handlers (insertion order)
    pub ready: OrderedMap<Entry>,
    /// base_gcode_handlers (when_not_ready)
    pub base: OrderedMap<Entry>,
    /// gcode_help (never removed, as gcode.py)
    pub help: HashMap<String, String>,
    /// gcode_help's keys in insertion order (a dict)
    pub help_keys: Vec<String>,
    pub mux: OrderedMap<MuxCmd>,
    /// the handler register_command(cmd, None) last removed per name
    /// (gcode_macro's rename_existing moves it to the new name)
    pub removed: HashMap<String, Entry>,
    /// a new number (process-wide) at each change through these methods:
    /// kiln-host's cached gcode status is rebuilt when it differs
    pub version: u32,
}

/// The next GCodeCommands.version (unique in the process, so a new table
/// never has an old table's number)
fn next_version() -> u32 {
    use std::sync::atomic::{AtomicU32, Ordering};
    static V: AtomicU32 = AtomicU32::new(1);
    V.fetch_add(1, Ordering::Relaxed)
}

/// The help of klippy's commands Kiln's macros rename (gcode_help.rs has
/// the macros' texts for those names): the text the command is first
/// registered with, so gcode_help's key has klippy's place
fn builtin_help(cmd: &str) -> Option<&'static str> {
    Some(match cmd {
        "BED_MESH_CALIBRATE" => "Perform Mesh Bed Leveling",
        "SET_GCODE_OFFSET" => "Set a virtual offset to g-code positions",
        "SCREWS_TILT_CALCULATE" => "Tool to help adjust bed leveling screws by calculating the number of turns to level it.",
        "PAUSE" => "Pauses the current print",
        "RESUME" => "Resumes the print from a pause",
        "CANCEL_PRINT" => "Cancel the current print",
        _ => return None,
    })
}

/// GCodeDispatch.is_traditional_gcode
pub fn is_traditional_gcode(cmd: &str) -> bool {
    let up = cmd.to_uppercase();
    let Some(first) = up.split(crate::py::isspace).find(|s| !s.is_empty()) else { return false };
    let mut chars = first.chars();
    let Some(c0) = chars.next() else { return false };
    let rest: String = chars.collect();
    if crate::py::parse_float(&rest).is_err() {
        return false;
    }
    let c1 = rest.chars().next();
    c0.is_uppercase() && c1.is_some_and(|c| c.is_ascii_digit())
}

impl GCodeCommands {
    /// gcode_help's keys in dict order
    pub fn help_order(&self) -> Vec<String> {
        self.help_keys.clone()
    }

    /// GCodeDispatch.__init__: the commands it registers before the config
    pub fn new() -> GCodeCommands {
        let mut g = GCodeCommands::default();
        for c in ["M110", "M112", "M115", "RESTART", "FIRMWARE_RESTART", "ECHO", "STATUS", "HELP"] {
            g.register_inner(c, Some(Cmd::Ported(c)), true).unwrap();
        }
        g
    }

    /// register_command(cmd, func, when_not_ready, desc); `h` None removes
    /// the command (func None). The help is klippy's for that name.
    fn register_inner(&mut self, cmd: &str, h: Option<Cmd>, when_not_ready: bool) -> Result<()> {
        self.version = next_version();
        let Some(h) = h else {
            if let Some(old) = self.ready.remove(cmd) {
                self.removed.insert(cmd.to_string(), old);
            }
            self.base.remove(cmd);
            return Ok(());
        };
        if self.ready.contains(cmd) {
            return Err(Error::config(format!("gcode command {cmd} already registered")));
        }
        let mut extended = false;
        if !is_traditional_gcode(cmd) {
            let chars: Vec<char> = cmd.chars().collect();
            let alnum = !cmd.is_empty() && cmd.replace('_', "A").chars().all(|c| c.is_alphanumeric());
            if cmd.to_uppercase() != cmd
                || !alnum
                || chars.first().is_some_and(|c| c.is_ascii_digit())
                || chars.get(1).is_some_and(|c| c.is_ascii_digit())
            {
                return Err(Error::config(format!("Can't register '{cmd}' as it is an invalid name")));
            }
            extended = true;
        }
        let e = Entry { h, extended };
        self.ready.insert(cmd, e.clone());
        if when_not_ready {
            self.base.insert(cmd, e);
        }
        // configfile.py registers SAVE_CONFIG with its own help; Kiln's
        // ad5x_setup registers it again with the text gcode_help.rs has
        let first = (cmd == "SAVE_CONFIG" && !self.help.contains_key(cmd)).then_some("Overwrite config file and restart");
        if let Some(d) = first.or_else(|| crate::gcode_help::help(cmd)).or_else(|| builtin_help(cmd)) {
            if self.help.insert(cmd.to_string(), d.to_string()).is_none() {
                self.help_keys.push(cmd.to_string());
            }
        }
        Ok(())
    }

    /// GCodeDispatch.register_command (remove: func is None); the handler
    /// is `Unported` until the runtime port names its own
    pub fn register_command(&mut self, shared: &Shared, cmd: &str, remove: bool, when_not_ready: bool) -> Result<()> {
        self.version = next_version();
        let i = shared.rec("register_command", vec![("cmd", json!(cmd)), ("remove", json!(remove))]);
        let h = if remove { None } else { Some(Cmd::Unported(cmd.to_string())) };
        let r = self.register_inner(cmd, h, when_not_ready);
        if let Err(e) = &r {
            shared.trace.borrow_mut().set(i, "err", json!(e.msg));
        }
        r
    }

    /// `prev = register_command(cmd, None)`, then `register_command(cmd,
    /// wrapper(prev))` when there was one: the command moves to the end
    /// of the ready handlers with its handler (a wrapper that calls it);
    /// no longer when_not_ready
    pub fn reregister(&mut self, shared: &Shared, cmd: &str) -> Result<()> {
        self.version = next_version();
        shared.rec("register_command", vec![("cmd", json!(cmd)), ("remove", json!(true))]);
        let Some(prev) = self.ready.remove(cmd) else {
            self.base.remove(cmd);
            return Ok(());
        };
        self.base.remove(cmd);
        shared.rec("register_command", vec![("cmd", json!(cmd)), ("remove", json!(false))]);
        self.ready.insert(cmd, prev);
        Ok(())
    }

    /// `prev = register_command(cmd, None)`, then, when there was one,
    /// `register_command(cmd, wrapper(prev))`: as `reregister`, and the
    /// handler becomes the runtime port's wrapper `by` around prev. False
    /// when cmd had no handler (nothing registered then).
    pub fn wrap(&mut self, shared: &Shared, cmd: &str, by: &'static str) -> Result<bool> {
        self.version = next_version();
        let had = self.ready.contains(cmd);
        self.reregister(shared, cmd)?;
        if !had {
            return Ok(false);
        }
        let prev = self.ready.get(cmd).cloned().unwrap();
        // the wrapper is registered as a new function: _get_extended_params
        // again when cmd is an extended command (prev keeps its own)
        let extended = !is_traditional_gcode(cmd);
        self.ready.insert(cmd, Entry { h: Cmd::Wrapped(by, Box::new(prev)), extended });
        Ok(true)
    }

    /// GCodeDispatch.register_mux_command
    pub fn register_mux_command(&mut self, shared: &Shared, cmd: &str, key: &str, value: &PyVal) -> Result<()> {
        self.version = next_version();
        let i = shared.rec("register_mux_command", vec![("cmd", json!(cmd)), ("key", json!(key)), ("value", value.to_json())]);
        let r = self.mux_inner(cmd, key, value);
        if let Err(e) = &r {
            shared.trace.borrow_mut().set(i, "err", json!(e.msg));
        }
        r
    }

    fn mux_inner(&mut self, cmd: &str, key: &str, value: &PyVal) -> Result<()> {
        self.version = next_version();
        if !self.mux.contains(cmd) {
            self.register_inner(cmd, Some(Cmd::Mux(cmd.to_string())), false)?;
            self.mux.insert(cmd, MuxCmd { key: key.to_string(), values: Vec::new() });
        }
        let m = self.mux.get_mut(cmd).unwrap();
        if m.key != key {
            return Err(Error::config(format!(
                "mux command {cmd} {key} {} may have only one key ({})",
                value.py_str(),
                m.key
            )));
        }
        if m.values.iter().any(|(v, _)| v.py_eq(value)) {
            // Python prints the dict of values to handlers; the handlers'
            // reprs (with addresses) can't be reproduced
            let d: Vec<String> = m.values.iter().map(|(v, _)| format!("{}: <handler>", v.py_repr())).collect();
            return Err(Error::config(format!(
                "mux command {cmd} {key} {} already registered ({{{}}})",
                value.py_str(),
                d.join(", ")
            )));
        }
        m.values.push((value.clone(), Cmd::Unported(cmd.to_string())));
        Ok(())
    }

    /// The runtime port's handler for a registered command (in both
    /// tables). Err: the command isn't registered (a port bug: the shape
    /// and the port disagree).
    pub fn set_handler(&mut self, cmd: &str, h: Cmd) -> Result<()> {
        self.version = next_version();
        let Some(e) = self.ready.get_mut(cmd) else {
            return Err(Error::internal("KeyError", format!("set_handler: gcode command {cmd} is not registered")));
        };
        e.h = h.clone();
        if let Some(b) = self.base.get_mut(cmd) {
            b.h = h;
        }
        Ok(())
    }

    /// The runtime port's handler for one value of a mux command
    pub fn set_mux_handler(&mut self, cmd: &str, value: &PyVal, h: Cmd) -> Result<()> {
        self.version = next_version();
        let v = self.mux.get_mut(cmd).and_then(|m| m.values.iter_mut().find(|(v, _)| v.py_eq(value)));
        let Some((_, mh)) = v else {
            return Err(Error::internal(
                "KeyError",
                format!("set_mux_handler: mux command {cmd} has no value {}", value.py_repr()),
            ));
        };
        *mh = h;
        Ok(())
    }

    /// Every value of a mux command gets the same handler
    pub fn set_mux_handlers(&mut self, cmd: &str, h: Cmd) -> Result<()> {
        self.version = next_version();
        let Some(m) = self.mux.get_mut(cmd) else {
            return Err(Error::internal("KeyError", format!("set_mux_handlers: no mux command {cmd}")));
        };
        for (_, mh) in &mut m.values {
            *mh = h.clone();
        }
        Ok(())
    }

    /// gcode_help[cmd] = desc
    pub fn set_help(&mut self, cmd: &str, desc: &str) {
        self.version = next_version();
        if self.help.insert(cmd.to_string(), desc.to_string()).is_none() {
            self.help_keys.push(cmd.to_string());
        }
    }

    /// A register_command the trace doesn't see (before the config:
    /// configfile.PrinterConfig's SAVE_CONFIG)
    pub fn register_untraced(&mut self, cmd: &str) -> Result<()> {
        self.version = next_version();
        self.register_inner(cmd, Some(Cmd::Unported(cmd.to_string())), false)
    }

    /// gcode_macro.GCodeMacro.handle_connect after the renames: the
    /// handler the alias had goes to `rename` (wrapped again if that is an
    /// extended name), "Renamed builtin of 'ALIAS'"; the alias is the
    /// macro now.
    pub fn finish_rename(&mut self, alias: &str, rename: &str, macro_desc: &str) -> Result<()> {
        self.version = next_version();
        let Some(prev) = self.removed.get(alias).cloned() else {
            return Err(Error::internal("KeyError", format!("rename of {alias}: no previous handler")));
        };
        self.set_handler(rename, prev.h.clone())?;
        if prev.extended {
            for t in [&mut self.ready, &mut self.base] {
                if let Some(e) = t.get_mut(rename) {
                    e.extended = true;
                }
            }
        }
        self.set_help(rename, &format!("Renamed builtin of '{alias}'"));
        self.set_handler(alias, Cmd::Macro(alias.to_string()))?;
        self.set_help(alias, macro_desc);
        Ok(())
    }

    /// The handlers in use: ready, or when_not_ready only
    pub fn handlers(&self, is_printer_ready: bool) -> &OrderedMap<Entry> {
        if is_printer_ready { &self.ready } else { &self.base }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // ad5x_config._install_guards: register_command(cmd, None), then
    // register_command(cmd, guarded(prev)): the command moves to the end,
    // its handler is the wrapper around prev
    #[test]
    fn wrap_at_runtime() {
        let sh = Shared::default();
        let mut g = GCodeCommands::new();
        g.register_command(&sh, "BED_MESH_CALIBRATE", false, false).unwrap();
        g.set_handler("BED_MESH_CALIBRATE", Cmd::Ported("BED_MESH_CALIBRATE")).unwrap();
        g.register_command(&sh, "M117", false, true).unwrap();
        assert!(g.wrap(&sh, "BED_MESH_CALIBRATE", "guard").unwrap());
        assert!(g.wrap(&sh, "M117", "guard").unwrap());
        assert!(!g.wrap(&sh, "LINE_PURGE", "guard").unwrap());
        assert!(!g.ready.contains("LINE_PURGE"));
        let keys: Vec<&String> = g.ready.keys().collect();
        assert_eq!(&keys[keys.len() - 2..], &["BED_MESH_CALIBRATE", "M117"]);
        let e = g.ready.get("BED_MESH_CALIBRATE").unwrap();
        assert!(e.extended);
        assert_eq!(e.h, Cmd::Wrapped("guard", Box::new(Entry { h: Cmd::Ported("BED_MESH_CALIBRATE"), extended: true })));
        let e = g.ready.get("M117").unwrap();
        assert!(!e.extended);
        assert_eq!(e.h, Cmd::Wrapped("guard", Box::new(Entry { h: Cmd::Unported("M117".into()), extended: false })));
        // no longer when_not_ready
        assert!(!g.base.contains("M117"));
        // a second wrapper goes around the first
        assert!(g.wrap(&sh, "M117", "outer").unwrap());
        let Cmd::Wrapped("outer", inner) = &g.ready.get("M117").unwrap().h else { panic!() };
        assert!(matches!(inner.h, Cmd::Wrapped("guard", _)));
    }

    #[test]
    fn names() {
        assert!(is_traditional_gcode("G28"));
        assert!(is_traditional_gcode("m106 S1"));
        assert!(!is_traditional_gcode("G"));
        assert!(!is_traditional_gcode("SET_PIN"));
        let sh = Shared::default();
        let mut g = GCodeCommands::new();
        g.register_command(&sh, "SET_PIN", false, false).unwrap();
        assert_eq!(g.register_command(&sh, "SET_PIN", false, false).unwrap_err().msg, "gcode command SET_PIN already registered");
        assert_eq!(g.register_command(&sh, "Set_x", false, false).unwrap_err().msg, "Can't register 'Set_x' as it is an invalid name");
        assert_eq!(g.register_command(&sh, "A1B", false, false).unwrap_err().msg, "Can't register 'A1B' as it is an invalid name");
        g.register_mux_command(&sh, "SET_FAN_SPEED", "FAN", &"a".into()).unwrap();
        assert_eq!(
            g.register_mux_command(&sh, "SET_FAN_SPEED", "X", &"b".into()).unwrap_err().msg,
            "mux command SET_FAN_SPEED X b may have only one key (FAN)"
        );
    }

    #[test]
    fn handlers_help_rename() {
        let sh = Shared::default();
        let mut g = GCodeCommands::new();
        assert_eq!(g.help.get("HELP").map(String::as_str), Some("Report the list of available extended G-Code commands"));
        g.register_command(&sh, "PAUSE", false, false).unwrap();
        assert_eq!(g.ready.get("PAUSE").unwrap().h, Cmd::Unported("PAUSE".into()));
        g.set_handler("PAUSE", Cmd::Ported("PAUSE")).unwrap();
        assert!(g.set_handler("NOPE", Cmd::Ported("NOPE")).is_err());
        // gcode_macro PAUSE with rename_existing: BASE_PAUSE
        g.register_command(&sh, "PAUSE", true, false).unwrap();
        g.register_command(&sh, "BASE_PAUSE", false, false).unwrap();
        g.register_command(&sh, "PAUSE", false, false).unwrap();
        g.finish_rename("PAUSE", "BASE_PAUSE", "my pause").unwrap();
        let e = g.ready.get("BASE_PAUSE").unwrap();
        assert_eq!((&e.h, e.extended), (&Cmd::Ported("PAUSE"), true));
        assert_eq!(g.help["BASE_PAUSE"], "Renamed builtin of 'PAUSE'");
        assert_eq!(g.ready.get("PAUSE").unwrap().h, Cmd::Macro("PAUSE".into()));
        assert_eq!(g.help["PAUSE"], "my pause");
        // mux handlers per value
        g.register_mux_command(&sh, "MANUAL_STEPPER", "STEPPER", &"a".into()).unwrap();
        g.register_mux_command(&sh, "MANUAL_STEPPER", "STEPPER", &"b".into()).unwrap();
        g.set_mux_handler("MANUAL_STEPPER", &"b".into(), Cmd::Ported("MANUAL_STEPPER")).unwrap();
        let m = g.mux.get("MANUAL_STEPPER").unwrap();
        assert_eq!(m.values[0].1, Cmd::Unported("MANUAL_STEPPER".into()));
        assert_eq!(m.values[1].1, Cmd::Ported("MANUAL_STEPPER"));
        assert_eq!(g.ready.get("MANUAL_STEPPER").unwrap().h, Cmd::Mux("MANUAL_STEPPER".into()));
    }
}
