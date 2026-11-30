//! extras/respond.py: M118 and RESPOND (both also when not ready).

use kiln_motion::gcode::GCodeCommand;

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::misc;
use kiln_config::printer::{Object, Printer};

use crate::load;
use crate::gcode::{cerr, CResult};
use crate::printer::Host;

const RESPOND_TYPES: [(&str, &str); 3] = [("echo", "echo:"), ("command", "//"), ("error", "!!")];
const RESPOND_TYPES_NO_SPACE: [(&str, &str); 1] = [("echo_no_space", "echo:")];

/// `class HostResponder`
pub struct HostResponder {
    pub default_prefix: String,
}

// respond.HostResponder.__init__
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = misc::respond_config(p, config)?;
    load::ported(p, &["M118", "RESPOND"])?;
    super::modules(p).borrow_mut().x.responder = Some(HostResponder { default_prefix: c.default_prefix.clone() });
    Ok(Rc::new(c))
}

impl Host {
    /// cmd_M118
    pub fn cmd_m118(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let msg = gcmd.get_raw_command_parameters();
        let p = self.responder.as_ref().unwrap().default_prefix.clone();
        self.respond_raw(&format!("{p} {msg}"));
        Ok(())
    }

    /// cmd_RESPOND
    pub fn cmd_respond(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let mut no_space = false;
        let mut prefix = self.responder.as_ref().unwrap().default_prefix.clone();
        if let Some(t) = gcmd.get_command_parameters().get("TYPE").cloned() {
            let t = t.to_lowercase();
            if let Some((_, p)) = RESPOND_TYPES.iter().find(|(k, _)| *k == t) {
                prefix = p.to_string();
            } else if let Some((_, p)) = RESPOND_TYPES_NO_SPACE.iter().find(|(k, _)| *k == t) {
                prefix = p.to_string();
                no_space = true;
            } else {
                return Err(cerr(format!(
                    "RESPOND TYPE '{t}' is invalid. Must be one of 'echo', 'command', or 'error'"
                )));
            }
        }
        let prefix = gcmd.get("PREFIX", Some(&prefix))?.unwrap();
        let msg = gcmd.get("MSG", Some(""))?.unwrap();
        if no_space {
            self.respond_raw(&format!("{prefix}{msg}"));
        } else {
            self.respond_raw(&format!("{prefix} {msg}"));
        }
        Ok(())
    }
}
