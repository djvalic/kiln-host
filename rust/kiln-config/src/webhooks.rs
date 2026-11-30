//! klippy/webhooks.py WebHooks' endpoint registry as the config sees it:
//! register_endpoint / register_mux_endpoint with the errors they raise
//! (a path used twice, a mux key or value clash), in registration order.
//! The config shapes register the endpoints where klippy's modules do; a
//! runtime port (kiln-host's webhooks) takes the list and names the
//! handlers it implements.

use crate::configfile::Shared;
use crate::error::{Error, Result};
use crate::py::PyVal;
use serde_json::json;

/// An endpoint: a plain one (the module's callback) or a mux endpoint
/// (_handle_mux: key and the values in order)
#[derive(Clone, Debug)]
pub enum Endpoint {
    /// WebHooks', GCodeHelper's and QueryStatusHelper's own (registered
    /// before the config)
    Builtin,
    /// a module's callback
    Module,
    Mux { key: String, values: Vec<PyVal> },
}

#[derive(Clone, Debug)]
pub struct Endpoints {
    /// _endpoints (insertion order)
    pub list: Vec<(String, Endpoint)>,
}

impl Default for Endpoints {
    fn default() -> Self {
        Self::new()
    }
}

impl Endpoints {
    /// WebHooks.__init__, GCodeHelper.__init__, QueryStatusHelper.__init__
    /// (add_early_printer_objects, before the config: not traced)
    pub fn new() -> Endpoints {
        let list = [
            "list_endpoints",
            "info",
            "emergency_stop",
            "register_remote_method",
            "gcode/help",
            "gcode/script",
            "gcode/restart",
            "gcode/firmware_restart",
            "gcode/subscribe_output",
            "objects/list",
            "objects/query",
            "objects/subscribe",
        ]
        .iter()
        .map(|p| (p.to_string(), Endpoint::Builtin))
        .collect();
        Endpoints { list }
    }

    fn insert(&mut self, path: &str, e: Endpoint) -> Result<()> {
        if self.list.iter().any(|(p, _)| p == path) {
            // WebRequestError (a gcode.CommandError, not a config error)
            return Err(Error::internal("webhooks.WebRequestError", "Path already registered to an endpoint"));
        }
        self.list.push((path.to_string(), e));
        Ok(())
    }

    /// WebHooks.register_endpoint
    pub fn register_endpoint(&mut self, shared: &Shared, path: &str) -> Result<()> {
        let i = shared.rec("register_endpoint", vec![("path", json!(path))]);
        let r = self.insert(path, Endpoint::Module);
        if let Err(e) = &r {
            shared.trace.borrow_mut().set(i, "err", json!(e.msg));
        }
        r
    }

    /// WebHooks.register_mux_endpoint
    pub fn register_mux_endpoint(&mut self, shared: &Shared, path: &str, key: &str, value: &PyVal) -> Result<()> {
        let i = shared.rec("register_mux_endpoint", vec![("path", json!(path)), ("key", json!(key)), ("value", value.to_json())]);
        let r = self.mux_inner(path, key, value);
        if let Err(e) = &r {
            shared.trace.borrow_mut().set(i, "err", json!(e.msg));
        }
        r
    }

    fn mux_inner(&mut self, path: &str, key: &str, value: &PyVal) -> Result<()> {
        let pos = self.list.iter().position(|(p, e)| p == path && matches!(e, Endpoint::Mux { .. }));
        let i = match pos {
            Some(i) => i,
            None => {
                self.insert(path, Endpoint::Mux { key: key.to_string(), values: Vec::new() })?;
                self.list.len() - 1
            }
        };
        let Endpoint::Mux { key: prev_key, values } = &mut self.list[i].1 else { unreachable!() };
        if prev_key != key {
            return Err(Error::config(format!(
                "mux endpoint {path} {key} {} may have only one key ({prev_key})",
                value.py_str()
            )));
        }
        if values.iter().any(|v| v.py_eq(value)) {
            // Python prints the dict of values to callbacks (bound methods
            // with addresses): not reproduced
            let d: Vec<String> = values.iter().map(|v| format!("{}: <handler>", v.py_repr())).collect();
            return Err(Error::config(format!(
                "mux endpoint {path} {key} {} already registered ({{{}}})",
                value.py_str(),
                d.join(", ")
            )));
        }
        values.push(value.clone());
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn errors() {
        let sh = Shared::default();
        let mut e = Endpoints::new();
        assert_eq!(e.register_endpoint(&sh, "info").unwrap_err().msg, "Path already registered to an endpoint");
        e.register_endpoint(&sh, "bed_mesh/dump_mesh").unwrap();
        let err = e.register_endpoint(&sh, "bed_mesh/dump_mesh").unwrap_err();
        assert_eq!(err.kind, crate::ErrorKind::Internal("webhooks.WebRequestError".into()));
        e.register_mux_endpoint(&sh, "lis2dw/dump_lis2dw", "sensor", &"lis2dw".into()).unwrap();
        assert_eq!(
            e.register_mux_endpoint(&sh, "lis2dw/dump_lis2dw", "name", &"x".into()).unwrap_err().msg,
            "mux endpoint lis2dw/dump_lis2dw name x may have only one key (sensor)"
        );
        assert!(e.register_mux_endpoint(&sh, "lis2dw/dump_lis2dw", "sensor", &"lis2dw".into()).unwrap_err().msg.contains("already registered"));
        // a plain endpoint's path as a mux endpoint
        assert_eq!(e.register_mux_endpoint(&sh, "info", "k", &"v".into()).unwrap_err().msg, "Path already registered to an endpoint");
        assert_eq!(e.list.len(), 14);
    }
}
