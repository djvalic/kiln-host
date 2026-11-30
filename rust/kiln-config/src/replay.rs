//! Development aid (kiln-config-check --replay KLIPPY_TRACE.json): load a
//! module that isn't ported by replaying what Python klippy did for that
//! section in a trace of the same config (tools/edge-oracle.sh -T): its
//! getter calls (run for real, so tracking, errors and values come from
//! this config layer), nested loads, objects, pins and commands. Lets the
//! ported modules be checked op by op before every module is ported. Not
//! a fallback for real configs: a replay knows only the branches klippy
//! took for that one config.

use crate::configfile::{Choices, ConfigWrapper, Num};
use crate::error::{Error, Result};
use crate::pins::{PinChip, PinParams};
use crate::printer::{Object, Printer};
use crate::py::PyVal;
use serde_json::Value as Json;
use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;

pub struct Replay {
    blocks: HashMap<String, Vec<Json>>,
    add_blocks: Vec<(String, Vec<Json>)>,
    secondary: RefCell<Option<ConfigWrapper>>,
}

struct ReplayChip;
impl PinChip for ReplayChip {
    fn setup_pin(&self, _t: &str, _p: &PinParams) -> Result<Object> {
        Ok(Rc::new(()))
    }
}

/// A traced Python value back as a PyVal (lists become tuples).
pub fn pyval(j: &Json) -> PyVal {
    match j {
        Json::Null => PyVal::None,
        Json::Bool(b) => PyVal::Bool(*b),
        Json::Number(n) => match n.as_i64() {
            Some(i) if !n.is_f64() => PyVal::Int(i),
            _ => PyVal::Float(n.as_f64().unwrap_or(f64::NAN)),
        },
        Json::String(s) => PyVal::Str(s.clone()),
        Json::Array(a) => PyVal::Tuple(a.iter().map(pyval).collect()),
        Json::Object(m) => match m.get("float").and_then(Json::as_str) {
            Some("nan") => PyVal::Float(f64::NAN),
            Some("inf") => PyVal::Float(f64::INFINITY),
            Some("-inf") => PyVal::Float(f64::NEG_INFINITY),
            _ => PyVal::Repr(m.get("repr").and_then(Json::as_str).unwrap_or("").to_string()),
        },
    }
}

fn num(j: &Json) -> Option<Num> {
    match j {
        Json::Number(n) if !n.is_f64() => n.as_i64().map(Num::I),
        Json::Number(n) => n.as_f64().map(Num::F),
        Json::Object(_) => pyval(j).as_f64().map(Num::F),
        _ => None,
    }
}

fn s<'a>(o: &'a Json, k: &str) -> &'a str {
    o.get(k).and_then(Json::as_str).unwrap_or("")
}

fn b(o: &Json, k: &str) -> bool {
    o.get(k).and_then(Json::as_bool).unwrap_or(false)
}

impl Replay {
    pub fn load(path: &str) -> std::result::Result<Replay, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
        let j: Json = serde_json::from_str(&text).map_err(|e| format!("{path}: {e}"))?;
        let ops = j.get("ops").and_then(Json::as_array).ok_or(format!("{path}: no ops"))?;
        let depth = |o: &Json| o.get("depth").and_then(Json::as_u64).unwrap_or(0);
        let mut blocks = HashMap::new();
        let mut add_blocks = Vec::new();
        for (i, o) in ops.iter().enumerate() {
            let op = s(o, "op");
            let is_load = op == "load" && !b(o, "loaded");
            let is_add = op == "begin_add_printer_objects";
            if !is_load && !is_add {
                continue;
            }
            let d = depth(o);
            let mut body = Vec::new();
            for c in &ops[i + 1..] {
                let cd = depth(c);
                if cd <= d {
                    break;
                }
                if cd == d + 1 {
                    body.push(c.clone());
                }
            }
            if is_load {
                blocks.entry(s(o, "sec").to_string()).or_insert(body);
            } else {
                add_blocks.push((s(o, "module").to_string(), body));
            }
        }
        Ok(Replay { blocks, add_blocks, secondary: RefCell::new(None) })
    }

    pub fn has_block(&self, section: &str) -> bool {
        self.blocks.contains_key(section)
    }

    /// Labels of klippy's add_printer_objects blocks (pins, mcu, toolhead)
    pub fn add_blocks(&self) -> Vec<String> {
        self.add_blocks.iter().map(|(l, _)| l.clone()).collect()
    }

    pub fn run_add_block(&self, p: &mut Printer, config: &ConfigWrapper, label: &str) -> Result<()> {
        let body = self.add_blocks.iter().find(|(l, _)| l == label).map(|(_, b)| b.clone()).unwrap_or_default();
        self.run(p, config, &body)
    }

    pub fn run_block(&self, p: &mut Printer, config: &ConfigWrapper, section: &str) -> Result<Object> {
        let body = self.blocks.get(section).cloned().unwrap_or_default();
        self.run(p, config, &body)?;
        Ok(Rc::new(()))
    }

    fn wrapper(&self, config: &ConfigWrapper, o: &Json) -> ConfigWrapper {
        let sec = s(o, "sec");
        let main = o.get("main").and_then(Json::as_bool).unwrap_or(true);
        if !main && let Some(w) = self.secondary.borrow().as_ref() {
            return w.getsection(sec);
        }
        config.getsection(sec)
    }

    fn run(&self, p: &mut Printer, config: &ConfigWrapper, body: &[Json]) -> Result<()> {
        let mut prev: Option<&Json> = None;
        for o in body {
            self.op(p, config, o, prev)?;
            prev = Some(o);
        }
        Ok(())
    }

    fn op(&self, p: &mut Printer, config: &ConfigWrapper, o: &Json, prev: Option<&Json>) -> Result<()> {
        match s(o, "op") {
            "get" => {
                let w = self.wrapper(config, o);
                let opt = s(o, "opt");
                let mut g = match s(o, "acc") {
                    "get" => w.get(opt),
                    "getint" => w.getint(opt),
                    "getfloat" => w.getfloat(opt),
                    "getboolean" => w.getboolean(opt),
                    "getlists" => w.getlists(opt),
                    "getlist" => w.getlist(opt),
                    "getintlist" => w.getintlist(opt),
                    "getfloatlist" => w.getfloatlist(opt),
                    "getchoice" => {
                        let keys: Vec<PyVal> = o["choices"].as_array().map(|a| a.iter().map(pyval).collect()).unwrap_or_default();
                        let ch = match o.get("choice_values").and_then(Json::as_array) {
                            Some(v) => Choices::Dict(keys.into_iter().zip(v.iter().map(pyval)).collect()),
                            None => Choices::List(keys),
                        };
                        w.getchoice(opt, ch)
                    }
                    a => return Err(Error::internal("Replay", format!("unknown getter {a}"))),
                };
                if let Some(d) = o.get("default")
                    && d.get("sentinel").is_none()
                {
                    g = g.d(pyval(d));
                }
                for k in ["minval", "maxval", "above", "below"] {
                    if let Some(n) = o.get(k).and_then(num) {
                        g = match k {
                            "minval" => g.minval(n),
                            "maxval" => g.maxval(n),
                            "above" => g.above(n),
                            _ => g.below(n),
                        };
                    }
                }
                if let Some(nv) = o.get("note_valid").and_then(Json::as_bool) {
                    g = g.note_valid(nv);
                }
                if let Some(seps) = o.get("seps").and_then(Json::as_array) {
                    let v: Vec<&str> = seps.iter().filter_map(Json::as_str).collect();
                    g = g.seps(&v);
                }
                if let Some(sep) = o.get("sep").and_then(Json::as_str) {
                    g = g.sep(sep);
                }
                if let Some(c) = o.get("count").and_then(Json::as_u64) {
                    g = g.count(c as usize);
                }
                if let Some(pp) = o.get("parser").and_then(Json::as_str) {
                    g = g.parser(match pp {
                        "int" => crate::ListParser::Int,
                        "float" => crate::ListParser::Float,
                        _ => crate::ListParser::Str,
                    });
                }
                g.val()?;
            }
            "load" => {
                let sec = s(o, "sec");
                let cfg = if !config.fileconfig.has_section(sec)
                    && let Some(w) = self.secondary.borrow().as_ref()
                    && w.fileconfig.has_section(sec)
                {
                    w.clone()
                } else {
                    config.clone()
                };
                if b(o, "has_default") {
                    p.load_object_opt(&cfg, sec)?;
                } else {
                    p.load_object(&cfg, sec)?;
                }
            }
            "add_object" => p.add_object(s(o, "name"), Rc::new(()))?,
            "lookup_missing" => {
                if b(o, "has_default") {
                    p.lookup_object_opt(s(o, "name"));
                } else {
                    p.lookup_object(s(o, "name"))?;
                }
            }
            "prefix_options" => {
                self.wrapper(config, o).get_prefix_options(s(o, "prefix"))?;
            }
            "prefix_sections" => {
                self.wrapper(config, o).get_prefix_sections(s(o, "prefix"));
            }
            "has_section" => {
                self.wrapper(config, o).has_section(s(o, "sec"));
            }
            "read_config" => {
                let w = p.configfile().borrow().read_config(s(o, "filename"))?;
                *self.secondary.borrow_mut() = Some(w);
            }
            "pin_lookup_pin" => {
                let st = o.get("share_type").and_then(Json::as_str);
                p.lookup_pin(s(o, "pin_desc"), b(o, "can_invert"), b(o, "can_pullup"), st)?;
            }
            "pin_setup_pin" => {
                p.setup_pin(s(o, "pin_type"), s(o, "pin_desc"))?;
            }
            "pin_register_chip" => {
                let pins = p.pins()?;
                pins.borrow_mut().register_chip(&p.shared, s(o, "chip_name"), Rc::new(ReplayChip))?;
            }
            "pin_allow_multi_use_pin" => {
                let pins = p.pins()?;
                pins.borrow_mut().allow_multi_use_pin(&p.shared, s(o, "pin_desc"))?;
            }
            "pin_reset_pin_sharing" => {
                let pins = p.pins()?;
                pins.borrow_mut().reset_pin_sharing(&p.shared, s(o, "chip_name"), s(o, "pin"));
            }
            "register_command" => {
                if b(o, "remove") {
                    p.unregister_command(s(o, "cmd"))?;
                } else {
                    p.register_command(s(o, "cmd"))?;
                }
            }
            "register_mux_command" => {
                p.register_mux_command(s(o, "cmd"), s(o, "key"), pyval(&o["value"]))?;
            }
            "register_endpoint" => p.register_endpoint(s(o, "path"))?,
            "register_mux_endpoint" => {
                p.register_mux_endpoint(s(o, "path"), s(o, "key"), pyval(&o["value"]))?;
            }
            "deprecate" => {
                let v = o.get("value").filter(|v| !v.is_null()).map(pyval);
                self.wrapper(config, o).deprecate(s(o, "opt"), v.as_ref());
            }
            "pc_deprecate" => {
                // already done by the ConfigWrapper.deprecate before it
                if prev.is_some_and(|q| s(q, "op") == "deprecate") {
                    return Ok(());
                }
                let v = o.get("value").filter(|v| !v.is_null()).map(pyval);
                let m = o.get("msg").and_then(Json::as_str);
                p.shared.deprecate(s(o, "sec"), s(o, "opt"), v.as_ref(), m);
            }
            "runtime_warning" => p.shared.runtime_warning(s(o, "msg")),
            "log_warning" => {
                if prev.is_some_and(|q| s(q, "op") == "runtime_warning") {
                    return Ok(());
                }
                p.shared.log_warning(s(o, "msg"));
            }
            _ => {}
        }
        Ok(())
    }
}
