//! Stage 5 package J: Klipper's templates in kiln-host (docs/
//! bleeding-edge.md, "Stage 5 P1b"). gcode_macro.py's runtime over
//! kiln-template: GCodeMacro.cmd (the macro command, its variables,
//! params and rawparams), SET_GCODE_VARIABLE, the macros' status
//! objects, TemplateWrapper.render for the other modules' templates
//! (delayed_gcode, homing_override, virtual_sdcard's on_error_gcode,
//! probe's activate/deactivate), GetStatusWrapper over kiln-host's status
//! objects, and the action_* calls (respond_info, raise_error,
//! emergency_stop, call_remote_method as batch klippy has it: no remote
//! methods registered).

use std::collections::HashMap;
use std::rc::Rc;

use kiln_motion::gcode::GCodeCommand;
use kiln_motion::CommandError;
use kiln_template::klipper::{context_set, create_template_context, macro_context, StatusSource, TemplateWrapper};
use kiln_template::value::{Dict, Value};
use kiln_template::PyErr;

use crate::gcode::{cerr, CResult};
use crate::printer::Host;
use crate::pyval::{self, LitErr, PyVal};

/// gcode_macro.GCodeMacro's runtime
pub struct MacroRt {
    /// the command (name.upper())
    pub alias: String,
    /// the section's name word as written (SET_GCODE_VARIABLE's MACRO=,
    /// the "gcode_macro NAME" object)
    pub name: String,
    pub template: Rc<TemplateWrapper>,
    /// self.variables: a dict, replaced (not changed) by
    /// SET_GCODE_VARIABLE; a template may change its values in place
    pub variables: Value,
    pub in_script: bool,
}

/// The package's runtime state (Host.pkg_j; Modules.pkg_j while the
/// config loads)
#[derive(Default)]
pub struct State {
    pub macros: Vec<MacroRt>,
    /// alias -> macro
    pub by_alias: HashMap<String, usize>,
    /// "gcode_macro NAME" -> macro
    pub by_object: HashMap<String, usize>,
    /// the other modules' templates by name ("section:option"), compiled
    /// on first use (kiln-config compiled them once at load, so they load)
    pub templates: HashMap<String, Rc<TemplateWrapper>>,
}

/// The objects klippy has without get_status (GetStatusWrapper: KeyError,
/// so the template sees Undefined): by module, the name's first word
const NO_STATUS: &[&str] = &[
    "gcode_io", "pins", "error_mcu", "aio_executor", "motion_queuing", "display_template", "template_evaluator",
    "force_move", "manual_stepper", "tmc_uart", "adc_temperature", "bme280", "ds18b20", "htu21d", "sht3x",
    "aht10", "lm75", "spi_temperature", "temperature_host", "temperature_mcu", "temperature_combined",
    "thermistor", "query_adc", "homing", "homing_override", "verify_heater", "pid_calibrate", "delayed_gcode",
    "pcb_fan_watch", "lis2dw", "resonance_tester", "input_shaper", "gcode_arcs", "respond", "statistics",
    "tuning_tower", "garbage_collection", "edge_trace", "bus",
    // the oracle's test modules without get_status (kiln/edge_u1.py,
    // edge_p.py, edge_v.py; stage 8 F: objects/list in set 8 f-owner-ui)
    "edge_u1", "edge_p", "edge_v",
];

pub(crate) fn has_no_status(name: &str) -> bool {
    if name == "gcode_macro" {
        return true;
    }
    let first = name.split(' ').next().unwrap_or("");
    NO_STATUS.contains(&first)
}

/// The gcode.Coord fields of klippy's status objects (kiln-host's status
/// has them as lists)
fn is_coord(object: &str, key: &str) -> bool {
    matches!(
        (object, key),
        ("gcode_move", "homing_origin" | "position" | "gcode_position")
            | ("toolhead", "position" | "axis_minimum" | "axis_maximum")
            | ("probe", "last_probe_position")
            | ("motion_report", "live_position")
    )
}

/// A kiln-host status value as the template's Python object
pub fn from_pyval(v: &PyVal) -> Result<Value, PyErr> {
    Ok(match v {
        PyVal::None => Value::None,
        PyVal::Bool(b) => Value::Bool(*b),
        PyVal::Int(i) => match i64::try_from(*i) {
            Ok(i) => Value::Int(i),
            Err(_) => Value::BigInt(Rc::from(i.to_string().as_str())),
        },
        PyVal::BigInt(d) => Value::BigInt(Rc::from(d.as_str())),
        PyVal::Float(f) => Value::Float(*f),
        PyVal::Str(s) => Value::str(s),
        PyVal::List(l) => Value::list(l.iter().map(from_pyval).collect::<Result<_, _>>()?),
        PyVal::Tuple(t) => Value::tuple(t.iter().map(from_pyval).collect::<Result<_, _>>()?),
        PyVal::Dict(d) => {
            let mut out = Dict::new();
            for (k, x) in d {
                out.set(from_pyval(k)?, from_pyval(x)?);
            }
            Value::dict(out)
        }
        PyVal::Bytes(_) => return Err(PyErr::unsupported("bytes in a template value")),
        PyVal::Set(_) => return Err(PyErr::unsupported("a set in a template value")),
    })
}

/// A status object's value, its gcode.Coord fields as Coord
fn status_value(object: &str, st: &PyVal) -> Result<Value, PyErr> {
    let PyVal::Dict(d) = st else { return from_pyval(st) };
    let mut out = Dict::new();
    for (k, x) in d {
        let key = from_pyval(k)?;
        let val = match (k, x) {
            (PyVal::Str(ks), PyVal::List(items) | PyVal::Tuple(items)) if is_coord(object, ks) => {
                Value::Coord(Rc::new(items.iter().map(from_pyval).collect::<Result<_, _>>()?))
            }
            _ => from_pyval(x)?,
        };
        out.set(key, val);
    }
    Ok(Value::dict(out))
}

/// serde JSON (kiln-config's configfile status) as a Python object
fn from_json(j: &serde_json::Value) -> Value {
    match j {
        serde_json::Value::Null => Value::None,
        serde_json::Value::Bool(b) => Value::Bool(*b),
        serde_json::Value::Number(n) => match (n.as_i64(), n.as_f64()) {
            (Some(i), _) if !n.is_f64() => Value::Int(i),
            (_, Some(f)) => Value::Float(f),
            _ => Value::str(&n.to_string()),
        },
        serde_json::Value::String(s) => Value::str(s),
        serde_json::Value::Array(a) => Value::list(a.iter().map(from_json).collect()),
        serde_json::Value::Object(o) => {
            let mut d = Dict::new();
            for (k, v) in o {
                d.set(Value::str(k), from_json(v));
            }
            Value::dict(d)
        }
    }
}

/// kiln-host as the template's `printer` (GetStatusWrapper's lookups) and
/// as the action_* calls' gcode / printer / webhooks.
///
/// Both views reach the Host through one raw pointer: rendering a
/// template is a call from a `&mut Host` method that doesn't touch the
/// Host itself until the render returns, and the two views are used one
/// call at a time (the template engine is single threaded and a status
/// lookup or an action never re-enters the other).
struct HostView {
    host: *mut Host,
}

impl HostView {
    #[allow(clippy::mut_from_ref)]
    fn h(&self) -> &mut Host {
        // SAFETY: see the struct comment: the pointer comes from the
        // `&mut Host` of the render call, which is not used until the
        // render returns, and no two references from it live at once
        unsafe { &mut *self.host }
    }
}

impl StatusSource for HostView {
    fn status(&self, name: &str) -> Result<Option<Option<Value>>, PyErr> {
        let h = self.h();
        if let Some(&i) = h.pkg_j.by_object.get(name) {
            // GCodeMacro.get_status: self.variables (deep-copied by the
            // wrapper)
            return Ok(Some(Some(h.pkg_j.macros[i].variables.clone())));
        }
        if name == "configfile" {
            let st = h.printer.configfile().borrow().get_status();
            return Ok(Some(Some(from_json(&st))));
        }
        let eventtime = h.monotonic();
        match h.get_status(name, eventtime) {
            Some(Ok(st)) => Ok(Some(Some(status_value(name, &st)?))),
            Some(Err(e)) => Err(PyErr::unsupported(format!("the status of '{name}': {e}"))),
            None => {
                if !h.printer.has_object(name) {
                    Ok(None)
                } else if has_no_status(name) {
                    Ok(Some(None))
                } else {
                    Err(PyErr::unsupported(format!("kiln-host: the status of '{name}' is not ported yet")))
                }
            }
        }
    }
    fn names(&self) -> Vec<String> {
        self.h().printer.object_names()
    }
}

impl kiln_template::Host for HostView {
    fn respond_info(&mut self, msg: &str) {
        self.h().respond_info(msg, true);
    }
    fn invoke_shutdown(&mut self, msg: &str) {
        self.h().invoke_shutdown(msg);
    }
    fn call_remote_method(&mut self, method: &Value, kwargs: &[(String, Value)]) {
        // gcode_macro._action_call_remote_method: webhooks.call_remote_method
        // (stage 6 W), a command error logged as "Remote Call Error"
        let args: Result<Vec<(PyVal, PyVal)>, String> =
            kwargs.iter().map(|(k, v)| Ok((PyVal::Str(k.clone()), crate::extras::pkg_w::value_to_pyval(v)?))).collect();
        let method = match method {
            Value::Str(s) => s.to_string(),
            _ => {
                kiln_serial::log::error("kiln-host: a remote method name that isn't a str is not ported yet");
                return;
            }
        };
        match args {
            Ok(a) => crate::extras::pkg_w::call_remote_method(self.h(), &method, PyVal::Dict(a)),
            Err(e) => kiln_serial::log::error(&e),
        }
    }
}

/// What a template's context holds besides `printer` and the actions
pub enum Ctx<'a> {
    /// create_template_context() only (delayed_gcode, on_error_gcode,
    /// probe's templates, ...)
    Plain,
    /// homing_override's cmd_G28: params and rawparams
    Homing(&'a GCodeCommand),
    /// `context['params'] = params` of a dict of Python values (ifs.py's
    /// _run_template: OLD=, NEW=, LENGTH=, ...), in keyword order
    Params(Vec<(String, Value)>),
}

fn params_value(gcmd: &GCodeCommand) -> Value {
    let mut d = Dict::new();
    for (k, v) in gcmd.get_command_parameters().iter() {
        d.set(Value::str(k), Value::str(v));
    }
    Value::dict(d)
}

/// TemplateWrapper.render(context): the output, or klippy's gcode.error
/// ("Error evaluating '<name>': <exception>\n", logged first with
/// logging.exception)
fn render_with(h: &mut Host, tw: &TemplateWrapper, mk: impl FnOnce(Rc<dyn StatusSource>) -> Vec<(String, Value)>) -> Result<String, CommandError> {
    let hp: *mut Host = h;
    let view: Rc<dyn StatusSource> = Rc::new(HostView { host: hp });
    let ctx = mk(view);
    let mut actions = HostView { host: hp };
    match tw.render(&ctx, &mut actions, 0) {
        Ok(s) => Ok(s),
        Err(msg) => {
            if let Some(m) = unsupported_text(&msg) {
                // a kiln-template or kiln-host limit, never klippy's text
                kiln_serial::log::error(&m);
                return Err(cerr(m));
            }
            // logging.exception(msg): the message (its newline joins the
            // traceback), then the exception (format_exception_only's
            // "TYPE: text" after "'<name>': "), as log::exception writes it
            let pre = format!("Error evaluating '{}': ", tw.name);
            match msg.strip_prefix(pre.as_str()).and_then(|e| e.strip_suffix('\n')) {
                Some(exc) => {
                    let (ty, text) = exc.split_once(": ").unwrap_or((exc, ""));
                    kiln_serial::log::exception_nl(&msg, ty, text);
                }
                None => kiln_serial::log::error(msg.strip_suffix('\n').unwrap_or(&msg)),
            }
            Err(cerr(msg))
        }
    }
}

/// logging.exception(head) with an exception whose str() is exc_msg: the
/// traceback is Python's (the oracle's compare drops it with the
/// exception's first line), the message's other lines follow it
pub fn log_exception(head: &str, exc_msg: &str) {
    kiln_serial::log::error(head);
    for l in exc_msg.split('\n').skip(1) {
        kiln_serial::log::error(l);
    }
}

/// The text of a render error that is a port limit
fn unsupported_text(msg: &str) -> Option<String> {
    let i = msg.find("kiln_template.Unsupported: ")?;
    let what = msg[i + "kiln_template.Unsupported: ".len()..].trim_end();
    let what = what.strip_prefix("kiln-host: ").unwrap_or(what);
    let what = what.strip_suffix(" is not ported yet").unwrap_or(what);
    Some(format!("kiln-host: {what} (in a template) is not ported yet"))
}

/// A module's template (gcode_macro.load_template's TemplateWrapper)
/// rendered with create_template_context() (and homing_override's
/// params)
pub fn render(h: &mut Host, name: &str, script: &str, ctx: Ctx) -> Result<String, CommandError> {
    let tw = match h.pkg_j.templates.get(name) {
        Some(t) => t.clone(),
        None => {
            let t = TemplateWrapper::new(name, script).map_err(|e| cerr(e.text().to_string()))?;
            let t = Rc::new(t);
            h.pkg_j.templates.insert(name.to_string(), t.clone());
            t
        }
    };
    let (params, rawparams) = match ctx {
        Ctx::Plain => (None, None),
        Ctx::Homing(g) => (Some(params_value(g)), Some(Value::string(g.get_raw_command_parameters()))),
        Ctx::Params(kw) => {
            let mut d = Dict::new();
            for (k, v) in kw {
                d.set(Value::str(&k), v);
            }
            (Some(Value::dict(d)), None)
        }
    };
    render_with(h, &tw, move |p| {
        let mut c = create_template_context(p);
        if let Some(pa) = params {
            context_set(&mut c, "params", pa);
        }
        if let Some(ra) = rawparams {
            context_set(&mut c, "rawparams", ra);
        }
        c
    })
}

impl Host {
    /// GCodeMacro.cmd(gcmd)
    pub fn run_macro(&mut self, alias: &str, gcmd: &mut GCodeCommand) -> CResult {
        let Some(&i) = self.pkg_j.by_alias.get(alias) else {
            return Err(cerr(format!("kiln-host: gcode_macro {alias} has no runtime")));
        };
        if self.pkg_j.macros[i].in_script {
            return Err(cerr(format!("Macro {alias} called recursively")));
        }
        let tw = self.pkg_j.macros[i].template.clone();
        // kwparams = dict(self.variables): the same value objects
        let vars: Vec<(String, Value)> = match &self.pkg_j.macros[i].variables {
            Value::Dict(d) => d.borrow().entries.iter().map(|(k, v)| (k.as_str().unwrap_or("").to_string(), v.clone())).collect(),
            _ => Vec::new(),
        };
        let params = params_value(gcmd);
        let rawparams = Value::string(gcmd.get_raw_command_parameters());
        self.pkg_j.macros[i].in_script = true;
        let r = render_with(self, &tw, move |p| macro_context(&vars, p, params, rawparams))
            .and_then(|script| self.run_script_from_command(&script));
        if let Some(m) = self.pkg_j.macros.get_mut(i) {
            m.in_script = false;
        }
        r
    }

    /// GCodeMacro.cmd_SET_GCODE_VARIABLE
    pub fn cmd_set_gcode_variable(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let name = self.mux_value.clone().unwrap_or_default();
        let Some(&i) = self.pkg_j.by_object.get(&format!("gcode_macro {name}")) else {
            return Err(cerr(format!("kiln-host: no gcode_macro for MACRO={name}")));
        };
        let variable = gcmd.get("VARIABLE", None)?.unwrap();
        let value = gcmd.get("VALUE", None)?.unwrap();
        let Value::Dict(vars) = &self.pkg_j.macros[i].variables else { unreachable!() };
        if vars.borrow().get_str(&variable).is_none() {
            return Err(cerr(format!("Unknown gcode_macro variable '{variable}'")));
        }
        let bad = |e: String| cerr(format!("Unable to parse '{value}' as a literal: {e} in '{}'", gcmd.commandline));
        let literal = match pyval::literal_eval(&value) {
            Ok(v) => v,
            Err(LitErr::Value(m)) if m.starts_with("malformed node or string") => {
                // Python 3.14's text names the node by its repr: a bare
                // name is Name(id=..., ctx=Load()); other nodes' reprs
                // aren't modelled
                let t = value.trim_start_matches([' ', '\t']);
                let ident = !t.is_empty()
                    && t.chars().next().is_some_and(|c| c == '_' || c.is_alphabetic())
                    && t.chars().all(|c| c == '_' || c.is_alphanumeric());
                if !ident {
                    return Err(cerr(format!("kiln-host: SET_GCODE_VARIABLE's error text for VALUE={value} is not ported yet")));
                }
                return Err(bad(format!("malformed node or string on line 1: Name(id={}, ctx=Load())", kiln_motion::py::repr_str(t))));
            }
            // SyntaxError's str() is CPython's parser message: not
            // modelled (kiln-config's literal_eval has some of them)
            Err(LitErr::Syntax(_)) => {
                return Err(cerr(format!("kiln-host: SET_GCODE_VARIABLE's SyntaxError text for VALUE={value} is not ported yet")));
            }
            Err(LitErr::Value(m)) => return Err(bad(m)),
            Err(LitErr::Unsupported(m)) => return Err(crate::gcode::internal(format!("kiln-host: {m} in SET_GCODE_VARIABLE (template not ported)"))),
        };
        if let Err(e) = pyval::json_dumps(&literal) {
            return Err(bad(e));
        }
        let lit = from_pyval(&literal).map_err(|e| crate::gcode::internal(format!("kiln-host: {}", e.msg)))?;
        // v = dict(self.variables); v[variable] = literal
        let mut nv = vars.borrow().clone();
        nv.set(Value::str(&variable), lit);
        self.pkg_j.macros[i].variables = Value::dict(nv);
        Ok(())
    }
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    Some(match name {
        "SET_GCODE_VARIABLE" => h.cmd_set_gcode_variable(gcmd),
        _ => return None,
    })
}

/// The macros' status objects ("gcode_macro NAME": its variables)
pub fn status(h: &mut Host, name: &str, _eventtime: f64) -> Option<Result<PyVal, String>> {
    let &i = h.pkg_j.by_object.get(name)?;
    Some(to_pyval(&h.pkg_j.macros[i].variables))
}

/// A template value back as a PyVal (EDGE_STATUS of a macro)
fn to_pyval(v: &Value) -> Result<PyVal, String> {
    Ok(match v {
        Value::None => PyVal::None,
        Value::Bool(b) => PyVal::Bool(*b),
        Value::Int(i) => PyVal::Int(*i as i128),
        Value::Float(f) => PyVal::Float(*f),
        Value::Str(s) => PyVal::Str(s.to_string()),
        Value::List(l) => PyVal::List(l.borrow().iter().map(to_pyval).collect::<Result<_, _>>()?),
        Value::Tuple(t) | Value::Coord(t) => PyVal::Tuple(t.iter().map(to_pyval).collect::<Result<_, _>>()?),
        Value::Dict(d) => PyVal::Dict(
            d.borrow().entries.iter().map(|(k, x)| Ok((to_pyval(k)?, to_pyval(x)?))).collect::<Result<_, String>>()?,
        ),
        other => return Err(format!("kiln-host: a {} in a macro variable", other.type_name())),
    })
}

/// A macro's variables at load (ast.literal_eval of each variable_*
/// option's text, as Python objects)
pub fn variables_value(texts: &[(String, String)]) -> Result<Value, String> {
    let mut d = Dict::new();
    for (k, t) in texts {
        // a multi-line option starts with its newline (eval mode
        // takes blank lines around the expression; pyval doesn't)
        let v = pyval::literal_eval(t.trim_matches(['\n', ' ', '\t'])).map_err(|e| format!("{e:?}"))?;
        d.set(Value::str(k), from_pyval(&v).map_err(|e| e.msg)?);
    }
    Ok(Value::dict(d))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn coord_fields_and_no_status() {
        let st = PyVal::dict(vec![("position", PyVal::floats(&[1.0, 2.0, 3.0, 0.0])), ("speed", PyVal::Float(25.0))]);
        let v = status_value("gcode_move", &st).unwrap();
        let s = kiln_template::value::repr(&v).unwrap();
        assert_eq!(s, "{'position': (1.0, 2.0, 3.0, 0.0), 'speed': 25.0}");
        // not a Coord elsewhere
        let v = status_value("print_stats", &st).unwrap();
        assert_eq!(kiln_template::value::repr(&v).unwrap(), "{'position': [1.0, 2.0, 3.0, 0.0], 'speed': 25.0}");
        assert!(has_no_status("gcode_macro") && has_no_status("thermistor Generic 3950") && !has_no_status("gcode_macro M106"));
    }

    // A Kiln module with get_status is not in NO_STATUS: klippy's
    // template gets its dict (printer.ad5x_log.mode), not Undefined.
    // Kiln's extras are in the repo; upstream's are checked by the oracle
    // (a09-all-objects).
    #[test]
    fn no_status_only_without_get_status() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/kiln-extras");
        let mut checked = 0;
        for name in NO_STATUS {
            let Ok(src) = std::fs::read_to_string(dir.join(format!("{name}.py"))) else { continue };
            checked += 1;
            assert!(!src.contains("def get_status("), "{name}: Kiln's module has get_status but is in NO_STATUS");
        }
        // pcb_fan_watch at least (Kiln's, no get_status)
        assert!(checked >= 1);
        assert!(!has_no_status("ad5x_log") && !has_no_status("ad5x_mlock"));
    }

    #[test]
    fn limits_are_kiln_host_texts() {
        let m = "Error evaluating 'x': kiln_template.Unsupported: kiln-host: the status of 'ifs' is not ported yet\n";
        assert_eq!(unsupported_text(m).unwrap(), "kiln-host: the status of 'ifs' (in a template) is not ported yet");
        assert!(unsupported_text("Error evaluating 'x': TypeError: no\n").is_none());
    }

    #[test]
    fn variables_from_literals() {
        let v = variables_value(&[("pos".into(), "(1.5, -2, None)".into()), ("l".into(), "\n[1,\n'a']".into())]).unwrap();
        assert_eq!(kiln_template::value::repr(&v).unwrap(), "{'pos': (1.5, -2, None), 'l': [1, 'a']}");
    }
}
