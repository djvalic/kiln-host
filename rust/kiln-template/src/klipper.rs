//! klippy's extras/gcode_macro.py around the template engine:
//! TemplateWrapper (the "Error loading template" / "Error evaluating"
//! texts), GetStatusWrapper (`printer`), create_template_context and the
//! contexts GCodeMacro.cmd, homing_override and ifs.py build.

use crate::ast::Template;
use crate::error::PyErr;
use crate::runtime::{Host, Interp};
use crate::value::*;
use std::cell::RefCell;
use std::rc::Rc;

/// The printer objects a template can read: lookup_object(name) and
/// get_status, in lookup_objects() order
pub trait StatusSource {
    /// None: no such object; Some(None): an object without get_status;
    /// Err: the status can't be given (a host's unported object)
    fn status(&self, name: &str) -> Result<Option<Option<Value>>, PyErr>;
    /// every object name, in lookup_objects() order
    fn names(&self) -> Vec<String>;
}

/// gcode_macro.GetStatusWrapper: each object's status deep-copied once
/// per render (the cache)
pub struct StatusWrapper {
    src: Rc<dyn StatusSource>,
    cache: RefCell<Vec<(String, Value)>>,
}

impl std::fmt::Debug for StatusWrapper {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("<GetStatusWrapper>")
    }
}

impl StatusWrapper {
    pub fn new(src: Rc<dyn StatusSource>) -> StatusWrapper {
        StatusWrapper { src, cache: RefCell::new(Vec::new()) }
    }

    /// GetStatusWrapper.__getitem__
    pub fn getitem(&self, key: &Value) -> Result<Value, PyErr> {
        let s = to_str(key)?;
        let sval = kiln_py::strip(&s);
        if let Some((_, v)) = self.cache.borrow().iter().find(|(k, _)| k == sval) {
            return Ok(v.clone());
        }
        match self.src.status(sval)? {
            Some(Some(st)) => {
                let v = deepcopy(&st);
                self.cache.borrow_mut().push((sval.to_string(), v.clone()));
                Ok(v)
            }
            _ => Err(PyErr::new("KeyError", repr(key)?)),
        }
    }

    /// GetStatusWrapper.__contains__
    pub fn contains(&self, key: &Value) -> Result<bool, PyErr> {
        match self.getitem(key) {
            Ok(_) => Ok(true),
            Err(e) if e.ty == "KeyError" => Ok(false),
            Err(e) => Err(e),
        }
    }

    /// GetStatusWrapper.__iter__: the names of objects with a status
    pub fn names(&self) -> Result<Vec<Value>, PyErr> {
        let mut out = Vec::new();
        for n in self.src.names() {
            let v = Value::string(n);
            if self.contains(&v)? {
                out.push(v);
            }
        }
        Ok(out)
    }
}

/// A printer state as data: objects in lookup order with their status
/// (None: no get_status)
#[derive(Clone, Default)]
pub struct PrinterState {
    pub objects: Vec<(String, Option<Value>)>,
}

impl PrinterState {
    /// d[name] = status: an existing name keeps its place
    pub fn set(&mut self, name: &str, status: Option<Value>) {
        match self.objects.iter_mut().find(|(n, _)| n == name) {
            Some(e) => e.1 = status,
            None => self.objects.push((name.to_string(), status)),
        }
    }
}

impl StatusSource for PrinterState {
    fn status(&self, name: &str) -> Result<Option<Option<Value>>, PyErr> {
        Ok(self.objects.iter().find(|(n, _)| n == name).map(|(_, s)| s.clone()))
    }
    fn names(&self) -> Vec<String> {
        self.objects.iter().map(|(n, _)| n.clone()).collect()
    }
}

/// Why a template didn't load
#[derive(Clone, Debug, PartialEq)]
pub enum LoadError {
    /// a TemplateSyntaxError: klippy raises gcode.error with this text
    Syntax(String),
    /// any other exception: printer.config_error with this text
    Config(String),
    /// an exception klippy doesn't catch (type, str(e))
    Internal(String, String),
}

impl LoadError {
    pub fn text(&self) -> &str {
        match self {
            LoadError::Syntax(s) | LoadError::Config(s) => s,
            LoadError::Internal(_, s) => s,
        }
    }
}

/// Environment.from_string under Klipper's delimiters
pub fn compile_template(script: &str) -> Result<Template, crate::compile::CompileError> {
    let lexed = crate::lexer::tokenize(script);
    let parser = crate::parser::Parser::new(lexed)?;
    let body = parser.parse()?;
    crate::compile::compile(body)
}

/// gcode_macro.TemplateWrapper
pub struct TemplateWrapper {
    pub name: String,
    pub template: Template,
}

impl TemplateWrapper {
    /// TemplateWrapper.__init__
    pub fn new(name: &str, script: &str) -> Result<TemplateWrapper, LoadError> {
        match compile_template(script) {
            Ok(t) => Ok(TemplateWrapper { name: name.to_string(), template: t }),
            Err(crate::compile::CompileError::Py(e)) => {
                Err(LoadError::Config(format!("Error loading template '{}': {}\n", name, e.text())))
            }
            Err(crate::compile::CompileError::Syntax(e)) => {
                let lines = crate::methods::splitlines(script, false);
                let Some(line) = (e.lineno as usize).checked_sub(1).and_then(|i| lines.get(i)) else {
                    return Err(LoadError::Internal("IndexError".into(), "list index out of range".into()));
                };
                Err(LoadError::Syntax(format!("Error loading template '{}'\nline {}: {} # {}", name, e.lineno, line, e.message)))
            }
        }
    }

    /// TemplateWrapper.render: the output, or klippy's
    /// "Error evaluating '<name>': <exception>\n"
    pub fn render(&self, context: &[(String, Value)], host: &mut dyn Host, seed: u64) -> Result<String, String> {
        let mut it = Interp::new(&self.template, context, host, seed);
        it.render().map_err(|e| format!("Error evaluating '{}': {}\n", self.name, e.text()))
    }
}

/// PrinterGCodeMacro.create_template_context
pub fn create_template_context(printer: Rc<dyn StatusSource>) -> Vec<(String, Value)> {
    vec![
        ("printer".into(), Value::Printer(Rc::new(StatusWrapper::new(printer)))),
        ("action_emergency_stop".into(), Value::func(Func::Builtin(Builtin::ActionEmergencyStop))),
        ("action_respond_info".into(), Value::func(Func::Builtin(Builtin::ActionRespondInfo))),
        ("action_raise_error".into(), Value::func(Func::Builtin(Builtin::ActionRaiseError))),
        ("action_call_remote_method".into(), Value::func(Func::Builtin(Builtin::ActionCallRemoteMethod))),
    ]
}

/// dict[key] = value on a context
pub fn context_set(ctx: &mut Vec<(String, Value)>, key: &str, v: Value) {
    match ctx.iter_mut().find(|(k, _)| k == key) {
        Some(e) => e.1 = v,
        None => ctx.push((key.to_string(), v)),
    }
}

/// GCodeMacro.cmd's kwparams: the variables, the template context,
/// params and rawparams
pub fn macro_context(
    variables: &[(String, Value)],
    printer: Rc<dyn StatusSource>,
    params: Value,
    rawparams: Value,
) -> Vec<(String, Value)> {
    let mut ctx: Vec<(String, Value)> = variables.to_vec();
    for (k, v) in create_template_context(printer) {
        context_set(&mut ctx, &k, v);
    }
    context_set(&mut ctx, "params", params);
    context_set(&mut ctx, "rawparams", rawparams);
    ctx
}

/// The respond_raw text of GCodeDispatch.respond_info(msg)
pub fn respond_info_text(msg: &str) -> String {
    let lines: Vec<&str> = kiln_py::strip(msg).split('\n').map(kiln_py::strip).collect();
    format!("// {}", lines.join("\n// "))
}

/// A Host that records the action_* calls as the oracle prints them
#[derive(Default)]
pub struct Recorder {
    pub calls: Vec<String>,
}

impl Host for Recorder {
    fn respond_info(&mut self, msg: &str) {
        self.calls.push(format!("respond_raw {}", kiln_py::repr_str(&respond_info_text(msg))));
    }
    fn invoke_shutdown(&mut self, msg: &str) {
        self.calls.push(format!("shutdown {}", kiln_py::repr_str(msg)));
    }
    fn call_remote_method(&mut self, method: &Value, kwargs: &[(String, Value)]) {
        let mut d = Dict::new();
        for (k, v) in kwargs {
            d.set(Value::str(k), v.clone());
        }
        let m = repr(method).unwrap_or_else(|e| e.text());
        let k = repr(&Value::dict(d)).unwrap_or_else(|e| e.text());
        self.calls.push(format!("remote {m} {k}"));
    }
}
