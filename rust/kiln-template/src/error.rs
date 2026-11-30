//! The errors: Jinja2's TemplateSyntaxError (and TemplateAssertionError,
//! its subclass: the compiler's) at load, Python exceptions at render.

/// jinja2.exceptions.TemplateSyntaxError: `lineno` and `message` are what
/// gcode_macro.TemplateWrapper prints.
#[derive(Clone, Debug, PartialEq)]
pub struct SyntaxError {
    pub lineno: u32,
    pub message: String,
}

/// A Python exception raised while rendering: its type as
/// traceback.format_exception_only names it (module-qualified unless a
/// builtin: "TypeError", "jinja2.exceptions.UndefinedError",
/// "gcode.CommandError") and str(e).
#[derive(Clone, Debug, PartialEq)]
pub struct PyErr {
    pub ty: String,
    pub msg: String,
}

pub type PyResult<T> = Result<T, PyErr>;

impl PyErr {
    pub fn new(ty: &str, msg: impl Into<String>) -> PyErr {
        PyErr { ty: ty.to_string(), msg: msg.into() }
    }
    pub fn type_error(msg: impl Into<String>) -> PyErr {
        PyErr::new("TypeError", msg)
    }
    pub fn value_error(msg: impl Into<String>) -> PyErr {
        PyErr::new("ValueError", msg)
    }
    pub fn undefined(msg: impl Into<String>) -> PyErr {
        PyErr::new("jinja2.exceptions.UndefinedError", msg)
    }
    pub fn runtime(msg: impl Into<String>) -> PyErr {
        PyErr::new("jinja2.exceptions.TemplateRuntimeError", msg)
    }
    pub fn filter_arg(msg: impl Into<String>) -> PyErr {
        PyErr::new("jinja2.exceptions.FilterArgumentError", msg)
    }
    pub fn zero_div(msg: impl Into<String>) -> PyErr {
        PyErr::new("ZeroDivisionError", msg)
    }
    pub fn overflow(msg: impl Into<String>) -> PyErr {
        PyErr::new("OverflowError", msg)
    }
    /// something this port doesn't do (never equal to klippy's text)
    pub fn unsupported(what: impl Into<String>) -> PyErr {
        PyErr::new("kiln_template.Unsupported", what)
    }
    /// traceback.format_exception_only(type(e), e)[-1] without the newline
    pub fn text(&self) -> String {
        if self.msg.is_empty() { self.ty.clone() } else { format!("{}: {}", self.ty, self.msg) }
    }
}

impl std::fmt::Display for PyErr {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.text())
    }
}
