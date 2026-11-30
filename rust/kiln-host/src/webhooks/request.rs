//! webhooks.py's WebRequest: one decoded request, its typed getters and
//! its response.

use super::{ConnId, WebErr};
use crate::pyval::{self, PyExc, PyVal};

/// A Python type for WebRequest.get's `type(value) in types` (exact: a
/// bool is not an int)
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PyType {
    NoneType,
    Bool,
    Int,
    Float,
    Str,
    Bytes,
    List,
    Tuple,
    Dict,
    Set,
}

impl PyType {
    pub fn of(v: &PyVal) -> PyType {
        match v {
            PyVal::None => PyType::NoneType,
            PyVal::Bool(_) => PyType::Bool,
            PyVal::Int(_) | PyVal::BigInt(_) => PyType::Int,
            PyVal::Float(_) => PyType::Float,
            PyVal::Str(_) => PyType::Str,
            PyVal::Bytes(_) => PyType::Bytes,
            PyVal::List(_) => PyType::List,
            PyVal::Tuple(_) => PyType::Tuple,
            PyVal::Dict(_) => PyType::Dict,
            PyVal::Set(_) => PyType::Set,
        }
    }
}

/// webhooks.WebRequest
#[derive(Clone, Debug)]
pub struct WebRequest {
    pub conn: ConnId,
    /// base_request.get('id', None), echoed as parsed
    pub id: PyVal,
    pub method: String,
    /// a dict (JSON object: str keys, insertion order)
    pub params: Vec<(PyVal, PyVal)>,
    pub response: Option<PyVal>,
    pub is_error: bool,
}

/// `d.get(key)` on a dict's items
pub fn dict_get<'a>(d: &'a [(PyVal, PyVal)], key: &PyVal) -> Option<&'a PyVal> {
    d.iter().find(|(k, _)| k.py_eq_bool(key)).map(|(_, v)| v)
}

/// `d.get(key)` for a str key
pub fn dict_get_str<'a>(d: &'a [(PyVal, PyVal)], key: &str) -> Option<&'a PyVal> {
    d.iter().find(|(k, _)| matches!(k, PyVal::Str(s) if s == key)).map(|(_, v)| v)
}

/// `d[key] = value`: a new key goes last, an existing one keeps its place
pub fn dict_set(d: &mut Vec<(PyVal, PyVal)>, key: PyVal, value: PyVal) {
    match d.iter_mut().find(|(k, _)| k.py_eq_bool(&key)) {
        Some(e) => e.1 = value,
        None => d.push((key, value)),
    }
}

impl WebRequest {
    /// WebRequest.__init__: json_loads(request), then the checks
    pub fn new(conn: ConnId, request: &[u8]) -> Result<WebRequest, PyExc> {
        let base = pyval::json_loads_bytes(request)?;
        let PyVal::Dict(base) = base else {
            return Err(PyExc::new("ValueError", "Not a top-level dictionary"));
        };
        let id = dict_get_str(&base, "id").cloned().unwrap_or(PyVal::None);
        let method = dict_get_str(&base, "method").cloned().unwrap_or(PyVal::None);
        let params = dict_get_str(&base, "params").cloned().unwrap_or(PyVal::Dict(Vec::new()));
        match (method, params) {
            (PyVal::Str(method), PyVal::Dict(params)) => {
                Ok(WebRequest { conn, id, method, params, response: None, is_error: false })
            }
            _ => Err(PyExc::new("ValueError", "Invalid request type")),
        }
    }

    pub fn get_client_connection(&self) -> ConnId {
        self.conn
    }

    /// WebRequest.get: `default` None is the Sentinel (required); the
    /// type check applies to a value the params have, not to a default
    pub fn get(&self, item: &str, default: Option<PyVal>, types: Option<&[PyType]>) -> Result<PyVal, WebErr> {
        let found = dict_get_str(&self.params, item);
        let value = match (found, default) {
            (Some(v), _) => v.clone(),
            (None, Some(d)) => d,
            (None, None) => return Err(WebErr::Command(format!("Missing Argument [{item}]"))),
        };
        if let Some(types) = types
            && !types.contains(&PyType::of(&value))
            && found.is_some()
        {
            return Err(WebErr::Command(format!("Invalid Argument Type [{item}]")));
        }
        Ok(value)
    }

    pub fn get_str(&self, item: &str, default: Option<PyVal>) -> Result<PyVal, WebErr> {
        self.get(item, default, Some(&[PyType::Str]))
    }

    pub fn get_int(&self, item: &str, default: Option<PyVal>) -> Result<PyVal, WebErr> {
        self.get(item, default, Some(&[PyType::Int]))
    }

    /// get_float: `float(self.get(item, default, types=(int, float)))`
    pub fn get_float(&self, item: &str, default: Option<PyVal>) -> Result<f64, WebErr> {
        let v = self.get(item, default, Some(&[PyType::Int, PyType::Float]))?;
        py_float(&v).map_err(WebErr::Internal)
    }

    pub fn get_dict(&self, item: &str, default: Option<PyVal>) -> Result<PyVal, WebErr> {
        self.get(item, default, Some(&[PyType::Dict]))
    }

    pub fn get_method(&self) -> &str {
        &self.method
    }

    /// set_error(WebRequestError(msg)): the response becomes its to_dict()
    pub fn set_error(&mut self, msg: &str) {
        self.is_error = true;
        self.response = Some(PyVal::dict(vec![("error", PyVal::str("WebRequestError")), ("message", PyVal::str(msg))]));
    }

    pub fn send(&mut self, data: PyVal) -> Result<(), WebErr> {
        if self.response.is_some() {
            return Err(WebErr::Command("Multiple calls to send not allowed".into()));
        }
        self.response = Some(data);
        Ok(())
    }

    /// finish: None without an id, else {"id": id, "result"|"error": response}
    pub fn finish(&mut self) -> Option<PyVal> {
        if matches!(self.id, PyVal::None) {
            return None;
        }
        let rtype = if self.is_error { "error" } else { "result" };
        let response = self.response.get_or_insert_with(|| PyVal::Dict(Vec::new())).clone();
        Some(PyVal::dict(vec![("id", self.id.clone()), (rtype, response)]))
    }
}

/// Python `float(v)` for the values a request can hold
pub fn py_float(v: &PyVal) -> Result<f64, PyExc> {
    if let Some(r) = pyval::int_to_float(v) {
        return r;
    }
    match v {
        PyVal::Float(f) => Ok(*f),
        PyVal::Str(s) => kiln_py::parse_float(s)
            .map_err(|_| PyExc::new("ValueError", format!("could not convert string to float: {}", pyval::repr(v)))),
        _ => Err(PyExc::new(
            "TypeError",
            format!("float() argument must be a string or a real number, not '{}'", pyval::type_name(v)),
        )),
    }
}
