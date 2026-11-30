//! Python value semantics the config layer needs: a Python value type
//! (`PyVal`, what a getter returns) and `str()`/`repr()` of it. Number
//! parsing, float and str repr and Python's whitespace are kiln-py's
//! (re-exported here).

// Python's number parsing, float repr, whitespace and str repr: kiln-py's,
// the one copy every crate uses.
pub use kiln_py::{int_to_i64, parse_float, parse_int, repr as float_repr, repr_str, rstrip, strip};

/// Python `str.isspace()` for one character (kiln-py's).
pub use kiln_py::is_space as isspace;

use serde_json::{Value as Json, json};

/// Python `str.lower()` (full Unicode lowercase, as Rust's).
pub fn lower(s: &str) -> String {
    s.to_lowercase()
}

/// A Python value as config getters return it.
#[derive(Clone, Debug, PartialEq)]
pub enum PyVal {
    None,
    Bool(bool),
    Int(i64),
    Float(f64),
    Str(String),
    /// getlists() results are tuples
    Tuple(Vec<PyVal>),
    List(Vec<PyVal>),
    /// another Python object (a class, a function): its repr()
    Repr(String),
}

impl PyVal {
    /// Python `str(v)` (what `"%s" % v` prints).
    pub fn py_str(&self) -> String {
        match self {
            PyVal::Str(s) => s.clone(),
            v => v.py_repr(),
        }
    }

    /// Python `repr(v)`.
    pub fn py_repr(&self) -> String {
        match self {
            PyVal::None => "None".into(),
            PyVal::Bool(true) => "True".into(),
            PyVal::Bool(false) => "False".into(),
            PyVal::Int(i) => i.to_string(),
            PyVal::Float(f) => float_repr(*f),
            PyVal::Str(s) => repr_str(s),
            PyVal::Tuple(v) => {
                let items: Vec<String> = v.iter().map(|x| x.py_repr()).collect();
                if items.len() == 1 {
                    format!("({},)", items[0])
                } else {
                    format!("({})", items.join(", "))
                }
            }
            PyVal::List(v) => {
                let items: Vec<String> = v.iter().map(|x| x.py_repr()).collect();
                format!("[{}]", items.join(", "))
            }
            PyVal::Repr(r) => r.clone(),
        }
    }

    /// Python truth value.
    pub fn truthy(&self) -> bool {
        match self {
            PyVal::None => false,
            PyVal::Bool(b) => *b,
            PyVal::Int(i) => *i != 0,
            PyVal::Float(f) => *f != 0.0,
            PyVal::Str(s) => !s.is_empty(),
            PyVal::Tuple(v) | PyVal::List(v) => !v.is_empty(),
            PyVal::Repr(_) => true,
        }
    }

    /// Python `==` (1 == 1.0 == True, as Python).
    pub fn py_eq(&self, other: &PyVal) -> bool {
        match (self.as_num(), other.as_num()) {
            (Some(a), Some(b)) => a == b,
            _ => self == other,
        }
    }

    fn as_num(&self) -> Option<f64> {
        match self {
            PyVal::Bool(b) => Some(*b as i64 as f64),
            PyVal::Int(i) => Some(*i as f64),
            PyVal::Float(f) => Some(*f),
            _ => None,
        }
    }

    pub fn as_f64(&self) -> Option<f64> {
        self.as_num()
    }
    pub fn as_i64(&self) -> Option<i64> {
        match self {
            PyVal::Int(i) => Some(*i),
            PyVal::Bool(b) => Some(*b as i64),
            _ => None,
        }
    }
    pub fn as_str(&self) -> Option<&str> {
        match self {
            PyVal::Str(s) => Some(s),
            _ => None,
        }
    }
    pub fn as_bool(&self) -> Option<bool> {
        match self {
            PyVal::Bool(b) => Some(*b),
            _ => None,
        }
    }
    pub fn items(&self) -> Option<&[PyVal]> {
        match self {
            PyVal::Tuple(v) | PyVal::List(v) => Some(v),
            _ => None,
        }
    }
    pub fn is_none(&self) -> bool {
        matches!(self, PyVal::None)
    }

    /// The JSON form config_trace.py / config_dump.py write (tuples as
    /// lists, nan and inf as {"float": ...}).
    pub fn to_json(&self) -> Json {
        match self {
            PyVal::None => Json::Null,
            PyVal::Bool(b) => json!(b),
            PyVal::Int(i) => json!(i),
            PyVal::Float(f) if f.is_nan() => json!({"float": "nan"}),
            PyVal::Float(f) if f.is_infinite() => {
                json!({"float": if *f > 0.0 { "inf" } else { "-inf" }})
            }
            PyVal::Float(f) => json!(f),
            PyVal::Str(s) => json!(s),
            PyVal::Tuple(v) | PyVal::List(v) => Json::Array(v.iter().map(|x| x.to_json()).collect()),
            PyVal::Repr(r) => json!({"repr": r}),
        }
    }
}

impl From<&str> for PyVal {
    fn from(s: &str) -> PyVal {
        PyVal::Str(s.to_string())
    }
}
impl From<String> for PyVal {
    fn from(s: String) -> PyVal {
        PyVal::Str(s)
    }
}
impl From<f64> for PyVal {
    fn from(f: f64) -> PyVal {
        PyVal::Float(f)
    }
}
impl From<i64> for PyVal {
    fn from(i: i64) -> PyVal {
        PyVal::Int(i)
    }
}
impl From<i32> for PyVal {
    fn from(i: i32) -> PyVal {
        PyVal::Int(i as i64)
    }
}
impl From<bool> for PyVal {
    fn from(b: bool) -> PyVal {
        PyVal::Bool(b)
    }
}
impl<T: Into<PyVal>> From<Option<T>> for PyVal {
    fn from(v: Option<T>) -> PyVal {
        match v {
            Some(v) => v.into(),
            None => PyVal::None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn repr_like_python() {
        assert_eq!(repr_str("abc"), "'abc'");
        assert_eq!(repr_str("a'b"), "\"a'b\"");
        assert_eq!(repr_str("a'b\""), "'a\\'b\"'");
        assert_eq!(repr_str("x\n"), "'x\\n'");
        assert_eq!(repr_str("\u{7}\u{a0}é"), "'\\x07\\xa0é'");
        assert_eq!(PyVal::Tuple(vec![PyVal::Int(1)]).py_repr(), "(1,)");
        assert_eq!(PyVal::Tuple(vec![1.5.into(), "a".into()]).py_repr(), "(1.5, 'a')");
        assert_eq!(PyVal::Float(0.0).py_str(), "0.0");
        assert_eq!(PyVal::None.py_str(), "None");
    }

    #[test]
    fn python_numbers() {
        // float()/int() don't skip \x1c-\x1f (configparser's strip()
        // already took them off a value)
        assert_eq!(parse_int("\u{1c}12\u{1f}"), Err(()));
        assert_eq!(parse_float("\u{1d}1.5 "), Err(()));
        assert_eq!(parse_float(strip("\u{1d}1.5 ")), Ok(1.5));
        assert_eq!(parse_int("\u{a0}12\u{3000}"), Ok(12));
        // beyond i64: Python accepts it; it saturates and still passes a minval
        let big = parse_int("123456789012345678901234567890").unwrap();
        assert_eq!(int_to_i64(big), i64::MAX);
        assert_eq!(int_to_i64(parse_int("-99999999999999999999999999999999999999999").unwrap()), i64::MIN);
    }

    #[test]
    fn space() {
        assert_eq!(strip("\u{1c} a \t\r"), "a");
        assert!(!isspace('\u{200b}'));
    }
}
