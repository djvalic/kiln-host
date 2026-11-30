//! The Python objects a template sees: None, bool, int, float, str, list,
//! tuple, dict (insertion order), gcode.Coord, range, Jinja2's Undefined,
//! Namespace and LoopContext, klippy's GetStatusWrapper, functions and
//! bound methods, generators. Mutable containers are shared (Python
//! aliasing: `{% set b = a %}{ b.append(1) }` changes a).
//!
//! str()/repr() as CPython 3.14 (float repr from kiln-py), ==, ordering,
//! truth, hashing rules, len() and iteration, with Python's TypeError
//! texts.

use crate::error::{PyErr, PyResult};
use std::cell::RefCell;
use std::rc::Rc;

#[derive(Clone, Debug)]
pub enum Value {
    None,
    Bool(bool),
    Int(i64),
    /// an int literal beyond i64 (kept as text; arithmetic refuses it)
    BigInt(Rc<str>),
    Float(f64),
    Str(Rc<str>),
    List(Rc<RefCell<Vec<Value>>>),
    Tuple(Rc<Vec<Value>>),
    /// gcode.Coord: a tuple with x, y, z, e
    Coord(Rc<Vec<Value>>),
    Dict(Rc<RefCell<Dict>>),
    Range(i64, i64, i64),
    Undefined(Rc<Undef>),
    Namespace(Rc<RefCell<Dict>>),
    Func(Rc<Func>),
    Printer(Rc<crate::klipper::StatusWrapper>),
    Loop(Rc<RefCell<crate::runtime::LoopState>>),
    /// a generator or iterator (map, select, reverse, items, ...):
    /// consumed by iteration
    Iter(Rc<RefCell<IterState>>),
    /// dict.keys()/values()/items(): live views
    View(Rc<RefCell<Dict>>, ViewKind),
    Macro(Rc<crate::runtime::MacroObj>),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ViewKind {
    Keys,
    Values,
    Items,
}

#[derive(Debug)]
pub struct IterState {
    pub items: std::collections::VecDeque<Value>,
    /// type(x).__name__: "generator", "list_reverseiterator", ...
    pub type_name: &'static str,
    /// a generator's function (its repr: "<generator object sync_do_map
    /// at 0x...>")
    pub func: &'static str,
    /// the exception the generator raises after its items (the items are
    /// computed when it is made; the error comes when it is reached)
    pub error: Option<PyErr>,
}

impl IterState {
    /// next(it): None at the end, Err: the generator's exception
    pub fn next(&mut self) -> PyResult<Option<Value>> {
        match self.items.pop_front() {
            Some(v) => Ok(Some(v)),
            None => match self.error.take() {
                Some(e) => Err(e),
                None => Ok(None),
            },
        }
    }
}

/// jinja2.runtime.Undefined: `_undefined_hint`, `_undefined_obj`
/// (None: missing), `_undefined_name`
#[derive(Debug)]
pub struct Undef {
    pub hint: Option<String>,
    pub obj: Option<Value>,
    pub name: Option<Value>,
}

/// Functions a template can call
#[derive(Debug)]
pub enum Func {
    /// a builtin of the template globals or of the context
    Builtin(Builtin),
    /// a method bound to its object (`params.get`, `x.append`, ...)
    Method(Value, &'static str),
    /// loop.cycle / loop.changed
    LoopMethod(Rc<RefCell<crate::runtime::LoopState>>, &'static str),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Builtin {
    Range,
    Dict,
    Namespace,
    Lipsum,
    Cycler,
    Joiner,
    ActionRespondInfo,
    ActionRaiseError,
    ActionEmergencyStop,
    ActionCallRemoteMethod,
}

/// A Python dict: insertion order, keys compared with ==
#[derive(Clone, Debug, Default)]
pub struct Dict {
    pub entries: Vec<(Value, Value)>,
}

impl Dict {
    pub fn new() -> Dict {
        Dict { entries: Vec::new() }
    }
    pub fn find(&self, k: &Value) -> Option<usize> {
        // str keys (nearly all) compared directly
        if let Value::Str(s) = k {
            return self.entries.iter().position(|(a, _)| matches!(a, Value::Str(t) if t == s));
        }
        self.entries.iter().position(|(a, _)| py_eq(a, k))
    }
    pub fn get(&self, k: &Value) -> Option<&Value> {
        self.find(k).map(|i| &self.entries[i].1)
    }
    pub fn get_str(&self, k: &str) -> Option<&Value> {
        self.entries.iter().find(|(a, _)| matches!(a, Value::Str(t) if &**t == k)).map(|(_, v)| v)
    }
    /// d[k] = v: an existing key keeps its place (and its key object)
    pub fn set(&mut self, k: Value, v: Value) {
        match self.find(&k) {
            Some(i) => self.entries[i].1 = v,
            None => self.entries.push((k, v)),
        }
    }
    pub fn remove(&mut self, k: &Value) -> Option<Value> {
        self.find(k).map(|i| self.entries.remove(i).1)
    }
    pub fn len(&self) -> usize {
        self.entries.len()
    }
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }
}

impl Value {
    pub fn str(s: &str) -> Value {
        Value::Str(Rc::from(s))
    }
    pub fn string(s: String) -> Value {
        Value::Str(Rc::from(s))
    }
    pub fn list(v: Vec<Value>) -> Value {
        Value::List(Rc::new(RefCell::new(v)))
    }
    pub fn tuple(v: Vec<Value>) -> Value {
        Value::Tuple(Rc::new(v))
    }
    pub fn dict(d: Dict) -> Value {
        Value::Dict(Rc::new(RefCell::new(d)))
    }
    pub fn func(f: Func) -> Value {
        Value::Func(Rc::new(f))
    }
    pub fn method(recv: Value, name: &'static str) -> Value {
        Value::func(Func::Method(recv, name))
    }
    pub fn iter(items: Vec<Value>, type_name: &'static str) -> Value {
        Value::Iter(Rc::new(RefCell::new(IterState { items: items.into(), type_name, func: "", error: None })))
    }
    /// a generator made by the Python function `func`
    pub fn generator(items: Vec<Value>, func: &'static str) -> Value {
        Value::Iter(Rc::new(RefCell::new(IterState { items: items.into(), type_name: "generator", func, error: None })))
    }
    /// a generator whose items end in an exception (or the items of a
    /// computation that raised)
    pub fn generator_result(r: Result<Vec<Value>, (Vec<Value>, PyErr)>, func: &'static str) -> Value {
        let (items, error) = match r {
            Ok(v) => (v, None),
            Err((v, e)) => (v, Some(e)),
        };
        Value::Iter(Rc::new(RefCell::new(IterState { items: items.into(), type_name: "generator", func, error })))
    }
    /// Undefined(name=...): "'x' is undefined"
    pub fn undefined_name(name: &str) -> Value {
        Value::Undefined(Rc::new(Undef { hint: None, obj: None, name: Some(Value::str(name)) }))
    }
    /// Undefined(obj=..., name=...) of a failed getattr/getitem
    pub fn undefined_attr(obj: Value, name: Value) -> Value {
        Value::Undefined(Rc::new(Undef { hint: None, obj: Some(obj), name: Some(name) }))
    }
    pub fn undefined_hint(hint: &str) -> Value {
        Value::Undefined(Rc::new(Undef { hint: Some(hint.to_string()), obj: None, name: None }))
    }
    pub fn is_undefined(&self) -> bool {
        matches!(self, Value::Undefined(_))
    }

    /// type(x).__name__
    pub fn type_name(&self) -> &'static str {
        match self {
            Value::None => "NoneType",
            Value::Bool(_) => "bool",
            Value::Int(_) | Value::BigInt(_) => "int",
            Value::Float(_) => "float",
            Value::Str(_) => "str",
            Value::List(_) => "list",
            Value::Tuple(_) => "tuple",
            Value::Coord(_) => "Coord",
            Value::Dict(_) => "dict",
            Value::Range(..) => "range",
            Value::Undefined(_) => "Undefined",
            Value::Namespace(_) => "Namespace",
            Value::Func(f) => match &**f {
                Func::Builtin(b) => match b {
                    Builtin::Range => "type",
                    Builtin::Dict => "type",
                    Builtin::Namespace => "type",
                    Builtin::Cycler | Builtin::Joiner => "type",
                    Builtin::Lipsum => "function",
                    _ => "method",
                },
                Func::Method(..) => "builtin_function_or_method",
                Func::LoopMethod(..) => "method",
            },
            Value::Printer(_) => "GetStatusWrapper",
            Value::Loop(_) => "LoopContext",
            Value::Iter(i) => i.borrow().type_name,
            Value::View(_, k) => match k {
                ViewKind::Keys => "dict_keys",
                ViewKind::Values => "dict_values",
                ViewKind::Items => "dict_items",
            },
            Value::Macro(_) => "Macro",
        }
    }

    /// jinja2.utils.object_type_repr
    pub fn object_type_repr(&self) -> String {
        let module = match self {
            Value::None => return "None".into(),
            Value::Coord(_) => "gcode",
            Value::Undefined(_) | Value::Loop(_) | Value::Macro(_) => "jinja2.runtime",
            Value::Namespace(_) => "jinja2.utils",
            Value::Printer(_) => "extras.gcode_macro",
            _ => "builtins",
        };
        if module == "builtins" {
            format!("{} object", self.type_name())
        } else {
            format!("{}.{} object", module, self.type_name())
        }
    }

    /// bool(x)
    pub fn truthy(&self) -> PyResult<bool> {
        Ok(match self {
            Value::None => false,
            Value::Bool(b) => *b,
            Value::Int(i) => *i != 0,
            Value::BigInt(_) => true,
            Value::Float(f) => *f != 0.0,
            Value::Str(s) => !s.is_empty(),
            Value::List(l) => !l.borrow().is_empty(),
            Value::Tuple(t) | Value::Coord(t) => !t.is_empty(),
            Value::Dict(d) | Value::View(d, _) => !d.borrow().is_empty(),
            Value::Range(..) => range_len(self) != 0,
            Value::Undefined(_) => false,
            Value::Loop(l) => crate::runtime::loop_length(l)? != 0,
            _ => true,
        })
    }

    /// Is this a hashable dict key? (TypeError: unhashable type: 'list')
    pub fn check_hashable(&self) -> PyResult<()> {
        match self {
            Value::List(_) | Value::Dict(_) | Value::View(..) => {
                Err(PyErr::type_error(format!("unhashable type: '{}'", self.type_name())))
            }
            Value::Tuple(t) | Value::Coord(t) => {
                for v in t.iter() {
                    v.check_hashable()?;
                }
                Ok(())
            }
            _ => Ok(()),
        }
    }

    pub fn as_str(&self) -> Option<&str> {
        match self {
            Value::Str(s) => Some(s),
            _ => None,
        }
    }
}

pub fn range_len(v: &Value) -> i64 {
    match v {
        Value::Range(start, stop, step) => {
            let (start, stop, step) = (*start as i128, *stop as i128, *step as i128);
            let n = if step > 0 {
                if stop > start { (stop - start + step - 1) / step } else { 0 }
            } else if start > stop {
                (start - stop - step - 1) / (-step)
            } else {
                0
            };
            n as i64
        }
        _ => 0,
    }
}

pub fn range_items(v: &Value) -> Vec<Value> {
    match v {
        Value::Range(start, _, step) => {
            let n = range_len(v);
            (0..n).map(|i| Value::Int(start + i * step)).collect()
        }
        _ => Vec::new(),
    }
}

/// jinja2.runtime.Undefined._undefined_message
pub fn undefined_message(u: &Undef) -> PyResult<String> {
    if let Some(h) = &u.hint {
        return Ok(h.clone());
    }
    let name = u.name.clone().unwrap_or(Value::None);
    match &u.obj {
        None => Ok(format!("{} is undefined", repr(&name)?)),
        Some(obj) => {
            if !matches!(name, Value::Str(_)) {
                Ok(format!("{} has no element {}", obj.object_type_repr(), repr(&name)?))
            } else {
                Ok(format!("{} has no attribute {}", kiln_py::repr_str(&obj.object_type_repr()), repr(&name)?))
            }
        }
    }
}

/// Undefined._fail_with_undefined_error
pub fn undefined_error(u: &Undef) -> PyErr {
    match undefined_message(u) {
        Ok(m) => PyErr::undefined(m),
        Err(e) => e,
    }
}

/// Fails with UndefinedError when v is Undefined
pub fn fail_undefined(v: &Value) -> PyResult<()> {
    if let Value::Undefined(u) = v {
        return Err(undefined_error(u));
    }
    Ok(())
}

/// repr(float)
#[cfg(not(feature = "wrong-float"))]
pub fn float_repr(f: f64) -> String {
    kiln_py::repr(f)
}

/// the deliberately wrong one: Rust's Display
#[cfg(feature = "wrong-float")]
pub fn float_repr(f: f64) -> String {
    format!("{f}")
}

/// Python int text
pub fn int_str(i: i64) -> String {
    i.to_string()
}

fn seq_repr(out: &mut String, items: &[Value], open: &str, close: &str, tuple: bool) -> PyResult<()> {
    out.push_str(open);
    for (i, v) in items.iter().enumerate() {
        if i > 0 {
            out.push_str(", ");
        }
        repr_into(out, v)?;
    }
    if tuple && items.len() == 1 {
        out.push(',');
    }
    out.push_str(close);
    Ok(())
}

fn dict_repr(out: &mut String, d: &Dict) -> PyResult<()> {
    out.push('{');
    for (i, (k, v)) in d.entries.iter().enumerate() {
        if i > 0 {
            out.push_str(", ");
        }
        repr_into(out, k)?;
        out.push_str(": ");
        repr_into(out, v)?;
    }
    out.push('}');
    Ok(())
}

pub fn repr_into(out: &mut String, v: &Value) -> PyResult<()> {
    match v {
        Value::None => out.push_str("None"),
        Value::Bool(true) => out.push_str("True"),
        Value::Bool(false) => out.push_str("False"),
        Value::Int(i) => out.push_str(&int_str(*i)),
        Value::BigInt(s) => out.push_str(&s.replace('_', "")),
        Value::Float(f) => out.push_str(&float_repr(*f)),
        Value::Str(s) => out.push_str(&kiln_py::repr_str(s)),
        Value::List(l) => {
            let l = l.try_borrow().map_err(|_| PyErr::unsupported("recursive list repr"))?;
            seq_repr(out, &l, "[", "]", false)?
        }
        Value::Tuple(t) | Value::Coord(t) => seq_repr(out, t, "(", ")", true)?,
        Value::Dict(d) => {
            let d = d.try_borrow().map_err(|_| PyErr::unsupported("recursive dict repr"))?;
            dict_repr(out, &d)?
        }
        Value::Range(a, b, s) => {
            if *s == 1 {
                out.push_str(&format!("range({a}, {b})"))
            } else {
                out.push_str(&format!("range({a}, {b}, {s})"))
            }
        }
        Value::Undefined(_) => out.push_str("Undefined"),
        Value::Namespace(d) => {
            // jinja2.utils.Namespace.__repr__
            out.push_str("<Namespace ");
            dict_repr(out, &d.borrow())?;
            out.push('>');
        }
        Value::Loop(l) => {
            let idx = l.borrow().index0 + 1;
            let len = crate::runtime::loop_length(l)?;
            out.push_str(&format!("<LoopContext {idx}/{len}>"));
        }
        Value::View(d, k) => {
            let d = d.borrow();
            match k {
                ViewKind::Keys => {
                    let items: Vec<Value> = d.entries.iter().map(|(k, _)| k.clone()).collect();
                    seq_repr(out, &items, "dict_keys([", "])", false)?;
                }
                ViewKind::Values => {
                    let items: Vec<Value> = d.entries.iter().map(|(_, v)| v.clone()).collect();
                    seq_repr(out, &items, "dict_values([", "])", false)?;
                }
                ViewKind::Items => {
                    let items: Vec<Value> =
                        d.entries.iter().map(|(k, v)| Value::tuple(vec![k.clone(), v.clone()])).collect();
                    seq_repr(out, &items, "dict_items([", "])", false)?;
                }
            }
        }
        Value::Macro(m) => out.push_str(&format!("<Macro {}>", kiln_py::repr_str(&m.name))),
        // objects whose repr has a memory address: ADDR in its place (the
        // oracle compare masks addresses; they can't match anyway)
        Value::Func(f) => match &**f {
            Func::Builtin(b) => out.push_str(match b {
                Builtin::Range => "<class 'range'>",
                Builtin::Dict => "<class 'dict'>",
                Builtin::Namespace => "<class 'jinja2.utils.Namespace'>",
                Builtin::Cycler => "<class 'jinja2.utils.Cycler'>",
                Builtin::Joiner => "<class 'jinja2.utils.Joiner'>",
                Builtin::Lipsum => "<function generate_lorem_ipsum at 0x0>",
                Builtin::ActionRespondInfo => "<bound method PrinterGCodeMacro._action_respond_info of <extras.gcode_macro.PrinterGCodeMacro object at 0x0>>",
                Builtin::ActionRaiseError => "<bound method PrinterGCodeMacro._action_raise_error of <extras.gcode_macro.PrinterGCodeMacro object at 0x0>>",
                Builtin::ActionEmergencyStop => "<bound method PrinterGCodeMacro._action_emergency_stop of <extras.gcode_macro.PrinterGCodeMacro object at 0x0>>",
                Builtin::ActionCallRemoteMethod => "<bound method PrinterGCodeMacro._action_call_remote_method of <extras.gcode_macro.PrinterGCodeMacro object at 0x0>>",
            }),
            Func::Method(recv, name) => {
                out.push_str(&format!("<built-in method {} of {} object at 0x0>", name, recv.type_name()))
            }
            Func::LoopMethod(l, name) => {
                out.push_str(&format!("<bound method LoopContext.{name} of "));
                repr_into(out, &Value::Loop(l.clone()))?;
                out.push('>');
            }
        },
        Value::Printer(_) => out.push_str("<extras.gcode_macro.GetStatusWrapper object at 0x0>"),
        Value::Iter(i) => {
            let i = i.borrow();
            if i.type_name == "generator" {
                out.push_str(&format!("<generator object {} at 0x0>", i.func));
            } else {
                out.push_str(&format!("<{} object at 0x0>", i.type_name));
            }
        }
    }
    Ok(())
}

/// repr(x)
pub fn repr(v: &Value) -> PyResult<String> {
    let mut s = String::new();
    repr_into(&mut s, v)?;
    Ok(s)
}

/// str(x)
pub fn to_str(v: &Value) -> PyResult<String> {
    match v {
        Value::Str(s) => Ok(s.to_string()),
        Value::Undefined(_) => Ok(String::new()),
        _ => repr(v),
    }
}

/// str(x) into a buffer
pub fn str_into(out: &mut String, v: &Value) -> PyResult<()> {
    match v {
        Value::Str(s) => out.push_str(s),
        Value::Undefined(_) => {}
        _ => repr_into(out, v)?,
    }
    Ok(())
}

/// A number as f64 for mixed arithmetic and comparison (bool, int, float)
pub fn as_f64(v: &Value) -> Option<f64> {
    match v {
        Value::Bool(b) => Some(*b as i64 as f64),
        Value::Int(i) => Some(*i as f64),
        Value::Float(f) => Some(*f),
        _ => None,
    }
}

pub fn as_int(v: &Value) -> Option<i64> {
    match v {
        Value::Bool(b) => Some(*b as i64),
        Value::Int(i) => Some(*i),
        _ => None,
    }
}

/// int == float, exactly (Python compares an int and a float exactly)
fn int_float_cmp(i: i64, f: f64) -> Option<std::cmp::Ordering> {
    if f.is_nan() {
        return None;
    }
    if f.is_infinite() {
        return Some(if f > 0.0 { std::cmp::Ordering::Less } else { std::cmp::Ordering::Greater });
    }
    // both as i128 + fraction
    let fl = f.floor();
    if fl < -1.8e19 {
        return Some(std::cmp::Ordering::Greater);
    }
    if fl > 1.8e19 {
        return Some(std::cmp::Ordering::Less);
    }
    let fi = fl as i128;
    let ii = i as i128;
    match ii.cmp(&fi) {
        std::cmp::Ordering::Equal => {
            if f > fl {
                Some(std::cmp::Ordering::Less)
            } else {
                Some(std::cmp::Ordering::Equal)
            }
        }
        o => Some(o),
    }
}

/// Python == (never raises for these types)
pub fn py_eq(a: &Value, b: &Value) -> bool {
    use Value::*;
    match (a, b) {
        (None, None) => true,
        (Str(x), Str(y)) => x == y,
        (Bool(_) | Int(_), Bool(_) | Int(_)) => as_int(a) == as_int(b),
        (Float(x), Float(y)) => x == y,
        (Bool(_) | Int(_), Float(f)) => int_float_cmp(as_int(a).unwrap(), *f) == Some(std::cmp::Ordering::Equal),
        (Float(f), Bool(_) | Int(_)) => int_float_cmp(as_int(b).unwrap(), *f) == Some(std::cmp::Ordering::Equal),
        (BigInt(x), BigInt(y)) => x == y,
        (List(x), List(y)) => {
            if Rc::ptr_eq(x, y) {
                return true;
            }
            let (x, y) = (x.borrow(), y.borrow());
            x.len() == y.len() && x.iter().zip(y.iter()).all(|(p, q)| py_eq(p, q))
        }
        (Tuple(x) | Coord(x), Tuple(y) | Coord(y)) => {
            x.len() == y.len() && x.iter().zip(y.iter()).all(|(p, q)| py_eq(p, q))
        }
        (Dict(x), Dict(y)) => {
            if Rc::ptr_eq(x, y) {
                return true;
            }
            let (x, y) = (x.borrow(), y.borrow());
            x.len() == y.len() && x.entries.iter().all(|(k, v)| y.get(k).is_some_and(|w| py_eq(v, w)))
        }
        (Range(..), Range(..)) => range_items(a).len() == range_items(b).len() && {
            let (p, q) = (range_items(a), range_items(b));
            p.iter().zip(q.iter()).all(|(x, y)| py_eq(x, y))
        },
        // Undefined.__eq__: type(self) is type(other)
        (Undefined(_), Undefined(_)) => true,
        (Namespace(x), Namespace(y)) => Rc::ptr_eq(x, y),
        (Func(x), Func(y)) => Rc::ptr_eq(x, y),
        (Printer(x), Printer(y)) => Rc::ptr_eq(x, y),
        (Loop(x), Loop(y)) => Rc::ptr_eq(x, y),
        (Iter(x), Iter(y)) => Rc::ptr_eq(x, y),
        (Macro(x), Macro(y)) => Rc::ptr_eq(x, y),
        _ => false,
    }
}

fn op_symbol(op: std::cmp::Ordering, or_eq: bool) -> &'static str {
    match (op, or_eq) {
        (std::cmp::Ordering::Less, false) => "<",
        (std::cmp::Ordering::Less, true) => "<=",
        (std::cmp::Ordering::Greater, false) => ">",
        (std::cmp::Ordering::Greater, true) => ">=",
        _ => "==",
    }
}

/// Python a < b (op: Less), a <= b (Less, or_eq), a > b, a >= b
pub fn py_cmp(a: &Value, b: &Value, op: std::cmp::Ordering, or_eq: bool) -> PyResult<bool> {
    use std::cmp::Ordering::*;
    use Value::*;
    let check = |o: Option<std::cmp::Ordering>| -> bool {
        match o {
            Option::None => false,
            Some(o) => o == op || (or_eq && o == Equal),
        }
    };
    match (a, b) {
        (Undefined(u), _) | (_, Undefined(u)) => Err(undefined_error(u)),
        (Bool(_) | Int(_), Bool(_) | Int(_)) => Ok(check(Some(as_int(a).unwrap().cmp(&as_int(b).unwrap())))),
        (Float(x), Float(y)) => Ok(check(x.partial_cmp(y))),
        (Bool(_) | Int(_), Float(f)) => Ok(check(int_float_cmp(as_int(a).unwrap(), *f))),
        (Float(f), Bool(_) | Int(_)) => Ok(check(int_float_cmp(as_int(b).unwrap(), *f).map(|o| o.reverse()))),
        (Str(x), Str(y)) => Ok(check(Some(x.as_bytes().cmp(y.as_bytes())))),
        (List(x), List(y)) => {
            let (x, y) = (x.borrow().clone(), y.borrow().clone());
            seq_cmp(&x, &y, op, or_eq)
        }
        (Tuple(x) | Coord(x), Tuple(y) | Coord(y)) => seq_cmp(x, y, op, or_eq),
        _ => Err(PyErr::type_error(format!(
            "'{}' not supported between instances of '{}' and '{}'",
            op_symbol(op, or_eq),
            a.type_name(),
            b.type_name()
        ))),
    }
}

/// list/tuple ordering: the first item that differs (by ==) decides
fn seq_cmp(x: &[Value], y: &[Value], op: std::cmp::Ordering, or_eq: bool) -> PyResult<bool> {
    use std::cmp::Ordering::*;
    for (p, q) in x.iter().zip(y.iter()) {
        if !py_eq(p, q) {
            return py_cmp(p, q, op, or_eq);
        }
    }
    let o = x.len().cmp(&y.len());
    Ok(o == op || (or_eq && o == Equal))
}

/// len(x)
pub fn py_len(v: &Value) -> PyResult<i64> {
    Ok(match v {
        Value::Str(s) => s.chars().count() as i64,
        Value::List(l) => l.borrow().len() as i64,
        Value::Tuple(t) | Value::Coord(t) => t.len() as i64,
        Value::Dict(d) | Value::View(d, _) => d.borrow().len() as i64,
        Value::Range(..) => range_len(v),
        Value::Undefined(_) => 0,
        Value::Loop(l) => crate::runtime::loop_length(l)?,
        _ => return Err(PyErr::type_error(format!("object of type '{}' has no len()", v.type_name()))),
    })
}

/// iter(x) as the list of its items (generators are consumed)
pub fn py_iter(v: &Value) -> PyResult<Vec<Value>> {
    Ok(match v {
        Value::Str(s) => s.chars().map(|c| Value::string(c.to_string())).collect(),
        Value::List(l) => l.borrow().clone(),
        Value::Tuple(t) | Value::Coord(t) => (**t).clone(),
        Value::Dict(d) => d.borrow().entries.iter().map(|(k, _)| k.clone()).collect(),
        Value::View(d, k) => {
            let d = d.borrow();
            match k {
                ViewKind::Keys => d.entries.iter().map(|(k, _)| k.clone()).collect(),
                ViewKind::Values => d.entries.iter().map(|(_, v)| v.clone()).collect(),
                ViewKind::Items => d.entries.iter().map(|(k, v)| Value::tuple(vec![k.clone(), v.clone()])).collect(),
            }
        }
        Value::Range(..) => range_items(v),
        Value::Undefined(_) => Vec::new(),
        Value::Iter(i) => {
            let mut i = i.borrow_mut();
            let v: Vec<Value> = i.items.drain(..).collect();
            if let Some(e) = i.error.take() {
                return Err(e);
            }
            v
        }
        Value::Printer(p) => p.names()?,
        _ => return Err(PyErr::type_error(format!("'{}' object is not iterable", v.type_name()))),
    })
}

/// copy.deepcopy of a status value
pub fn deepcopy(v: &Value) -> Value {
    match v {
        Value::List(l) => Value::list(l.borrow().iter().map(deepcopy).collect()),
        Value::Tuple(t) => Value::tuple(t.iter().map(deepcopy).collect()),
        Value::Coord(t) => Value::Coord(Rc::new(t.iter().map(deepcopy).collect())),
        Value::Dict(d) => {
            Value::dict(Dict { entries: d.borrow().entries.iter().map(|(k, v)| (deepcopy(k), deepcopy(v))).collect() })
        }
        _ => v.clone(),
    }
}
