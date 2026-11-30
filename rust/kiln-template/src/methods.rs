//! getattr() on template values and the methods of str, list, dict,
//! tuple, int and float a template can call (Objects/*.c in CPython 3.14:
//! the same results and the same TypeError/ValueError texts for the usual
//! mistakes), plus environment.getattr / getitem's Jinja2 fallbacks.

use crate::error::{PyErr, PyResult};
use crate::ops;
use crate::value::*;
use std::rc::Rc;

const STR_METHODS: &[&str] = &[
    "capitalize", "casefold", "center", "count", "encode", "endswith", "expandtabs", "find", "format",
    "format_map", "index", "isalnum", "isalpha", "isascii", "isdecimal", "isdigit", "isidentifier",
    "islower", "isnumeric", "isprintable", "isspace", "istitle", "isupper", "join", "ljust", "lower",
    "lstrip", "maketrans", "partition", "removeprefix", "removesuffix", "replace", "rfind", "rindex",
    "rjust", "rpartition", "rsplit", "rstrip", "split", "splitlines", "startswith", "strip", "swapcase",
    "title", "translate", "upper", "zfill",
];
const LIST_METHODS: &[&str] =
    &["append", "clear", "copy", "count", "extend", "index", "insert", "pop", "remove", "reverse", "sort"];
const DICT_METHODS: &[&str] =
    &["clear", "copy", "fromkeys", "get", "items", "keys", "pop", "popitem", "setdefault", "update", "values"];
const TUPLE_METHODS: &[&str] = &["count", "index"];
const INT_METHODS: &[&str] = &[
    "as_integer_ratio", "bit_count", "bit_length", "conjugate", "from_bytes", "is_integer", "to_bytes",
];
const FLOAT_METHODS: &[&str] = &["as_integer_ratio", "conjugate", "fromhex", "hex", "is_integer"];

fn find_name(list: &'static [&'static str], name: &str) -> Option<&'static str> {
    list.iter().find(|&&m| m == name).copied()
}

fn no_attr(v: &Value, name: &str) -> PyErr {
    PyErr::new("AttributeError", format!("'{}' object has no attribute '{}'", v.type_name(), name))
}

/// getattr(obj, name)
pub fn py_getattr(v: &Value, name: &str) -> PyResult<Value> {
    match v {
        Value::Undefined(u) => {
            if name.starts_with("__") {
                return Err(PyErr::new("AttributeError", name));
            }
            Err(undefined_error(u))
        }
        Value::Str(_) => find_name(STR_METHODS, name).map(|m| Value::method(v.clone(), m)).ok_or_else(|| no_attr(v, name)),
        Value::List(_) => {
            find_name(LIST_METHODS, name).map(|m| Value::method(v.clone(), m)).ok_or_else(|| no_attr(v, name))
        }
        Value::Dict(_) => {
            find_name(DICT_METHODS, name).map(|m| Value::method(v.clone(), m)).ok_or_else(|| no_attr(v, name))
        }
        Value::Tuple(_) => {
            find_name(TUPLE_METHODS, name).map(|m| Value::method(v.clone(), m)).ok_or_else(|| no_attr(v, name))
        }
        Value::Coord(t) => {
            let i = match name {
                "x" => 0,
                "y" => 1,
                "z" => 2,
                "e" => 3,
                _ => {
                    return find_name(TUPLE_METHODS, name)
                        .map(|m| Value::method(v.clone(), m))
                        .ok_or_else(|| no_attr(v, name));
                }
            };
            t.get(i).cloned().ok_or_else(|| PyErr::new("IndexError", "tuple index out of range"))
        }
        Value::Int(_) | Value::Bool(_) => match name {
            "real" | "numerator" => Ok(Value::Int(as_int(v).unwrap())),
            "imag" => Ok(Value::Int(0)),
            "denominator" => Ok(Value::Int(1)),
            _ => find_name(INT_METHODS, name).map(|m| Value::method(v.clone(), m)).ok_or_else(|| no_attr(v, name)),
        },
        Value::Float(f) => match name {
            "real" => Ok(Value::Float(*f)),
            "imag" => Ok(Value::Float(0.0)),
            _ => find_name(FLOAT_METHODS, name).map(|m| Value::method(v.clone(), m)).ok_or_else(|| no_attr(v, name)),
        },
        Value::Range(a, b, s) => match name {
            "start" => Ok(Value::Int(*a)),
            "stop" => Ok(Value::Int(*b)),
            "step" => Ok(Value::Int(*s)),
            "count" | "index" => Ok(Value::method(v.clone(), if name == "count" { "count" } else { "index" })),
            _ => Err(no_attr(v, name)),
        },
        Value::Namespace(d) => {
            // Namespace.__getattribute__
            d.borrow().get_str(name).cloned().ok_or_else(|| PyErr::new("AttributeError", name))
        }
        Value::Loop(l) => crate::runtime::loop_attr(l, name),
        Value::Printer(_) => {
            if matches!(name, "printer" | "eventtime" | "cache") {
                return Err(PyErr::unsupported(format!("GetStatusWrapper.{name}")));
            }
            Err(no_attr(v, name))
        }
        Value::Macro(m) => match name {
            "name" => Ok(Value::str(&m.name)),
            "arguments" => Ok(Value::tuple(m.arguments.iter().map(|a| Value::str(a)).collect())),
            "catch_kwargs" => Ok(Value::Bool(m.catch_kwargs)),
            "catch_varargs" => Ok(Value::Bool(m.catch_varargs)),
            "caller" => Ok(Value::Bool(m.caller)),
            _ => Err(no_attr(v, name)),
        },
        _ => Err(no_attr(v, name)),
    }
}

fn catches(e: &PyErr) -> bool {
    matches!(e.ty.as_str(), "TypeError" | "KeyError" | "IndexError" | "AttributeError")
}

/// Environment.getattr: getattr(obj, attr), else obj[attr], else
/// Undefined(obj=obj, name=attr)
pub fn env_getattr(obj: &Value, attr: &str) -> PyResult<Value> {
    match py_getattr(obj, attr) {
        Ok(v) => Ok(v),
        Err(e) if e.ty == "AttributeError" => match ops::getitem(obj, &Value::str(attr)) {
            Ok(v) => Ok(v),
            Err(e) if catches(&e) => Ok(Value::undefined_attr(obj.clone(), Value::str(attr))),
            Err(e) => Err(e),
        },
        Err(e) => Err(e),
    }
}

/// Environment.getitem: obj[arg], else (a str arg) getattr(obj, arg), else
/// Undefined(obj=obj, name=arg)
pub fn env_getitem(obj: &Value, arg: &Value) -> PyResult<Value> {
    match ops::getitem(obj, arg) {
        Ok(v) => Ok(v),
        Err(e) if catches(&e) => {
            if let Value::Str(s) = arg {
                match py_getattr(obj, s) {
                    Ok(v) => return Ok(v),
                    Err(e) if e.ty == "AttributeError" => {}
                    Err(e) => return Err(e),
                }
            }
            Ok(Value::undefined_attr(obj.clone(), arg.clone()))
        }
        Err(e) => Err(e),
    }
}

// ---- argument checks (CPython's texts) -----------------------------------

fn noargs(qual: &str, args: &[Value], kwargs: &[(String, Value)]) -> PyResult<()> {
    if !kwargs.is_empty() {
        return Err(PyErr::type_error(format!("{qual}() takes no keyword arguments")));
    }
    if !args.is_empty() {
        return Err(PyErr::type_error(format!("{qual}() takes no arguments ({} given)", args.len())));
    }
    Ok(())
}

fn one_arg<'a>(qual: &str, args: &'a [Value], kwargs: &[(String, Value)]) -> PyResult<&'a Value> {
    if !kwargs.is_empty() {
        return Err(PyErr::type_error(format!("{qual}() takes no keyword arguments")));
    }
    if args.len() != 1 {
        return Err(PyErr::type_error(format!("{qual}() takes exactly one argument ({} given)", args.len())));
    }
    Ok(&args[0])
}

/// "name expected at least N argument(s), got M" (positional-only)
fn nargs(name: &str, args: &[Value], kwargs: &[(String, Value)], min: usize, max: usize) -> PyResult<()> {
    if !kwargs.is_empty() {
        return Err(PyErr::type_error(format!("{name}() takes no keyword arguments")));
    }
    let n = args.len();
    let plural = |k: usize| if k == 1 { "argument" } else { "arguments" };
    if min == max && n != min {
        return Err(PyErr::type_error(format!("{name} expected {min} {}, got {n}", plural(min))));
    }
    if n < min {
        return Err(PyErr::type_error(format!("{name} expected at least {min} {}, got {n}", plural(min))));
    }
    if n > max {
        return Err(PyErr::type_error(format!("{name} expected at most {max} {}, got {n}", plural(max))));
    }
    Ok(())
}

fn str_arg<'a>(v: &'a Value, what: &str) -> PyResult<&'a str> {
    match v {
        Value::Str(s) => Ok(s),
        _ => Err(PyErr::type_error(format!("{what} must be str, not {}", v.type_name()))),
    }
}

fn index_arg(v: &Value) -> PyResult<i64> {
    match v {
        Value::Int(i) => Ok(*i),
        Value::Bool(b) => Ok(*b as i64),
        _ => Err(PyErr::type_error(format!("'{}' object cannot be interpreted as an integer", v.type_name()))),
    }
}

/// keyword or positional argument i
fn arg<'a>(args: &'a [Value], kwargs: &'a [(String, Value)], i: usize, name: &str) -> Option<&'a Value> {
    args.get(i).or_else(|| kwargs.iter().find(|(k, _)| k == name).map(|(_, v)| v))
}

fn check_kwargs(fname: &str, kwargs: &[(String, Value)], allowed: &[&str]) -> PyResult<()> {
    for (k, _) in kwargs {
        if !allowed.contains(&k.as_str()) {
            return Err(PyErr::type_error(format!("{fname}() got an unexpected keyword argument '{k}'")));
        }
    }
    Ok(())
}

// ---- str helpers ----------------------------------------------------------

fn strip_set<'a>(s: &'a str, chars: Option<&str>, left: bool, right: bool) -> &'a str {
    let f = |c: char| match chars {
        None => kiln_py::is_space(c),
        Some(set) => set.contains(c),
    };
    let mut t = s;
    if left {
        t = t.trim_start_matches(f);
    }
    if right {
        t = t.trim_end_matches(f);
    }
    t
}

/// str.split / rsplit
fn split(s: &str, sep: Option<&str>, maxsplit: i64, right: bool) -> PyResult<Vec<Value>> {
    let max = if maxsplit < 0 { usize::MAX } else { maxsplit as usize };
    match sep {
        None => {
            // runs of whitespace, no empty strings
            let chars: Vec<char> = s.chars().collect();
            let mut out: Vec<String> = Vec::new();
            if !right {
                let mut i = 0;
                let n = chars.len();
                while i < n {
                    while i < n && kiln_py::is_space(chars[i]) {
                        i += 1;
                    }
                    if i >= n {
                        break;
                    }
                    if out.len() == max {
                        let rest: String = chars[i..].iter().collect();
                        out.push(rest.trim_end_matches(kiln_py::is_space).to_string());
                        break;
                    }
                    let st = i;
                    while i < n && !kiln_py::is_space(chars[i]) {
                        i += 1;
                    }
                    out.push(chars[st..i].iter().collect());
                }
            } else {
                let mut i = chars.len();
                while i > 0 {
                    while i > 0 && kiln_py::is_space(chars[i - 1]) {
                        i -= 1;
                    }
                    if i == 0 {
                        break;
                    }
                    if out.len() == max {
                        let rest: String = chars[..i].iter().collect();
                        out.push(rest.trim_start_matches(kiln_py::is_space).to_string());
                        break;
                    }
                    let e = i;
                    while i > 0 && !kiln_py::is_space(chars[i - 1]) {
                        i -= 1;
                    }
                    out.push(chars[i..e].iter().collect());
                }
                out.reverse();
            }
            Ok(out.into_iter().map(Value::string).collect())
        }
        Some(sep) => {
            if sep.is_empty() {
                return Err(PyErr::value_error("empty separator"));
            }
            let parts: Vec<String> = if right {
                let mut v: Vec<String> = s.rsplitn(max.saturating_add(1), sep).map(|x| x.to_string()).collect();
                v.reverse();
                v
            } else {
                s.splitn(max.saturating_add(1), sep).map(|x| x.to_string()).collect()
            };
            Ok(parts.into_iter().map(Value::string).collect())
        }
    }
}

fn is_linebreak(c: char) -> bool {
    matches!(c, '\n' | '\r' | '\u{b}' | '\u{c}' | '\u{1c}' | '\u{1d}' | '\u{1e}' | '\u{85}' | '\u{2028}' | '\u{2029}')
}

/// str.splitlines(keepends)
pub fn splitlines(s: &str, keepends: bool) -> Vec<String> {
    let chars: Vec<char> = s.chars().collect();
    let mut out = Vec::new();
    let mut i = 0;
    let mut st = 0;
    while i < chars.len() {
        if is_linebreak(chars[i]) {
            let mut e = i + 1;
            if chars[i] == '\r' && chars.get(i + 1) == Some(&'\n') {
                e += 1;
            }
            let line: String = chars[st..if keepends { e } else { i }].iter().collect();
            out.push(line);
            i = e;
            st = e;
        } else {
            i += 1;
        }
    }
    if st < chars.len() {
        out.push(chars[st..].iter().collect());
    }
    out
}

fn is_cased(c: char) -> bool {
    c.is_lowercase() || c.is_uppercase()
}

fn title(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    let mut prev_cased = false;
    for c in s.chars() {
        if is_cased(c) {
            if prev_cased {
                out.extend(c.to_lowercase());
            } else {
                out.extend(c.to_uppercase());
            }
            prev_cased = true;
        } else {
            out.push(c);
            prev_cased = false;
        }
    }
    out
}

/// sub-range [start, end) of a str for find/count/startswith (char
/// indices, Python slice rules)
fn str_window(s: &str, start: Option<&Value>, end: Option<&Value>) -> PyResult<(usize, usize)> {
    let n = s.chars().count() as i64;
    let get = |v: Option<&Value>, d: i64| -> PyResult<i64> {
        match v {
            None | Some(Value::None) => Ok(d),
            Some(x) => match as_int(x) {
                Some(i) => Ok(i),
                None => Err(PyErr::type_error("slice indices must be integers or None or have an __index__ method")),
            },
        }
    };
    let adj = |i: i64| -> i64 {
        if i < 0 { (i + n).max(0) } else { i.min(n) }
    };
    let a = adj(get(start, 0)?);
    let b = adj(get(end, n)?);
    Ok((a as usize, b as usize))
}

fn char_slice(s: &str, a: usize, b: usize) -> String {
    if a >= b {
        return String::new();
    }
    s.chars().skip(a).take(b - a).collect()
}

fn byte_to_char(s: &str, byte: usize) -> usize {
    s[..byte].chars().count()
}

fn str_method(s: &Rc<str>, recv: &Value, name: &str, args: &[Value], kwargs: &[(String, Value)]) -> PyResult<Value> {
    let q = |m: &str| format!("str.{m}");
    match name {
        "lower" | "upper" | "casefold" | "swapcase" | "capitalize" | "title" | "isdigit" | "isdecimal"
        | "isnumeric" | "isalpha" | "isalnum" | "isspace" | "isupper" | "islower" | "isascii" | "istitle"
        | "isidentifier" | "isprintable" => {
            noargs(&q(name), args, kwargs)?;
            let empty = s.is_empty();
            Ok(match name {
                "lower" => Value::string(s.to_lowercase()),
                "upper" => Value::string(s.to_uppercase()),
                "casefold" => Value::string(s.to_lowercase()),
                "swapcase" => Value::string(
                    s.chars()
                        .flat_map(|c| -> Vec<char> {
                            if c.is_uppercase() {
                                c.to_lowercase().collect()
                            } else if c.is_lowercase() {
                                c.to_uppercase().collect()
                            } else {
                                vec![c]
                            }
                        })
                        .collect(),
                ),
                "capitalize" => {
                    let mut it = s.chars();
                    let mut out = String::new();
                    if let Some(c) = it.next() {
                        out.extend(c.to_uppercase());
                        for d in it {
                            out.extend(d.to_lowercase());
                        }
                    }
                    Value::string(out)
                }
                "title" => Value::string(title(s)),
                "isdigit" | "isdecimal" => Value::Bool(!empty && s.chars().all(|c| c.is_ascii_digit() || (!c.is_ascii() && c.is_numeric()))),
                "isnumeric" => Value::Bool(!empty && s.chars().all(|c| c.is_numeric())),
                "isalpha" => Value::Bool(!empty && s.chars().all(|c| c.is_alphabetic())),
                "isalnum" => Value::Bool(!empty && s.chars().all(|c| c.is_alphanumeric())),
                "isspace" => Value::Bool(!empty && s.chars().all(kiln_py::is_space)),
                "isupper" => Value::Bool(s.chars().any(|c| c.is_uppercase()) && !s.chars().any(|c| c.is_lowercase())),
                "islower" => Value::Bool(s.chars().any(|c| c.is_lowercase()) && !s.chars().any(|c| c.is_uppercase())),
                "isascii" => Value::Bool(s.is_ascii()),
                "istitle" => Value::Bool(!empty && title(s) == **s && s.chars().any(is_cased)),
                "isidentifier" => Value::Bool({
                    let mut it = s.chars();
                    matches!(it.next(), Some(c) if c == '_' || c.is_alphabetic()) && it.all(|c| c == '_' || c.is_alphanumeric())
                }),
                _ => Value::Bool(s.chars().all(kiln_py::isprintable)),
            })
        }
        "strip" | "lstrip" | "rstrip" => {
            nargs(name, args, kwargs, 0, 1)?;
            let chars = match args.first() {
                None | Some(Value::None) => None,
                Some(Value::Str(c)) => Some(&**c),
                Some(_) => return Err(PyErr::type_error(format!("{name} arg must be None or str"))),
            };
            Ok(Value::str(strip_set(s, chars, name != "rstrip", name != "lstrip")))
        }
        "split" | "rsplit" => {
            if args.len() > 2 {
                return Err(PyErr::type_error(format!("{name}() takes at most 2 arguments ({} given)", args.len())));
            }
            check_kwargs(name, kwargs, &["sep", "maxsplit"])?;
            let sep = match arg(args, kwargs, 0, "sep") {
                None | Some(Value::None) => None,
                Some(Value::Str(x)) => Some(x.to_string()),
                Some(v) => return Err(PyErr::type_error(format!("must be str or None, not {}", v.type_name()))),
            };
            let maxsplit = match arg(args, kwargs, 1, "maxsplit") {
                None => -1,
                Some(v) => index_arg(v)?,
            };
            Ok(Value::list(split(s, sep.as_deref(), maxsplit, name == "rsplit")?))
        }
        "splitlines" => {
            check_kwargs(name, kwargs, &["keepends"])?;
            let keep = match arg(args, kwargs, 0, "keepends") {
                None => false,
                Some(v) => v.truthy()?,
            };
            Ok(Value::list(splitlines(s, keep).into_iter().map(Value::string).collect()))
        }
        "replace" => {
            if !kwargs.iter().all(|(k, _)| k == "count") {
                check_kwargs(name, kwargs, &["count"])?;
            }
            if args.len() < 2 {
                return Err(PyErr::type_error(format!(
                    "replace() takes at least 2 positional arguments ({} given)",
                    args.len()
                )));
            }
            if args.len() > 3 {
                return Err(PyErr::type_error(format!("replace() takes at most 3 arguments ({} given)", args.len())));
            }
            let old = str_arg(&args[0], "replace() argument 1")?;
            let new = str_arg(&args[1], "replace() argument 2")?;
            let count = match arg(args, kwargs, 2, "count") {
                None => -1,
                Some(v) => index_arg(v)?,
            };
            Ok(Value::string(py_replace(s, old, new, count)))
        }
        "startswith" | "endswith" => {
            nargs(name, args, kwargs, 1, 3)?;
            let (a, b) = str_window(s, args.get(1), args.get(2))?;
            let sub = char_slice(s, a, b);
            let test = |p: &str| if name == "startswith" { sub.starts_with(p) } else { sub.ends_with(p) };
            match &args[0] {
                Value::Str(p) => Ok(Value::Bool(test(p))),
                Value::Tuple(t) => {
                    for p in t.iter() {
                        let Value::Str(p) = p else {
                            return Err(PyErr::type_error(format!(
                                "tuple for {name} must only contain str, not {}",
                                p.type_name()
                            )));
                        };
                        if test(p) {
                            return Ok(Value::Bool(true));
                        }
                    }
                    Ok(Value::Bool(false))
                }
                v => Err(PyErr::type_error(format!(
                    "{name} first arg must be str or a tuple of str, not {}",
                    v.type_name()
                ))),
            }
        }
        "find" | "rfind" | "index" | "rindex" | "count" => {
            nargs(name, args, kwargs, 1, 3)?;
            let sub = str_arg(&args[0], &format!("{name}() argument 1"))?;
            let (a, b) = str_window(s, args.get(1), args.get(2))?;
            let hay = char_slice(s, a, b);
            if name == "count" {
                if sub.is_empty() {
                    return Ok(Value::Int(hay.chars().count() as i64 + 1));
                }
                return Ok(Value::Int(hay.matches(sub).count() as i64));
            }
            let pos = if name.starts_with('r') { hay.rfind(sub) } else { hay.find(sub) };
            match pos {
                Some(p) => Ok(Value::Int((a + byte_to_char(&hay, p)) as i64)),
                None if name.ends_with("index") => Err(PyErr::value_error("substring not found")),
                None => Ok(Value::Int(-1)),
            }
        }
        "join" => {
            let it = one_arg(&q(name), args, kwargs)?;
            let items = match py_iter(it) {
                Ok(v) => v,
                Err(_) => return Err(PyErr::type_error("can only join an iterable")),
            };
            let mut out = String::new();
            for (i, x) in items.iter().enumerate() {
                let Value::Str(t) = x else {
                    return Err(PyErr::type_error(format!(
                        "sequence item {i}: expected str instance, {} found",
                        x.type_name()
                    )));
                };
                if i > 0 {
                    out.push_str(s);
                }
                out.push_str(t);
            }
            Ok(Value::string(out))
        }
        "format" => crate::pyfmt::str_format(s, args, kwargs).map(Value::string),
        "format_map" => {
            let m = one_arg(&q(name), args, kwargs)?;
            match m {
                Value::Dict(d) => {
                    let kw: Vec<(String, Value)> = d
                        .borrow()
                        .entries
                        .iter()
                        .filter_map(|(k, v)| k.as_str().map(|k| (k.to_string(), v.clone())))
                        .collect();
                    crate::pyfmt::str_format(s, &[], &kw).map(Value::string)
                }
                _ => Err(PyErr::unsupported("format_map of a non-dict")),
            }
        }
        "center" | "ljust" | "rjust" => {
            nargs(name, args, kwargs, 1, 2)?;
            let w = index_arg(&args[0])?;
            let fill = match args.get(1) {
                None => ' ',
                Some(Value::Str(f)) if f.chars().count() == 1 => f.chars().next().unwrap(),
                Some(Value::Str(_)) => {
                    return Err(PyErr::type_error("The fill character must be exactly one character long"));
                }
                Some(v) => {
                    return Err(PyErr::type_error(format!(
                        "{name}() argument 2 must be a unicode character, not {}",
                        v.type_name()
                    )));
                }
            };
            let n = s.chars().count() as i64;
            if w <= n {
                return Ok(recv.clone());
            }
            let pad = (w - n) as usize;
            let f = |k: usize| fill.to_string().repeat(k);
            Ok(Value::string(match name {
                "ljust" => format!("{s}{}", f(pad)),
                "rjust" => format!("{}{s}", f(pad)),
                _ => {
                    // unicode center: left = pad/2 + (pad & width & 1)
                    let left = pad / 2 + (pad & (w as usize) & 1);
                    format!("{}{s}{}", f(left), f(pad - left))
                }
            }))
        }
        "zfill" => {
            let w = index_arg(one_arg(&q(name), args, kwargs)?)?;
            let n = s.chars().count() as i64;
            if w <= n {
                return Ok(recv.clone());
            }
            let pad = "0".repeat((w - n) as usize);
            Ok(Value::string(match s.chars().next() {
                Some(c @ ('+' | '-')) => format!("{c}{pad}{}", &s[1..]),
                _ => format!("{pad}{s}"),
            }))
        }
        "partition" | "rpartition" => {
            let sep = str_arg(one_arg(&q(name), args, kwargs)?, "must be str")?;
            if sep.is_empty() {
                return Err(PyErr::value_error("empty separator"));
            }
            let pos = if name == "partition" { s.find(sep) } else { s.rfind(sep) };
            Ok(Value::tuple(match pos {
                Some(p) => vec![Value::str(&s[..p]), Value::str(sep), Value::str(&s[p + sep.len()..])],
                None if name == "partition" => vec![recv.clone(), Value::str(""), Value::str("")],
                None => vec![Value::str(""), Value::str(""), recv.clone()],
            }))
        }
        "removeprefix" | "removesuffix" => {
            let a = str_arg(one_arg(&q(name), args, kwargs)?, &format!("{name}() argument"))?;
            Ok(Value::str(if name == "removeprefix" {
                s.strip_prefix(a).unwrap_or(s)
            } else {
                s.strip_suffix(a).unwrap_or(s)
            }))
        }
        "expandtabs" => {
            let tab = match arg(args, kwargs, 0, "tabsize") {
                None => 8,
                Some(v) => index_arg(v)?,
            };
            let mut out = String::new();
            let mut col = 0i64;
            for c in s.chars() {
                if c == '\t' {
                    if tab > 0 {
                        let k = tab - col % tab;
                        out.push_str(&" ".repeat(k as usize));
                        col += k;
                    }
                } else {
                    out.push(c);
                    col = if c == '\n' || c == '\r' { 0 } else { col + 1 };
                }
            }
            Ok(Value::string(out))
        }
        _ => Err(PyErr::unsupported(format!("str.{name}()"))),
    }
}

/// str.replace(old, new, count) with Python's empty-old rule
pub fn py_replace(s: &str, old: &str, new: &str, count: i64) -> String {
    let max = if count < 0 { usize::MAX } else { count as usize };
    if old.is_empty() {
        let mut out = String::new();
        let mut n = 0;
        if n < max {
            out.push_str(new);
            n += 1;
        }
        for c in s.chars() {
            out.push(c);
            if n < max {
                out.push_str(new);
                n += 1;
            }
        }
        return out;
    }
    s.replacen(old, new, max)
}

fn list_method(l: &Rc<std::cell::RefCell<Vec<Value>>>, name: &str, args: &[Value], kwargs: &[(String, Value)]) -> PyResult<Value> {
    let q = format!("list.{name}");
    match name {
        "append" => {
            let x = one_arg(&q, args, kwargs)?.clone();
            l.borrow_mut().push(x);
            Ok(Value::None)
        }
        "extend" => {
            let items = py_iter(one_arg(&q, args, kwargs)?)?;
            l.borrow_mut().extend(items);
            Ok(Value::None)
        }
        "insert" => {
            nargs("insert", args, kwargs, 2, 2)?;
            let i = index_arg(&args[0])?;
            let mut v = l.borrow_mut();
            let n = v.len() as i64;
            let idx = if i < 0 { (i + n).max(0) } else { i.min(n) };
            v.insert(idx as usize, args[1].clone());
            Ok(Value::None)
        }
        "pop" => {
            nargs("pop", args, kwargs, 0, 1)?;
            let mut v = l.borrow_mut();
            if v.is_empty() {
                return Err(PyErr::new("IndexError", "pop from empty list"));
            }
            let n = v.len() as i64;
            let i = match args.first() {
                None => -1,
                Some(x) => index_arg(x)?,
            };
            let j = if i < 0 { i + n } else { i };
            if j < 0 || j >= n {
                return Err(PyErr::new("IndexError", "pop index out of range"));
            }
            Ok(v.remove(j as usize))
        }
        "remove" => {
            let x = one_arg(&q, args, kwargs)?;
            let mut v = l.borrow_mut();
            match v.iter().position(|y| py_eq(y, x)) {
                Some(i) => {
                    v.remove(i);
                    Ok(Value::None)
                }
                None => Err(PyErr::value_error("list.remove(x): x not in list")),
            }
        }
        "index" => {
            nargs("index", args, kwargs, 1, 3)?;
            let v = l.borrow();
            match v.iter().position(|y| py_eq(y, &args[0])) {
                Some(i) => Ok(Value::Int(i as i64)),
                None => Err(PyErr::value_error("list.index(x): x not in list")),
            }
        }
        "count" => {
            let x = one_arg(&q, args, kwargs)?;
            Ok(Value::Int(l.borrow().iter().filter(|y| py_eq(y, x)).count() as i64))
        }
        "reverse" => {
            noargs(&q, args, kwargs)?;
            l.borrow_mut().reverse();
            Ok(Value::None)
        }
        "copy" => {
            noargs(&q, args, kwargs)?;
            Ok(Value::list(l.borrow().clone()))
        }
        "clear" => {
            noargs(&q, args, kwargs)?;
            l.borrow_mut().clear();
            Ok(Value::None)
        }
        "sort" => {
            if !args.is_empty() {
                return Err(PyErr::type_error(format!("sort() takes no positional arguments")));
            }
            check_kwargs("sort", kwargs, &["key", "reverse"])?;
            if kwargs.iter().any(|(k, v)| k == "key" && !matches!(v, Value::None)) {
                return Err(PyErr::unsupported("list.sort(key=...)"));
            }
            let reverse = match kwargs.iter().find(|(k, _)| k == "reverse") {
                Some((_, v)) => v.truthy()?,
                None => false,
            };
            let items = l.borrow().clone();
            let keys = items.iter().map(|v| v.clone()).collect::<Vec<_>>();
            let sorted = crate::filters::sort_by_keys(items, keys, reverse)?;
            *l.borrow_mut() = sorted;
            Ok(Value::None)
        }
        _ => Err(PyErr::unsupported(format!("list.{name}()"))),
    }
}

/// dict(...) / dict.update(...) argument: a mapping or pairs, then kwargs
pub fn dict_update(d: &mut Dict, fname: &str, args: &[Value], kwargs: &[(String, Value)]) -> PyResult<()> {
    if args.len() > 1 {
        return Err(PyErr::type_error(format!("{fname} expected at most 1 argument, got {}", args.len())));
    }
    if let Some(a) = args.first() {
        match a {
            Value::Dict(o) => {
                let o = o.borrow().clone();
                for (k, v) in o.entries {
                    d.set(k, v);
                }
            }
            _ => {
                let items = py_iter(a)?;
                for (i, it) in items.iter().enumerate() {
                    let pair = match it {
                        Value::Tuple(t) | Value::Coord(t) => (**t).clone(),
                        Value::List(l) => l.borrow().clone(),
                        Value::Str(_) => py_iter(it)?,
                        _ => return Err(PyErr::type_error("object is not iterable")),
                    };
                    if pair.len() != 2 {
                        return Err(PyErr::value_error(format!(
                            "dictionary update sequence element #{i} has length {}; 2 is required",
                            pair.len()
                        )));
                    }
                    pair[0].check_hashable().map_err(|_| ops::dict_key_error(&pair[0]))?;
                    d.set(pair[0].clone(), pair[1].clone());
                }
            }
        }
    }
    for (k, v) in kwargs {
        d.set(Value::str(k), v.clone());
    }
    Ok(())
}

fn dict_method(dv: &Value, d: &Rc<std::cell::RefCell<Dict>>, name: &str, args: &[Value], kwargs: &[(String, Value)]) -> PyResult<Value> {
    let q = format!("dict.{name}");
    match name {
        "get" => {
            nargs("get", args, kwargs, 1, 2)?;
            args[0].check_hashable().map_err(|_| ops::dict_key_error(&args[0]))?;
            Ok(d.borrow().get(&args[0]).cloned().unwrap_or_else(|| args.get(1).cloned().unwrap_or(Value::None)))
        }
        "items" => {
            noargs(&q, args, kwargs)?;
            Ok(Value::View(d.clone(), ViewKind::Items))
        }
        "keys" => {
            noargs(&q, args, kwargs)?;
            Ok(Value::View(d.clone(), ViewKind::Keys))
        }
        "values" => {
            noargs(&q, args, kwargs)?;
            Ok(Value::View(d.clone(), ViewKind::Values))
        }
        "update" => {
            let mut nd = d.borrow().clone();
            dict_update(&mut nd, "update", args, kwargs)?;
            *d.borrow_mut() = nd;
            Ok(Value::None)
        }
        "pop" => {
            nargs("pop", args, kwargs, 1, 2)?;
            args[0].check_hashable().map_err(|_| ops::dict_key_error(&args[0]))?;
            let r = d.borrow_mut().remove(&args[0]);
            match r {
                Some(v) => Ok(v),
                None => match args.get(1) {
                    Some(dflt) => Ok(dflt.clone()),
                    None => Err(PyErr::new("KeyError", repr(&args[0])?)),
                },
            }
        }
        "popitem" => {
            noargs(&q, args, kwargs)?;
            let r = d.borrow_mut().entries.pop();
            match r {
                Some((k, v)) => Ok(Value::tuple(vec![k, v])),
                None => Err(PyErr::new("KeyError", "'popitem(): dictionary is empty'")),
            }
        }
        "setdefault" => {
            nargs("setdefault", args, kwargs, 1, 2)?;
            args[0].check_hashable().map_err(|_| ops::dict_key_error(&args[0]))?;
            if let Some(v) = d.borrow().get(&args[0]) {
                return Ok(v.clone());
            }
            let v = args.get(1).cloned().unwrap_or(Value::None);
            d.borrow_mut().set(args[0].clone(), v.clone());
            Ok(v)
        }
        "copy" => {
            noargs(&q, args, kwargs)?;
            Ok(Value::dict(d.borrow().clone()))
        }
        "clear" => {
            noargs(&q, args, kwargs)?;
            d.borrow_mut().entries.clear();
            Ok(Value::None)
        }
        _ => {
            let _ = dv;
            Err(PyErr::unsupported(format!("dict.{name}()")))
        }
    }
}

/// recv.name(*args, **kwargs)
pub fn call_method(recv: &Value, name: &str, args: &[Value], kwargs: &[(String, Value)]) -> PyResult<Value> {
    match recv {
        Value::Str(s) => str_method(s, recv, name, args, kwargs),
        Value::List(l) => list_method(l, name, args, kwargs),
        Value::Dict(d) => dict_method(recv, d, name, args, kwargs),
        Value::Tuple(t) | Value::Coord(t) => {
            let q = format!("tuple.{name}");
            match name {
                "count" => {
                    if args.len() != 1 || !kwargs.is_empty() {
                        return Err(PyErr::type_error(format!(
                            "tuple.count() takes exactly one argument ({} given)",
                            args.len()
                        )));
                    }
                    Ok(Value::Int(t.iter().filter(|y| py_eq(y, &args[0])).count() as i64))
                }
                "index" => {
                    nargs("index", args, kwargs, 1, 3)?;
                    match t.iter().position(|y| py_eq(y, &args[0])) {
                        Some(i) => Ok(Value::Int(i as i64)),
                        None => Err(PyErr::value_error("tuple.index(x): x not in tuple")),
                    }
                }
                _ => Err(PyErr::unsupported(q)),
            }
        }
        Value::Int(_) | Value::Bool(_) => {
            let i = as_int(recv).unwrap();
            match name {
                "bit_length" => {
                    noargs("int.bit_length", args, kwargs)?;
                    Ok(Value::Int(64 - i.unsigned_abs().leading_zeros() as i64))
                }
                "conjugate" => Ok(Value::Int(i)),
                "is_integer" => Ok(Value::Bool(true)),
                _ => Err(PyErr::unsupported(format!("int.{name}()"))),
            }
        }
        Value::Float(f) => match name {
            "is_integer" => {
                noargs("float.is_integer", args, kwargs)?;
                Ok(Value::Bool(f.is_finite() && f.fract() == 0.0))
            }
            "conjugate" => Ok(Value::Float(*f)),
            _ => Err(PyErr::unsupported(format!("float.{name}()"))),
        },
        Value::Range(..) => match name {
            "count" => {
                let x = one_arg("range.count", args, kwargs)?;
                Ok(Value::Int(range_items(recv).iter().filter(|y| py_eq(y, x)).count() as i64))
            }
            _ => {
                let x = one_arg("range.index", args, kwargs)?;
                match range_items(recv).iter().position(|y| py_eq(y, x)) {
                    Some(i) => Ok(Value::Int(i as i64)),
                    None => Err(PyErr::value_error(format!("{} is not in range", repr(x)?))),
                }
            }
        },
        _ => Err(PyErr::unsupported(format!("{}.{name}()", recv.type_name()))),
    }
}
