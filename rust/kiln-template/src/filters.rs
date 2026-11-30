//! jinja2/filters.py and jinja2/tests.py (3.1.6), autoescape off, as
//! Klipper's environment has them: the same results, the same "0 on bad
//! input" of |int and |float, Python's round/sum/min/max/sorted rules.

use crate::bind::{bind, Sig};
use crate::error::{PyErr, PyResult};
use crate::methods::{env_getitem, py_replace};
use crate::mt::Mt;
use crate::ops;
use crate::value::*;
use std::cmp::Ordering;

pub struct FilterEnv<'a> {
    pub rng: &'a mut Mt,
}

fn sig(name: &'static str, params: &'static [&'static str], ndefaults: usize) -> Sig {
    Sig { name, params, ndefaults, varargs: false, varkw: false }
}

fn soft_str(v: &Value) -> PyResult<String> {
    to_str(v)
}

fn builtin_one(name: &str, args: &[Value], kwargs: &[(String, Value)]) -> PyResult<()> {
    if !kwargs.is_empty() {
        return Err(PyErr::type_error(format!("{name}() takes no keyword arguments")));
    }
    if !args.is_empty() {
        return Err(PyErr::type_error(format!("{name}() takes exactly one argument ({} given)", args.len() + 1)));
    }
    Ok(())
}

/// int(x) for a str, base 10 (Python's int(): whitespace, underscores)
fn int_of_str(s: &str, base: i64) -> Option<i64> {
    if base == 10 {
        return kiln_py::parse_int(s).ok().map(kiln_py::int_to_i64);
    }
    let b = u32::try_from(base).ok()?;
    kiln_py::parse_int_base(s, b).ok().map(kiln_py::int_to_i64)
}

/// float(x) of a template value (TypeError/ValueError as Python's)
pub fn py_float(v: &Value) -> PyResult<f64> {
    match v {
        Value::Float(f) => Ok(*f),
        Value::Int(i) => Ok(*i as f64),
        Value::Bool(b) => Ok(*b as i64 as f64),
        Value::Str(s) => kiln_py::parse_float(s)
            .map_err(|_| PyErr::value_error(format!("could not convert string to float: {}", kiln_py::repr_str(s)))),
        Value::Undefined(u) => Err(undefined_error(u)),
        _ => Err(PyErr::type_error(format!(
            "float() argument must be a string or a real number, not '{}'",
            v.type_name()
        ))),
    }
}

// do_int
fn do_int(value: &Value, default: Value, base: &Value) -> PyResult<Value> {
    // int(value, base) / int(value)
    let first: PyResult<Value> = match value {
        Value::Str(s) => {
            let b = as_int(base).ok_or_else(|| {
                PyErr::type_error(format!("'{}' object cannot be interpreted as an integer", base.type_name()))
            })?;
            match int_of_str(s, b) {
                Some(i) => Ok(Value::Int(i)),
                None => Err(PyErr::value_error("invalid literal")),
            }
        }
        Value::Int(i) => Ok(Value::Int(*i)),
        Value::Bool(b) => Ok(Value::Int(*b as i64)),
        Value::Float(f) => match crate::pyfmt::float_to_i64(*f) {
            Ok(Some(i)) => Ok(Value::Int(i)),
            Ok(None) => Err(PyErr::unsupported("an int beyond 64 bits")),
            Err(e) => Err(e),
        },
        Value::Undefined(u) => return Err(undefined_error(u)),
        _ => Err(PyErr::type_error("int()")),
    };
    match first {
        Ok(v) => Ok(v),
        Err(e) if e.ty == "TypeError" || e.ty == "ValueError" => {
            // int(float(value)), else the default
            match py_float(value) {
                Ok(f) => match crate::pyfmt::float_to_i64(f) {
                    Ok(Some(i)) => Ok(Value::Int(i)),
                    Ok(None) => Err(PyErr::unsupported("an int beyond 64 bits")),
                    Err(_) => Ok(default),
                },
                Err(e) if e.ty == "TypeError" || e.ty == "ValueError" => Ok(default),
                Err(e) => Err(e),
            }
        }
        Err(e) => Err(e),
    }
}

/// Python's round(x, ndigits) for a float, ndigits >= 0 or < 0
fn round_float(x: f64, nd: i64) -> f64 {
    if !x.is_finite() || x == 0.0 {
        return x;
    }
    if nd > 400 {
        return x;
    }
    if (0..=22).contains(&nd) {
        let r = kiln_py::round_ndigits(x, nd as usize);
        return if r == 0.0 { 0.0f64.copysign(x) } else { r };
    }
    if nd > 0 {
        let r: f64 = format!("{:.*}", nd as usize, x).parse().unwrap();
        return if r == 0.0 { 0.0f64.copysign(x) } else { r };
    }
    // round to 10**-nd: the exact decimal value, half to even
    let s = format!("{:.1100}", x.abs());
    let (ip, fp) = s.split_once('.').unwrap();
    let k = (-nd) as usize;
    if k > ip.len() {
        return 0.0f64.copysign(x);
    }
    let keep = &ip[..ip.len() - k];
    let rest = &ip[ip.len() - k..];
    let first = rest.as_bytes()[0];
    let tail_nonzero = rest[1..].bytes().any(|b| b != b'0') || fp.bytes().any(|b| b != b'0');
    let mut digits: Vec<u8> = if keep.is_empty() { vec![b'0'] } else { keep.as_bytes().to_vec() };
    let last_odd = (digits[digits.len() - 1] - b'0') % 2 == 1;
    let up = first > b'5' || (first == b'5' && (tail_nonzero || last_odd));
    if up {
        let mut i = digits.len();
        loop {
            if i == 0 {
                digits.insert(0, b'1');
                break;
            }
            i -= 1;
            if digits[i] == b'9' {
                digits[i] = b'0';
            } else {
                digits[i] += 1;
                break;
            }
        }
    }
    let mut t = String::from_utf8(digits).unwrap();
    t.push_str(&"0".repeat(k));
    let r: f64 = t.parse().unwrap();
    if r == 0.0 { 0.0f64.copysign(x) } else { r.copysign(x) }
}

/// round(value, precision) as Python's builtin
fn py_round(value: &Value, precision: &Value) -> PyResult<Value> {
    let nd = match precision {
        Value::Int(i) => *i,
        Value::Bool(b) => *b as i64,
        Value::None => return Err(PyErr::unsupported("round(x, None)")),
        p => {
            return Err(PyErr::type_error(format!("'{}' object cannot be interpreted as an integer", p.type_name())));
        }
    };
    match value {
        Value::Float(f) => Ok(Value::Float(round_float(*f, nd))),
        Value::Int(_) | Value::Bool(_) => {
            let i = as_int(value).unwrap();
            if nd >= 0 {
                return Ok(Value::Int(i));
            }
            if nd < -18 {
                return Ok(Value::Int(0));
            }
            let p = 10i64.pow((-nd) as u32);
            let q = i.div_euclid(p);
            let r = i.rem_euclid(p);
            let half = p / 2;
            let q = if r > half || (r == half && q % 2 != 0) { q + 1 } else { q };
            Ok(Value::Int(q * p))
        }
        Value::Undefined(_) => Err(PyErr::type_error("type Undefined doesn't define __round__ method")),
        _ => Err(PyErr::type_error(format!("type {} doesn't define __round__ method", value.type_name()))),
    }
}

/// math.ceil/floor(x) as a float (do_round's ceil/floor methods)
fn math_int(v: &Value, ceil: bool) -> PyResult<f64> {
    match v {
        Value::Int(i) => Ok(*i as f64),
        Value::Bool(b) => Ok(*b as i64 as f64),
        Value::Float(f) => {
            if f.is_infinite() {
                return Err(PyErr::overflow("cannot convert float infinity to integer"));
            }
            if f.is_nan() {
                return Err(PyErr::value_error("cannot convert float NaN to integer"));
            }
            Ok(if ceil { f.ceil() } else { f.floor() })
        }
        Value::Undefined(u) => Err(undefined_error(u)),
        _ => Err(PyErr::type_error(format!("must be real number, not {}", v.type_name()))),
    }
}

/// CPython's builtin sum(iterable, start) (int fast path, then floats with
/// Neumaier compensation, then generic +)
pub fn py_sum(items: Vec<Value>, start: Value) -> PyResult<Value> {
    if let Value::Str(_) = start {
        return Err(PyErr::type_error("sum() can't sum strings [use ''.join(seq) instead]"));
    }
    let mut it = items.into_iter();
    let mut result = start;
    if let Value::Int(mut i) = result {
        loop {
            let Some(item) = it.next() else {
                return Ok(Value::Int(i));
            };
            if let Value::Int(_) | Value::Bool(_) = item {
                if let Some(s) = i.checked_add(as_int(&item).unwrap()) {
                    i = s;
                    continue;
                }
            }
            result = ops::binop(crate::ast::BinOp::Add, &Value::Int(i), &item)?;
            break;
        }
    }
    if let Value::Float(mut f) = result {
        let mut c = 0.0f64;
        loop {
            let Some(item) = it.next() else {
                if c != 0.0 && c.is_finite() {
                    f += c;
                }
                return Ok(Value::Float(f));
            };
            if let Value::Float(x) = item {
                let t = f + x;
                if f.abs() >= x.abs() {
                    c += (f - t) + x;
                } else {
                    c += (x - t) + f;
                }
                f = t;
                continue;
            }
            if let Value::Int(_) | Value::Bool(_) = item {
                f += as_int(&item).unwrap() as f64;
                continue;
            }
            if c != 0.0 && c.is_finite() {
                f += c;
            }
            result = ops::binop(crate::ast::BinOp::Add, &Value::Float(f), &item)?;
            break;
        }
    }
    for item in it {
        result = ops::binop(crate::ast::BinOp::Add, &result, &item)?;
    }
    Ok(result)
}

/// a < b as list.sort's ISLT
fn islt(a: &Value, b: &Value) -> PyResult<bool> {
    py_cmp(a, b, Ordering::Less, false)
}

/// list.sort on keys (stable; CPython's count_run + binary insertion for
/// the comparison order); reverse as sorted(reverse=True)
pub fn sort_by_keys(items: Vec<Value>, keys: Vec<Value>, reverse: bool) -> PyResult<Vec<Value>> {
    let mut pairs: Vec<(Value, Value)> = keys.into_iter().zip(items).collect();
    if reverse {
        pairs.reverse();
    }
    let n = pairs.len();
    if n >= 2 {
        // count_run
        let mut run = 2;
        if islt(&pairs[1].0, &pairs[0].0)? {
            while run < n && islt(&pairs[run].0, &pairs[run - 1].0)? {
                run += 1;
            }
            pairs[..run].reverse();
        } else {
            while run < n && !islt(&pairs[run].0, &pairs[run - 1].0)? {
                run += 1;
            }
        }
        // binarysort
        for start in run..n {
            let (mut l, mut r) = (0, start);
            while l < r {
                let p = l + (r - l) / 2;
                if islt(&pairs[start].0, &pairs[p].0)? {
                    r = p;
                } else {
                    l = p + 1;
                }
            }
            let x = pairs.remove(start);
            pairs.insert(l, x);
        }
    }
    if reverse {
        pairs.reverse();
    }
    Ok(pairs.into_iter().map(|(_, v)| v).collect())
}

fn ignore_case(v: Value) -> Value {
    match &v {
        Value::Str(s) => Value::string(s.to_lowercase()),
        _ => v,
    }
}

/// _prepare_attribute_parts
fn attr_parts(attr: &Value) -> Vec<Value> {
    match attr {
        Value::None => Vec::new(),
        Value::Str(s) => s
            .split('.')
            .map(|x| {
                if !x.is_empty() && x.chars().all(|c| c.is_ascii_digit()) {
                    Value::Int(x.parse().unwrap_or(0))
                } else {
                    Value::str(x)
                }
            })
            .collect(),
        other => vec![other.clone()],
    }
}

/// make_attrgetter(environment, attribute, postprocess, default)
fn attrgetter(item: &Value, parts: &[Value], lower: bool, default: Option<&Value>) -> PyResult<Value> {
    let mut v = item.clone();
    for p in parts {
        v = env_getitem(&v, p)?;
        if let Some(d) = default {
            if v.is_undefined() {
                v = d.clone();
            }
        }
    }
    Ok(if lower { ignore_case(v) } else { v })
}

/// make_multi_attrgetter: a list of the comma separated attributes
fn multi_attrgetter(item: &Value, attr: &Value, lower: bool) -> PyResult<Value> {
    let split: Vec<Value> = match attr {
        Value::Str(s) => s.split(',').map(Value::str).collect(),
        other => vec![other.clone()],
    };
    let mut out = Vec::new();
    for a in split {
        out.push(attrgetter(item, &attr_parts(&a), lower, None)?);
    }
    Ok(Value::list(out))
}

fn min_max(value: &Value, case_sensitive: bool, attribute: &Value, max: bool) -> PyResult<Value> {
    let items = py_iter(value)?;
    if items.is_empty() {
        return Ok(Value::undefined_hint("No aggregated item, sequence was empty."));
    }
    let parts = attr_parts(attribute);
    let mut best = items[0].clone();
    let mut bestk = attrgetter(&best, &parts, !case_sensitive, None)?;
    for it in items.into_iter().skip(1) {
        let k = attrgetter(&it, &parts, !case_sensitive, None)?;
        let better = if max { py_cmp(&k, &bestk, Ordering::Greater, false)? } else { py_cmp(&k, &bestk, Ordering::Less, false)? };
        if better {
            best = it;
            bestk = k;
        }
    }
    Ok(best)
}

fn title(s: &str) -> String {
    // re.split(r"([-\s({\[<]+)") then item[0].upper() + item[1:].lower()
    let is_sep = |c: char| c == '-' || kiln_py::is_space(c) || matches!(c, '(' | '{' | '[' | '<');
    let mut out = String::new();
    let mut cur = String::new();
    let mut cur_sep = false;
    let flush = |out: &mut String, cur: &mut String| {
        let mut it = cur.chars();
        if let Some(f) = it.next() {
            out.extend(f.to_uppercase());
            out.push_str(&it.as_str().to_lowercase());
        }
        cur.clear();
    };
    for c in s.chars() {
        let sep = is_sep(c);
        if sep != cur_sep && !cur.is_empty() {
            flush(&mut out, &mut cur);
        }
        cur_sep = sep;
        cur.push(c);
    }
    flush(&mut out, &mut cur);
    out
}

fn wordcount(s: &str) -> i64 {
    // _word_re = r"\w+"
    let mut n = 0;
    let mut inword = false;
    for c in s.chars() {
        let w = c == '_' || c.is_alphanumeric();
        if w && !inword {
            n += 1;
        }
        inword = w;
    }
    n
}

fn args_kw<'a>(name: &str, a: &'a [Value], kw: &'a [(String, Value)]) -> (Vec<Value>, Vec<(String, Value)>) {
    let _ = name;
    (a.to_vec(), kw.to_vec())
}

/// Environment.call_filter: filters[name](value, *args, **kwargs)
pub fn call_filter(name: &str, value: Value, args: &[Value], kwargs: &[(String, Value)], fe: &mut FilterEnv) -> PyResult<Value> {
    let a = |b: &crate::bind::Bound, i: usize| b.get(i).cloned();
    match name {
        "int" => {
            let b = bind(&sig("do_int", &["value", "default", "base"], 2), 1, args, kwargs)?;
            do_int(&value, a(&b, 1).unwrap_or(Value::Int(0)), &a(&b, 2).unwrap_or(Value::Int(10)))
        }
        "float" => {
            let b = bind(&sig("do_float", &["value", "default"], 1), 1, args, kwargs)?;
            match py_float(&value) {
                Ok(f) => Ok(Value::Float(f)),
                Err(e) if e.ty == "TypeError" || e.ty == "ValueError" => Ok(a(&b, 1).unwrap_or(Value::Float(0.0))),
                Err(e) => Err(e),
            }
        }
        "default" | "d" => {
            let b = bind(&sig("do_default", &["value", "default_value", "boolean"], 2), 1, args, kwargs)?;
            let boolean = match a(&b, 2) {
                Some(v) => v.truthy()?,
                None => false,
            };
            if value.is_undefined() || (boolean && !value.truthy()?) {
                return Ok(a(&b, 1).unwrap_or_else(|| Value::str("")));
            }
            Ok(value)
        }
        "string" => {
            bind(&sig("soft_str", &["s"], 0), 1, args, kwargs)?;
            match value {
                Value::Str(_) => Ok(value),
                _ => Ok(Value::string(to_str(&value)?)),
            }
        }
        "upper" | "lower" | "capitalize" | "title" | "wordcount" => {
            let fname = match name {
                "upper" => "do_upper",
                "lower" => "do_lower",
                "capitalize" => "do_capitalize",
                "title" => "do_title",
                _ => "do_wordcount",
            };
            bind(&sig(fname, &["s"], 0), 1, args, kwargs)?;
            let s = soft_str(&value)?;
            Ok(match name {
                "upper" => Value::string(s.to_uppercase()),
                "lower" => Value::string(s.to_lowercase()),
                "capitalize" => crate::methods::call_method(&Value::string(s), "capitalize", &[], &[])?,
                "title" => Value::string(title(&s)),
                _ => Value::Int(wordcount(&s)),
            })
        }
        "abs" => {
            builtin_one("abs", args, kwargs)?;
            match &value {
                Value::Int(i) => Ok(Value::Int(i.checked_abs().ok_or_else(|| PyErr::unsupported("int beyond 64 bits"))?)),
                Value::Bool(b) => Ok(Value::Int(*b as i64)),
                Value::Float(f) => Ok(Value::Float(f.abs())),
                Value::Undefined(_) => Err(PyErr::type_error("bad operand type for abs(): 'Undefined'")),
                v => Err(PyErr::type_error(format!("bad operand type for abs(): '{}'", v.type_name()))),
            }
        }
        "length" | "count" => {
            builtin_one("len", args, kwargs)?;
            Ok(Value::Int(py_len(&value)?))
        }
        "round" => {
            let b = bind(&sig("do_round", &["value", "precision", "method"], 2), 1, args, kwargs)?;
            let method = a(&b, 2).unwrap_or_else(|| Value::str("common"));
            let m = method.as_str().unwrap_or("");
            if !matches!(m, "common" | "ceil" | "floor") {
                return Err(PyErr::filter_arg("method must be common, ceil or floor"));
            }
            let precision = a(&b, 1).unwrap_or(Value::Int(0));
            if m == "common" {
                return py_round(&value, &precision);
            }
            // func(value * (10**precision)) / (10**precision)
            let p = ops::binop(crate::ast::BinOp::Pow, &Value::Int(10), &precision)?;
            let scaled = ops::binop(crate::ast::BinOp::Mul, &value, &p)?;
            let r = math_int(&scaled, m == "ceil")?;
            ops::binop(crate::ast::BinOp::Div, &Value::Int(r as i64), &p).or_else(|_| {
                ops::binop(crate::ast::BinOp::Div, &Value::Float(r), &p)
            })
        }
        "join" => {
            let b = bind(&sig("sync_do_join", &["eval_ctx", "value", "d", "attribute"], 2), 2, args, kwargs)?;
            let d = a(&b, 2).unwrap_or_else(|| Value::str(""));
            let mut items = py_iter(&value)?;
            if let Some(attr) = a(&b, 3).filter(|v| !matches!(v, Value::None)) {
                let parts = attr_parts(&attr);
                items = items.iter().map(|i| attrgetter(i, &parts, false, None)).collect::<PyResult<_>>()?;
            }
            let sep = to_str(&d)?;
            let mut out = String::new();
            for (i, it) in items.iter().enumerate() {
                if i > 0 {
                    out.push_str(&sep);
                }
                str_into(&mut out, it)?;
            }
            Ok(Value::string(out))
        }
        "list" => {
            bind(&sig("sync_do_list", &["value"], 0), 1, args, kwargs)?;
            Ok(Value::list(py_iter(&value)?))
        }
        "first" => {
            bind(&sig("sync_do_first", &["environment", "seq"], 0), 2, args, kwargs)?;
            let items = match &value {
                Value::Iter(it) => it.borrow_mut().next()?.into_iter().collect(),
                _ => py_iter(&value)?,
            };
            Ok(items.into_iter().next().unwrap_or_else(|| Value::undefined_hint("No first item, sequence was empty.")))
        }
        "last" => {
            bind(&sig("do_last", &["environment", "seq"], 0), 2, args, kwargs)?;
            if let Value::Iter(i) = &value {
                return Err(PyErr::type_error(format!("'{}' object is not reversible", i.borrow().type_name)));
            }
            let items = py_iter(&value)?;
            Ok(items.into_iter().last().unwrap_or_else(|| Value::undefined_hint("No last item, sequence was empty.")))
        }
        "reverse" => {
            bind(&sig("do_reverse", &["value"], 0), 1, args, kwargs)?;
            match &value {
                Value::Str(s) => Ok(Value::string(s.chars().rev().collect())),
                Value::Iter(_) => {
                    let mut v = py_iter(&value)?;
                    v.reverse();
                    Ok(Value::list(v))
                }
                Value::List(_) | Value::Tuple(_) | Value::Coord(_) | Value::Dict(_) | Value::Range(..) | Value::Undefined(_) => {
                    let mut v = py_iter(&value)?;
                    v.reverse();
                    let tn = match &value {
                        Value::List(_) => "list_reverseiterator",
                        Value::Dict(_) => "dict_reversekeyiterator",
                        Value::Range(..) => "range_iterator",
                        _ => "reversed",
                    };
                    Ok(Value::iter(v, tn))
                }
                _ => match py_iter(&value) {
                    Ok(mut v) => {
                        v.reverse();
                        Ok(Value::list(v))
                    }
                    Err(_) => Err(PyErr::filter_arg("argument must be iterable")),
                },
            }
        }
        "min" | "max" => {
            let b = bind(
                &sig(if name == "min" { "do_min" } else { "do_max" }, &["environment", "value", "case_sensitive", "attribute"], 2),
                2,
                args,
                kwargs,
            )?;
            let cs = match a(&b, 2) {
                Some(v) => v.truthy()?,
                None => false,
            };
            min_max(&value, cs, &a(&b, 3).unwrap_or(Value::None), name == "max")
        }
        "sum" => {
            let b = bind(&sig("sync_do_sum", &["environment", "iterable", "attribute", "start"], 2), 2, args, kwargs)?;
            let mut items = py_iter(&value)?;
            if let Some(attr) = a(&b, 2).filter(|v| !matches!(v, Value::None)) {
                let parts = attr_parts(&attr);
                items = items.iter().map(|i| attrgetter(i, &parts, false, None)).collect::<PyResult<_>>()?;
            }
            py_sum(items, a(&b, 3).unwrap_or(Value::Int(0)))
        }
        "sort" => {
            let b = bind(
                &sig("do_sort", &["environment", "value", "reverse", "case_sensitive", "attribute"], 3),
                2,
                args,
                kwargs,
            )?;
            let reverse = match a(&b, 2) {
                Some(v) => v.truthy()?,
                None => false,
            };
            let cs = match a(&b, 3) {
                Some(v) => v.truthy()?,
                None => false,
            };
            let attr = a(&b, 4).unwrap_or(Value::None);
            let items = py_iter(&value)?;
            let keys = items.iter().map(|i| multi_attrgetter(i, &attr, !cs)).collect::<PyResult<Vec<_>>>()?;
            Ok(Value::list(sort_by_keys(items, keys, reverse)?))
        }
        "dictsort" => {
            let b = bind(&sig("do_dictsort", &["value", "case_sensitive", "by", "reverse"], 3), 1, args, kwargs)?;
            let cs = match a(&b, 1) {
                Some(v) => v.truthy()?,
                None => false,
            };
            let by = a(&b, 2).unwrap_or_else(|| Value::str("key"));
            let pos = match by.as_str() {
                Some("key") => 0,
                Some("value") => 1,
                _ => return Err(PyErr::filter_arg("You can only sort by either \"key\" or \"value\"")),
            };
            let reverse = match a(&b, 3) {
                Some(v) => v.truthy()?,
                None => false,
            };
            let Value::Dict(d) = &value else {
                return Err(PyErr::new("AttributeError", format!("'{}' object has no attribute 'items'", value.type_name())));
            };
            let items: Vec<Value> =
                d.borrow().entries.iter().map(|(k, v)| Value::tuple(vec![k.clone(), v.clone()])).collect();
            let keys: Vec<Value> = d
                .borrow()
                .entries
                .iter()
                .map(|(k, v)| {
                    let x = if pos == 0 { k.clone() } else { v.clone() };
                    if cs { x } else { ignore_case(x) }
                })
                .collect();
            Ok(Value::list(sort_by_keys(items, keys, reverse)?))
        }
        "unique" => {
            let b = bind(
                &sig("sync_do_unique", &["environment", "value", "case_sensitive", "attribute"], 2),
                2,
                args,
                kwargs,
            )?;
            let cs = match a(&b, 2) {
                Some(v) => v.truthy()?,
                None => false,
            };
            let parts = attr_parts(&a(&b, 3).unwrap_or(Value::None));
            let mut seen: Vec<Value> = Vec::new();
            let mut out = Vec::new();
            let r = (|| -> PyResult<()> {
                for it in py_iter(&value)? {
                    let k = attrgetter(&it, &parts, !cs, None)?;
                    k.check_hashable()?;
                    if !seen.iter().any(|s| py_eq(s, &k)) {
                        seen.push(k);
                        out.push(it);
                    }
                }
                Ok(())
            })();
            Ok(Value::generator_result(match r {
                Ok(()) => Ok(out),
                Err(e) => Err((out, e)),
            }, "sync_do_unique"))
        }
        "items" => {
            bind(&sig("do_items", &["value"], 0), 1, args, kwargs)?;
            match &value {
                Value::Undefined(_) => Ok(Value::generator(Vec::new(), "do_items")),
                Value::Dict(d) => Ok(Value::generator(
                    d.borrow().entries.iter().map(|(k, v)| Value::tuple(vec![k.clone(), v.clone()])).collect(),
                    "do_items",
                )),
                _ => Err(PyErr::type_error("Can only get item pairs from a mapping.")),
            }
        }
        "replace" => {
            let b = bind(&sig("do_replace", &["eval_ctx", "s", "old", "new", "count"], 1), 2, args, kwargs)?;
            let count = match a(&b, 4) {
                None | Some(Value::None) => -1,
                Some(v) => as_int(&v).ok_or_else(|| {
                    PyErr::type_error(format!("'{}' object cannot be interpreted as an integer", v.type_name()))
                })?,
            };
            let s = to_str(&value)?;
            let old = to_str(&a(&b, 2).unwrap())?;
            let new = to_str(&a(&b, 3).unwrap())?;
            Ok(Value::string(py_replace(&s, &old, &new, count)))
        }
        "trim" => {
            let b = bind(&sig("do_trim", &["value", "chars"], 1), 1, args, kwargs)?;
            let s = soft_str(&value)?;
            crate::methods::call_method(&Value::string(s), "strip", &[a(&b, 1).unwrap_or(Value::None)], &[])
        }
        "center" => {
            let b = bind(&sig("do_center", &["value", "width"], 1), 1, args, kwargs)?;
            let s = soft_str(&value)?;
            crate::methods::call_method(&Value::string(s), "center", &[a(&b, 1).unwrap_or(Value::Int(80))], &[])
        }
        "format" => {
            let (pa, kw) = args_kw(name, args, kwargs);
            if !pa.is_empty() && !kw.is_empty() {
                return Err(PyErr::filter_arg("can't handle positional and keyword arguments at the same time"));
            }
            let s = soft_str(&value)?;
            let argv = if !kw.is_empty() {
                let mut d = Dict::new();
                for (k, v) in kw {
                    d.set(Value::string(k), v);
                }
                Value::dict(d)
            } else {
                Value::tuple(pa)
            };
            crate::pyfmt::percent_format(&s, &argv).map(Value::string)
        }
        "random" => {
            bind(&sig("do_random", &["context", "seq"], 0), 2, args, kwargs)?;
            // random.choice(seq): len(seq), seq[i]
            let n = py_len(&value)?;
            if n == 0 {
                return Ok(Value::undefined_hint("No random item, sequence was empty."));
            }
            let i = fe.rng.randbelow(n as u64) as i64;
            match &value {
                Value::Undefined(u) => Err(undefined_error(u)),
                _ => ops::getitem(&value, &Value::Int(i)),
            }
        }
        "map" => {
            // sync_do_map(context, value, *args, **kwargs): a generator,
            // its body runs when it is iterated
            let mut out = Vec::new();
            let r = (|| -> PyResult<()> {
                if !value.truthy()? {
                    return Ok(());
                }
                let items = py_iter(&value)?;
                if args.is_empty() && kwargs.iter().any(|(k, _)| k == "attribute") {
                    let attr = kwargs.iter().find(|(k, _)| k == "attribute").unwrap().1.clone();
                    let default = kwargs.iter().find(|(k, _)| k == "default").map(|(_, v)| v.clone());
                    if let Some((k, _)) = kwargs.iter().find(|(k, _)| k != "attribute" && k != "default") {
                        return Err(PyErr::filter_arg(format!("Unexpected keyword argument {}", kiln_py::repr_str(k))));
                    }
                    let parts = attr_parts(&attr);
                    let dflt = default.filter(|v| !matches!(v, Value::None));
                    for it in items {
                        out.push(attrgetter(&it, &parts, false, dflt.as_ref())?);
                    }
                } else {
                    let Some(fname) = args.first() else {
                        return Err(PyErr::filter_arg("map requires a filter argument"));
                    };
                    let fname = to_str(fname)?;
                    for it in items {
                        if !crate::compile::FILTERS.contains(&fname.as_str()) {
                            return Err(PyErr::runtime(format!("No filter named {}.", kiln_py::repr_str(&fname))));
                        }
                        out.push(call_filter(&fname, it, &args[1..], kwargs, fe)?);
                    }
                }
                Ok(())
            })();
            Ok(Value::generator_result(match r {
                Ok(()) => Ok(out),
                Err(e) => Err((out, e)),
            }, "sync_do_map"))
        }
        "select" | "reject" | "selectattr" | "rejectattr" => {
            let mut out = Vec::new();
            let r = (|| -> PyResult<()> {
                if !value.truthy()? {
                    return Ok(());
                }
                let lookup_attr = name.ends_with("attr");
                let modfunc = name.starts_with("select");
                let mut off = 0;
                let mut parts = Vec::new();
                if lookup_attr {
                    let Some(attr) = args.first() else {
                        return Err(PyErr::filter_arg("Missing parameter for attribute name"));
                    };
                    parts = attr_parts(attr);
                    off = 1;
                }
                let test = args.get(off).map(to_str).transpose()?;
                let targs = if args.len() > off + 1 { &args[off + 1..] } else { &[][..] };
                for it in py_iter(&value)? {
                    let x = if lookup_attr { attrgetter(&it, &parts, false, None)? } else { it.clone() };
                    let r = match &test {
                        Some(t) => {
                            if !crate::compile::TESTS.contains(&t.as_str()) {
                                return Err(PyErr::runtime(format!("No test named {}.", kiln_py::repr_str(t))));
                            }
                            call_test(t, x, targs, kwargs)?
                        }
                        None => x.truthy()?,
                    };
                    if r == modfunc {
                        out.push(it);
                    }
                }
                Ok(())
            })();
            Ok(Value::generator_result(match r {
                Ok(()) => Ok(out),
                Err(e) => Err((out, e)),
            }, "select_or_reject"))
        }
        "batch" | "slice" => Err(PyErr::unsupported(format!("|{name}"))),
        "safe" => {
            bind(&sig("do_mark_safe", &["value"], 0), 1, args, kwargs)?;
            Ok(Value::string(to_str(&value)?))
        }
        "attr" => {
            let b = bind(&sig("do_attr", &["environment", "obj", "name"], 0), 2, args, kwargs)?;
            let n = to_str(&a(&b, 2).unwrap())?;
            match crate::methods::py_getattr(&value, &n) {
                Ok(v) => Ok(v),
                Err(e) if e.ty == "AttributeError" => Ok(Value::undefined_attr(value, Value::string(n))),
                Err(e) => Err(e),
            }
        }
        _ => Err(PyErr::unsupported(format!("the |{name} filter"))),
    }
}

/// Environment.call_test: tests[name](value, *args, **kwargs)
pub fn call_test(name: &str, value: Value, args: &[Value], kwargs: &[(String, Value)]) -> PyResult<bool> {
    let one = |fname: &'static str| bind(&sig(fname, &["value"], 0), 1, args, kwargs).map(|_| ());
    match name {
        "defined" => {
            one("test_defined")?;
            Ok(!value.is_undefined())
        }
        "undefined" => {
            one("test_undefined")?;
            Ok(value.is_undefined())
        }
        "none" => {
            one("test_none")?;
            Ok(matches!(value, Value::None))
        }
        "number" => {
            one("test_number")?;
            Ok(matches!(value, Value::Int(_) | Value::Bool(_) | Value::Float(_) | Value::BigInt(_)))
        }
        "string" => {
            one("test_string")?;
            Ok(matches!(value, Value::Str(_)))
        }
        "integer" => {
            one("test_integer")?;
            Ok(matches!(value, Value::Int(_) | Value::BigInt(_)))
        }
        "float" => {
            one("test_float")?;
            Ok(matches!(value, Value::Float(_)))
        }
        "boolean" => {
            one("test_boolean")?;
            Ok(matches!(value, Value::Bool(_)))
        }
        "true" => {
            one("test_true")?;
            Ok(matches!(value, Value::Bool(true)))
        }
        "false" => {
            one("test_false")?;
            Ok(matches!(value, Value::Bool(false)))
        }
        "mapping" => {
            one("test_mapping")?;
            Ok(matches!(value, Value::Dict(_)))
        }
        "sequence" => {
            one("test_sequence")?;
            Ok(matches!(
                value,
                Value::Str(_) | Value::List(_) | Value::Tuple(_) | Value::Coord(_) | Value::Dict(_) | Value::Range(..) | Value::Undefined(_)
            ))
        }
        "iterable" => {
            one("test_iterable")?;
            Ok(matches!(
                value,
                Value::Str(_)
                    | Value::List(_)
                    | Value::Tuple(_)
                    | Value::Coord(_)
                    | Value::Dict(_)
                    | Value::Range(..)
                    | Value::Undefined(_)
                    | Value::Iter(_)
                    | Value::View(..)
                    | Value::Printer(_)
                    | Value::Loop(_)
            ))
        }
        "callable" => {
            builtin_one("callable", args, kwargs)?;
            Ok(matches!(value, Value::Func(_) | Value::Macro(_) | Value::Loop(_)))
        }
        "escaped" => {
            one("test_escaped")?;
            Ok(false)
        }
        "lower" | "upper" => {
            one(if name == "lower" { "test_lower" } else { "test_upper" })?;
            let s = Value::string(to_str(&value)?);
            crate::methods::call_method(&s, if name == "lower" { "islower" } else { "isupper" }, &[], &[])?.truthy()
        }
        "odd" | "even" => {
            one(if name == "odd" { "test_odd" } else { "test_even" })?;
            let m = ops::binop(crate::ast::BinOp::Mod, &value, &Value::Int(2))?;
            Ok(py_eq(&m, &Value::Int(if name == "odd" { 1 } else { 0 })))
        }
        "divisibleby" => {
            let b = bind(&sig("test_divisibleby", &["value", "num"], 0), 1, args, kwargs)?;
            let m = ops::binop(crate::ast::BinOp::Mod, &value, b.get(1).unwrap())?;
            Ok(py_eq(&m, &Value::Int(0)))
        }
        "in" => {
            let b = bind(&sig("test_in", &["value", "seq"], 0), 1, args, kwargs)?;
            ops::contains(b.get(1).unwrap(), &value)
        }
        "filter" | "test" => {
            bind(&sig(if name == "filter" { "test_filter" } else { "test_test" }, &["env", "value"], 0), 2, args, kwargs)?;
            let s = value.as_str().unwrap_or("");
            Ok(if name == "filter" { crate::compile::FILTERS.contains(&s) } else { crate::compile::TESTS.contains(&s) })
        }
        "==" | "eq" | "equalto" | "!=" | "ne" | ">" | "gt" | "greaterthan" | "ge" | ">=" | "<" | "lt"
        | "lessthan" | "<=" | "le" => {
            if !kwargs.is_empty() {
                return Err(PyErr::type_error(format!("{}() takes no keyword arguments", op_fn(name))));
            }
            if args.len() != 1 {
                return Err(PyErr::type_error(format!(
                    "{} expected 2 arguments, got {}",
                    op_fn(name),
                    args.len() + 1
                )));
            }
            let o = &args[0];
            match name {
                "==" | "eq" | "equalto" => Ok(py_eq(&value, o)),
                "!=" | "ne" => Ok(!py_eq(&value, o)),
                ">" | "gt" | "greaterthan" => py_cmp(&value, o, Ordering::Greater, false),
                "ge" | ">=" => py_cmp(&value, o, Ordering::Greater, true),
                "<" | "lt" | "lessthan" => py_cmp(&value, o, Ordering::Less, false),
                _ => py_cmp(&value, o, Ordering::Less, true),
            }
        }
        "sameas" => {
            let b = bind(&sig("test_sameas", &["value", "other"], 0), 1, args, kwargs)?;
            let o = b.get(1).unwrap();
            Ok(match (&value, o) {
                (Value::None, Value::None) => true,
                (Value::Bool(x), Value::Bool(y)) => x == y,
                (Value::List(x), Value::List(y)) => std::rc::Rc::ptr_eq(x, y),
                (Value::Dict(x), Value::Dict(y)) => std::rc::Rc::ptr_eq(x, y),
                _ => return Err(PyErr::unsupported("is sameas on these values")),
            })
        }
        _ => Err(PyErr::unsupported(format!("the '{name}' test"))),
    }
}

fn op_fn(name: &str) -> &'static str {
    match name {
        "==" | "eq" | "equalto" => "eq",
        "!=" | "ne" => "ne",
        ">" | "gt" | "greaterthan" => "gt",
        "ge" | ">=" => "ge",
        "<" | "lt" | "lessthan" => "lt",
        _ => "le",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rounding() {
        assert_eq!(round_float(2.675, 2), 2.67);
        assert_eq!(round_float(0.125, 2), 0.12);
        assert_eq!(round_float(2.5, 0), 2.0);
        assert_eq!(round_float(1234.5, -1), 1230.0);
        assert_eq!(round_float(1235.0, -1), 1240.0);
        assert_eq!(round_float(-0.4, 0).to_bits(), (-0.0f64).to_bits());
    }

    #[test]
    fn sums() {
        let v = py_sum(vec![Value::Float(0.1); 10], Value::Int(0)).unwrap();
        assert!(matches!(v, Value::Float(f) if f == 1.0));
    }

    #[test]
    fn int_filter() {
        let mut rng = Mt::seed(0);
        let mut fe = FilterEnv { rng: &mut rng };
        let i = |s: &str, fe: &mut FilterEnv| match call_filter("int", Value::str(s), &[], &[], fe).unwrap() {
            Value::Int(i) => i,
            _ => panic!(),
        };
        assert_eq!(i(" 12 ", &mut fe), 12);
        assert_eq!(i("1_000", &mut fe), 1000);
        assert_eq!(i("1.9", &mut fe), 1);
        assert_eq!(i("abc", &mut fe), 0);
        assert_eq!(i("0x10", &mut fe), 0);
        assert_eq!(i("1e3", &mut fe), 1000);
    }
}
