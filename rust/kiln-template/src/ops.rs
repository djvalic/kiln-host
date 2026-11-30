//! Python's operators on template values (CPython 3.14: Objects/
//! longobject.c, floatobject.c, unicodeobject.c, listobject.c ...), with
//! their exceptions and texts. Jinja2's Undefined fails every operator it
//! defines (`_fail_with_undefined_error`).

use crate::ast::BinOp;
use crate::error::{PyErr, PyResult};
use crate::value::*;
use std::rc::Rc;

fn op_text(op: BinOp) -> &'static str {
    match op {
        BinOp::Add => "+",
        BinOp::Sub => "-",
        BinOp::Mul => "*",
        BinOp::Div => "/",
        BinOp::FloorDiv => "//",
        BinOp::Mod => "%",
        BinOp::Pow => "** or pow()",
    }
}

fn unsupported_operand(op: BinOp, a: &Value, b: &Value) -> PyErr {
    PyErr::type_error(format!(
        "unsupported operand type(s) for {}: '{}' and '{}'",
        op_text(op),
        a.type_name(),
        b.type_name()
    ))
}

fn overflow() -> PyErr {
    PyErr::unsupported("an int beyond 64 bits")
}

fn is_num(v: &Value) -> bool {
    matches!(v, Value::Bool(_) | Value::Int(_) | Value::Float(_))
}

fn is_int(v: &Value) -> bool {
    matches!(v, Value::Bool(_) | Value::Int(_))
}

/// CPython float_rem
pub fn float_mod(vx: f64, wx: f64) -> PyResult<f64> {
    if wx == 0.0 {
        return Err(PyErr::zero_div("division by zero"));
    }
    let mut m = vx % wx;
    if m != 0.0 {
        if (wx < 0.0) != (m < 0.0) {
            m += wx;
        }
    } else {
        m = 0.0f64.copysign(wx);
    }
    Ok(m)
}

/// CPython float_floor_div (float_divmod's quotient)
pub fn float_floordiv(vx: f64, wx: f64) -> PyResult<f64> {
    if wx == 0.0 {
        return Err(PyErr::zero_div("division by zero"));
    }
    let mut m = vx % wx;
    let mut div = (vx - m) / wx;
    if m != 0.0 {
        if (wx < 0.0) != (m < 0.0) {
            m += wx;
            div -= 1.0;
        }
    }
    let _ = m;
    if div != 0.0 {
        let mut fd = div.floor();
        if div - fd > 0.5 {
            fd += 1.0;
        }
        Ok(fd)
    } else {
        Ok(0.0f64.copysign(vx / wx))
    }
}

/// CPython float_pow
pub fn float_pow(iv: f64, iw: f64) -> PyResult<f64> {
    if iw == 0.0 {
        return Ok(1.0);
    }
    if iv.is_nan() {
        return Ok(iv);
    }
    if iw.is_nan() {
        return Ok(if iv == 1.0 { 1.0 } else { iw });
    }
    if iw.is_infinite() {
        let a = iv.abs();
        return Ok(if a == 1.0 {
            1.0
        } else if (iw > 0.0) == (a > 1.0) {
            f64::INFINITY
        } else {
            0.0
        });
    }
    if iv.is_infinite() {
        let iw_is_odd = iw % 2.0 == 1.0 || iw % 2.0 == -1.0;
        return Ok(if iw > 0.0 {
            if iw_is_odd { iv } else { iv.abs() }
        } else if iw_is_odd {
            0.0f64.copysign(iv)
        } else {
            0.0
        });
    }
    if iv == 0.0 {
        let iw_is_odd = iw % 2.0 == 1.0 || iw % 2.0 == -1.0;
        if iw < 0.0 {
            return Err(PyErr::zero_div("zero to a negative power"));
        }
        return Ok(if iw_is_odd { iv } else { 0.0 });
    }
    let mut negate_result = false;
    let mut iv = iv;
    if iv < 0.0 {
        if iw != iw.floor() {
            // a complex result
            return Err(PyErr::unsupported("a complex power"));
        }
        iv = -iv;
        let iw_is_odd = iw % 2.0 == 1.0 || iw % 2.0 == -1.0;
        negate_result = iw_is_odd;
    }
    if iv == 1.0 {
        return Ok(if negate_result { -1.0 } else { 1.0 });
    }
    let mut ix = iv.powf(iw);
    if ix.is_infinite() {
        return Err(PyErr::overflow("(34, 'Numerical result out of range')"));
    }
    if negate_result {
        ix = -ix;
    }
    Ok(ix)
}

fn int_floordiv(a: i64, b: i64) -> PyResult<i64> {
    if b == 0 {
        return Err(PyErr::zero_div("division by zero"));
    }
    let q = a.checked_div(b).ok_or_else(overflow)?;
    if (a % b != 0) && ((a < 0) != (b < 0)) { Ok(q - 1) } else { Ok(q) }
}

fn int_mod(a: i64, b: i64) -> PyResult<i64> {
    if b == 0 {
        return Err(PyErr::zero_div("division by zero"));
    }
    let m = a.checked_rem(b).unwrap_or(0);
    if m != 0 && ((m < 0) != (b < 0)) { Ok(m + b) } else { Ok(m) }
}

/// int / int: true division (exact for ints up to 2**53, as CPython)
fn int_truediv(a: i64, b: i64) -> PyResult<f64> {
    if b == 0 {
        return Err(PyErr::zero_div("division by zero"));
    }
    const M: i64 = 1 << 53;
    if a.abs() > M || b.abs() > M {
        return Err(PyErr::unsupported("true division of ints beyond 2**53"));
    }
    Ok(a as f64 / b as f64)
}

fn int_pow(a: i64, b: i64) -> PyResult<Value> {
    if b < 0 {
        if a == 0 {
            return Err(PyErr::zero_div("zero to a negative power"));
        }
        return Ok(Value::Float(float_pow(a as f64, b as f64)?));
    }
    let e = u32::try_from(b).map_err(|_| overflow())?;
    a.checked_pow(e).map(Value::Int).ok_or_else(overflow)
}

fn repeat_count(n: &Value) -> i64 {
    as_int(n).unwrap_or(0).max(0)
}

fn seq_mul(seq: &Value, n: &Value) -> PyResult<Value> {
    let k = repeat_count(n) as usize;
    Ok(match seq {
        Value::Str(s) => Value::string(s.repeat(k)),
        Value::List(l) => {
            let l = l.borrow();
            let mut out = Vec::with_capacity(l.len() * k);
            for _ in 0..k {
                out.extend(l.iter().cloned());
            }
            Value::list(out)
        }
        Value::Tuple(t) | Value::Coord(t) => {
            let mut out = Vec::with_capacity(t.len() * k);
            for _ in 0..k {
                out.extend(t.iter().cloned());
            }
            Value::tuple(out)
        }
        _ => unreachable!(),
    })
}

fn is_seq(v: &Value) -> bool {
    matches!(v, Value::Str(_) | Value::List(_) | Value::Tuple(_) | Value::Coord(_))
}

/// a <op> b
pub fn binop(op: BinOp, a: &Value, b: &Value) -> PyResult<Value> {
    use Value::*;
    // Undefined fails on both sides (__add__ and __radd__ ...)
    if let Undefined(u) = a {
        return Err(undefined_error(u));
    }
    if matches!(a, BigInt(_)) || matches!(b, BigInt(_)) {
        return Err(overflow());
    }
    // str % x: printf-style formatting
    if op == BinOp::Mod {
        if let Str(s) = a {
            return crate::pyfmt::percent_format(s, b).map(Value::string);
        }
    }
    if let Undefined(u) = b {
        // the left side returns NotImplemented, Undefined's reflected
        // operator fails
        return Err(undefined_error(u));
    }
    if is_int(a) && is_int(b) {
        let (x, y) = (as_int(a).unwrap(), as_int(b).unwrap());
        return Ok(match op {
            BinOp::Add => Int(x.checked_add(y).ok_or_else(overflow)?),
            BinOp::Sub => Int(x.checked_sub(y).ok_or_else(overflow)?),
            BinOp::Mul => Int(x.checked_mul(y).ok_or_else(overflow)?),
            BinOp::Div => Float(int_truediv(x, y)?),
            BinOp::FloorDiv => Int(int_floordiv(x, y)?),
            BinOp::Mod => Int(int_mod(x, y)?),
            BinOp::Pow => int_pow(x, y)?,
        });
    }
    if is_num(a) && is_num(b) {
        let (x, y) = (as_f64(a).unwrap(), as_f64(b).unwrap());
        return Ok(Float(match op {
            BinOp::Add => x + y,
            BinOp::Sub => x - y,
            BinOp::Mul => x * y,
            BinOp::Div => {
                if y == 0.0 {
                    return Err(PyErr::zero_div("division by zero"));
                }
                x / y
            }
            BinOp::FloorDiv => float_floordiv(x, y)?,
            BinOp::Mod => float_mod(x, y)?,
            BinOp::Pow => float_pow(x, y)?,
        }));
    }
    match op {
        BinOp::Add => match (a, b) {
            (Str(x), Str(y)) => {
                let mut s = String::with_capacity(x.len() + y.len());
                s.push_str(x);
                s.push_str(y);
                Ok(Value::string(s))
            }
            (Str(_), _) => {
                Err(PyErr::type_error(format!("can only concatenate str (not \"{}\") to str", b.type_name())))
            }
            (List(x), List(y)) => {
                let mut v = x.borrow().clone();
                v.extend(y.borrow().iter().cloned());
                Ok(Value::list(v))
            }
            (List(_), _) => {
                Err(PyErr::type_error(format!("can only concatenate list (not \"{}\") to list", b.type_name())))
            }
            (Tuple(x) | Coord(x), Tuple(y) | Coord(y)) => {
                let mut v = (**x).clone();
                v.extend(y.iter().cloned());
                Ok(Value::Tuple(Rc::new(v)))
            }
            (Tuple(_) | Coord(_), _) => {
                Err(PyErr::type_error(format!("can only concatenate tuple (not \"{}\") to tuple", b.type_name())))
            }
            _ => Err(unsupported_operand(op, a, b)),
        },
        BinOp::Mul => {
            if is_seq(a) {
                if is_int(b) {
                    return seq_mul(a, b);
                }
                return Err(PyErr::type_error(format!(
                    "can't multiply sequence by non-int of type '{}'",
                    b.type_name()
                )));
            }
            if is_seq(b) {
                if is_int(a) {
                    return seq_mul(b, a);
                }
                return Err(PyErr::type_error(format!(
                    "can't multiply sequence by non-int of type '{}'",
                    a.type_name()
                )));
            }
            Err(unsupported_operand(op, a, b))
        }
        _ => Err(unsupported_operand(op, a, b)),
    }
}

/// -x
pub fn neg(v: &Value) -> PyResult<Value> {
    match v {
        Value::Undefined(u) => Err(undefined_error(u)),
        Value::Bool(_) | Value::Int(_) => Ok(Value::Int(as_int(v).unwrap().checked_neg().ok_or_else(overflow)?)),
        Value::Float(f) => Ok(Value::Float(-f)),
        _ => Err(PyErr::type_error(format!("bad operand type for unary -: '{}'", v.type_name()))),
    }
}

/// +x
pub fn pos(v: &Value) -> PyResult<Value> {
    match v {
        Value::Undefined(u) => Err(undefined_error(u)),
        Value::Bool(_) | Value::Int(_) => Ok(Value::Int(as_int(v).unwrap())),
        Value::Float(f) => Ok(Value::Float(*f)),
        _ => Err(PyErr::type_error(format!("bad operand type for unary +: '{}'", v.type_name()))),
    }
}

pub fn dict_key_error(k: &Value) -> PyErr {
    PyErr::type_error(format!("cannot use '{}' as a dict key (unhashable type: '{}')", k.type_name(), k.type_name()))
}

/// item in container
pub fn contains(container: &Value, item: &Value) -> PyResult<bool> {
    match container {
        Value::Str(s) => match item {
            Value::Str(i) => Ok(s.contains(&**i)),
            _ => Err(PyErr::type_error(format!(
                "'in <string>' requires string as left operand, not {}",
                item.type_name()
            ))),
        },
        Value::List(l) => Ok(l.borrow().iter().any(|x| py_eq(x, item))),
        Value::Tuple(t) | Value::Coord(t) => Ok(t.iter().any(|x| py_eq(x, item))),
        Value::Dict(d) => {
            if item.check_hashable().is_err() {
                return Err(dict_key_error(item));
            }
            Ok(d.borrow().find(item).is_some())
        }
        Value::View(d, k) => {
            let d = d.borrow();
            match k {
                ViewKind::Keys => {
                    if item.check_hashable().is_err() {
                        return Err(dict_key_error(item));
                    }
                    Ok(d.find(item).is_some())
                }
                ViewKind::Values => Ok(d.entries.iter().any(|(_, v)| py_eq(v, item))),
                ViewKind::Items => Ok(match item {
                    Value::Tuple(t) if t.len() == 2 => d.get(&t[0]).is_some_and(|v| py_eq(v, &t[1])),
                    _ => false,
                }),
            }
        }
        Value::Range(..) => Ok(range_items(container).iter().any(|x| py_eq(x, item))),
        Value::Undefined(_) => Ok(false),
        Value::Printer(p) => p.contains(item),
        Value::Iter(it) => {
            let mut it = it.borrow_mut();
            while let Some(x) = it.next()? {
                if py_eq(&x, item) {
                    return Ok(true);
                }
            }
            Ok(false)
        }
        _ => Err(PyErr::type_error(format!(
            "argument of type '{}' is not a container or iterable",
            container.type_name()
        ))),
    }
}

fn index_of(i: i64, len: usize) -> Option<usize> {
    let len = len as i64;
    let j = if i < 0 { i + len } else { i };
    if j < 0 || j >= len { None } else { Some(j as usize) }
}

/// obj[key] (Python's own; environment.getitem adds the fallbacks)
pub fn getitem(obj: &Value, key: &Value) -> PyResult<Value> {
    match obj {
        Value::Undefined(u) => Err(undefined_error(u)),
        Value::List(l) => {
            let Some(i) = as_int(key) else {
                return Err(PyErr::type_error(format!(
                    "list indices must be integers or slices, not {}",
                    key.type_name()
                )));
            };
            let l = l.borrow();
            index_of(i, l.len()).map(|j| l[j].clone()).ok_or_else(|| PyErr::new("IndexError", "list index out of range"))
        }
        Value::Tuple(t) | Value::Coord(t) => {
            let Some(i) = as_int(key) else {
                return Err(PyErr::type_error(format!(
                    "tuple indices must be integers or slices, not {}",
                    key.type_name()
                )));
            };
            index_of(i, t.len()).map(|j| t[j].clone()).ok_or_else(|| PyErr::new("IndexError", "tuple index out of range"))
        }
        Value::Str(s) => {
            let Some(i) = as_int(key) else {
                return Err(PyErr::type_error(format!("string indices must be integers, not '{}'", key.type_name())));
            };
            let n = s.chars().count();
            index_of(i, n)
                .map(|j| Value::string(s.chars().nth(j).unwrap().to_string()))
                .ok_or_else(|| PyErr::new("IndexError", "string index out of range"))
        }
        Value::Dict(d) => {
            if key.check_hashable().is_err() {
                return Err(dict_key_error(key));
            }
            d.borrow().get(key).cloned().ok_or_else(|| PyErr::new("KeyError", repr(key).unwrap_or_default()))
        }
        Value::Range(..) => {
            let Some(i) = as_int(key) else {
                return Err(PyErr::type_error(format!(
                    "range indices must be integers or slices, not {}",
                    key.type_name()
                )));
            };
            let items = range_items(obj);
            index_of(i, items.len())
                .map(|j| items[j].clone())
                .ok_or_else(|| PyErr::new("IndexError", "range object index out of range"))
        }
        Value::Printer(p) => p.getitem(key),
        _ => Err(PyErr::type_error(format!("'{}' object is not subscriptable", obj.type_name()))),
    }
}

fn slice_index(v: &Option<Value>) -> PyResult<Option<i64>> {
    match v {
        None | Some(Value::None) => Ok(None),
        Some(x) => match as_int(x) {
            Some(i) => Ok(Some(i)),
            None => Err(PyErr::type_error("slice indices must be integers or None or have an __index__ method")),
        },
    }
}

/// PySlice_GetIndicesEx: the indices a slice picks from a sequence of len
fn slice_indices(len: i64, start: Option<i64>, stop: Option<i64>, step: i64) -> Vec<usize> {
    let (lower, upper) = if step < 0 { (-1, len - 1) } else { (0, len) };
    let adj = |v: Option<i64>, default: i64| -> i64 {
        match v {
            None => default,
            Some(mut x) => {
                if x < 0 {
                    x += len;
                    if x < lower { lower } else { x }
                } else if x > upper {
                    upper
                } else {
                    x
                }
            }
        }
    };
    let start = adj(start, if step < 0 { upper } else { lower });
    let stop = adj(stop, if step < 0 { lower } else { upper });
    let mut out = Vec::new();
    let mut i = start;
    if step > 0 {
        while i < stop {
            out.push(i as usize);
            i += step;
        }
    } else {
        while i > stop {
            out.push(i as usize);
            i += step;
        }
    }
    out
}

/// obj[start:stop:step]
pub fn getslice(obj: &Value, start: Option<Value>, stop: Option<Value>, step: Option<Value>) -> PyResult<Value> {
    if let Value::Undefined(u) = obj {
        return Err(undefined_error(u));
    }
    let seq: Vec<Value> = match obj {
        Value::List(l) => l.borrow().clone(),
        Value::Tuple(t) | Value::Coord(t) => (**t).clone(),
        Value::Str(s) => s.chars().map(|c| Value::string(c.to_string())).collect(),
        Value::Range(..) => return Err(PyErr::unsupported("range slices")),
        Value::Dict(_) => {
            return Err(PyErr::type_error("cannot use 'slice' as a dict key (unhashable type: 'slice')"));
        }
        _ => return Err(PyErr::type_error(format!("'{}' object is not subscriptable", obj.type_name()))),
    };
    let st = slice_index(&step)?.unwrap_or(1);
    if st == 0 {
        return Err(PyErr::value_error("slice step cannot be zero"));
    }
    let idx = slice_indices(seq.len() as i64, slice_index(&start)?, slice_index(&stop)?, st);
    Ok(match obj {
        Value::List(_) => Value::list(idx.iter().map(|&i| seq[i].clone()).collect()),
        Value::Tuple(_) | Value::Coord(_) => Value::tuple(idx.iter().map(|&i| seq[i].clone()).collect()),
        Value::Str(_) => {
            let mut s = String::new();
            for i in idx {
                if let Value::Str(c) = &seq[i] {
                    s.push_str(c);
                }
            }
            Value::string(s)
        }
        _ => unreachable!(),
    })
}
