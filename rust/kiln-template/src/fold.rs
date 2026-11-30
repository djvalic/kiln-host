//! jinja2/optimizer.py and the nodes' as_const: Jinja2 folds constant
//! expressions at compile time. Mostly invisible, but not always: a folded
//! float inf/nan is written into the generated Python as `inf`/`nan`,
//! which raises NameError when that code runs (`{% set x = 'inf'|float %}`
//! fails, `{'inf'|float}` prints inf); a short-circuited `false and
//! (x|nofilter)` never reaches the unknown-filter check; a dict literal
//! with an unhashable constant key fails at load.

use crate::ast::*;
use crate::error::PyErr;
use crate::filters::{call_filter, call_test, FilterEnv};
use crate::methods::{env_getattr, env_getitem};
use crate::mt::Mt;
use crate::ops;
use crate::value::*;

/// The filters and tests that take the context (never folded)
const CONTEXT_FILTERS: &[&str] = &["random", "map", "select", "reject", "selectattr", "rejectattr"];

/// as_const: Ok(None) is Impossible; Err is an exception as_const lets
/// through (the compile fails)
pub fn as_const(e: &Expr) -> Result<Option<Value>, PyErr> {
    macro_rules! c {
        ($x:expr) => {
            match as_const($x)? {
                Some(v) => v,
                None => return Ok(None),
            }
        };
    }
    Ok(Some(match &e.kind {
        ExprKind::Const(v) => v.clone(),
        ExprKind::TemplateData(s) => Value::str(s),
        ExprKind::Tuple(items, Ctx::Load) => {
            let mut v = Vec::with_capacity(items.len());
            for i in items {
                v.push(c!(i));
            }
            Value::tuple(v)
        }
        ExprKind::List(items) => {
            let mut v = Vec::with_capacity(items.len());
            for i in items {
                v.push(c!(i));
            }
            Value::list(v)
        }
        ExprKind::Dict(pairs) => {
            let mut d = Dict::new();
            for (k, v) in pairs {
                let kv = c!(k);
                let vv = c!(v);
                if kv.check_hashable().is_err() {
                    // dict(...) raises, as_const doesn't catch it
                    return Err(ops::dict_key_error(&kv));
                }
                d.set(kv, vv);
            }
            Value::dict(d)
        }
        ExprKind::Bin(op, a, b) => {
            let x = c!(a);
            let y = c!(b);
            match ops::binop(*op, &x, &y) {
                Ok(v) => v,
                Err(_) => return Ok(None),
            }
        }
        ExprKind::And(a, b) => {
            let x = c!(a);
            match x.truthy() {
                Ok(false) => x,
                Ok(true) => c!(b),
                Err(_) => return Ok(None),
            }
        }
        ExprKind::Or(a, b) => {
            let x = c!(a);
            match x.truthy() {
                Ok(true) => x,
                Ok(false) => c!(b),
                Err(_) => return Ok(None),
            }
        }
        ExprKind::Not(a) => match c!(a).truthy() {
            Ok(t) => Value::Bool(!t),
            Err(_) => return Ok(None),
        },
        ExprKind::Neg(a) => match ops::neg(&c!(a)) {
            Ok(v) => v,
            Err(_) => return Ok(None),
        },
        ExprKind::Pos(a) => match ops::pos(&c!(a)) {
            Ok(v) => v,
            Err(_) => return Ok(None),
        },
        ExprKind::Concat(items) => {
            let mut s = String::new();
            for i in items {
                let v = c!(i);
                if str_into(&mut s, &v).is_err() {
                    return Ok(None);
                }
            }
            Value::string(s)
        }
        ExprKind::Compare(first, ops_) => {
            let mut value = c!(first);
            let mut result = value.clone();
            for (op, x) in ops_ {
                let nv = c!(x);
                let r = match op {
                    CmpOp::Eq => Ok(py_eq(&value, &nv)),
                    CmpOp::Ne => Ok(!py_eq(&value, &nv)),
                    CmpOp::Lt => py_cmp(&value, &nv, std::cmp::Ordering::Less, false),
                    CmpOp::LtEq => py_cmp(&value, &nv, std::cmp::Ordering::Less, true),
                    CmpOp::Gt => py_cmp(&value, &nv, std::cmp::Ordering::Greater, false),
                    CmpOp::GtEq => py_cmp(&value, &nv, std::cmp::Ordering::Greater, true),
                    CmpOp::In => ops::contains(&nv, &value),
                    CmpOp::NotIn => ops::contains(&nv, &value).map(|b| !b),
                };
                match r {
                    Ok(true) => result = Value::Bool(true),
                    Ok(false) => return Ok(Some(Value::Bool(false))),
                    Err(_) => return Ok(None),
                }
                value = nv;
            }
            result
        }
        ExprKind::CondExpr { test, expr1, expr2 } => match c!(test).truthy() {
            Ok(true) => c!(expr1),
            Ok(false) => match expr2 {
                Some(x) => c!(x),
                None => return Ok(None),
            },
            Err(_) => return Ok(None),
        },
        ExprKind::Getattr(node, attr) => {
            let obj = c!(node);
            match env_getattr(&obj, attr) {
                Ok(v) => v,
                Err(_) => return Ok(None),
            }
        }
        ExprKind::Getitem(node, arg) => {
            let obj = c!(node);
            let r = if let ExprKind::Slice(a, b, cc) = &arg.kind {
                let mut parts = Vec::new();
                for x in [a, b, cc] {
                    parts.push(match x {
                        Some(x) => Some(c!(x)),
                        None => None,
                    });
                }
                let cc = parts.pop().unwrap();
                let b = parts.pop().unwrap();
                let a = parts.pop().unwrap();
                ops::getslice(&obj, a, b, cc)
            } else {
                let key = c!(arg);
                env_getitem(&obj, &key)
            };
            match r {
                Ok(v) => v,
                Err(_) => return Ok(None),
            }
        }
        ExprKind::Filter { node: Some(node), name, call } => {
            if !crate::compile::FILTERS.contains(&name.as_str()) || CONTEXT_FILTERS.contains(&name.as_str()) {
                return Ok(None);
            }
            let Some((args, kwargs)) = call_const(call)? else { return Ok(None) };
            let v = c!(node);
            let mut rng = Mt::seed(0);
            let mut fe = FilterEnv { rng: &mut rng };
            match call_filter(name, v, &args, &kwargs, &mut fe) {
                Ok(v) => v,
                Err(_) => return Ok(None),
            }
        }
        ExprKind::Test { node, name, call } => {
            if !crate::compile::TESTS.contains(&name.as_str()) {
                return Ok(None);
            }
            let Some((args, kwargs)) = call_const(call)? else { return Ok(None) };
            let v = c!(node);
            match call_test(name, v, &args, &kwargs) {
                Ok(b) => Value::Bool(b),
                Err(_) => return Ok(None),
            }
        }
        _ => return Ok(None),
    }))
}

type ConstArgs = (Vec<Value>, Vec<(String, Value)>);

// args_as_const
fn call_const(call: &Call) -> Result<Option<ConstArgs>, PyErr> {
    let mut args = Vec::new();
    for a in &call.args {
        match as_const(a)? {
            Some(v) => args.push(v),
            None => return Ok(None),
        }
    }
    let mut kwargs = Vec::new();
    for (k, v) in &call.kwargs {
        match as_const(v)? {
            Some(v) => kwargs.push((k.clone(), v)),
            None => return Ok(None),
        }
    }
    if let Some(d) = &call.dyn_args {
        match as_const(d) {
            Ok(Some(v)) => match py_iter(&v) {
                Ok(items) => args.extend(items),
                Err(_) => return Ok(None),
            },
            _ => return Ok(None),
        }
    }
    if let Some(d) = &call.dyn_kwargs {
        match as_const(d) {
            Ok(Some(Value::Dict(dd))) => {
                for (k, v) in dd.borrow().entries.iter() {
                    match k {
                        Value::Str(k) => kwargs.push((k.to_string(), v.clone())),
                        _ => return Ok(None),
                    }
                }
            }
            _ => return Ok(None),
        }
    }
    Ok(Some((args, kwargs)))
}

/// compiler.has_safe_repr
pub fn has_safe_repr(v: &Value) -> bool {
    match v {
        Value::None | Value::Bool(_) | Value::Int(_) | Value::BigInt(_) | Value::Float(_) | Value::Str(_) | Value::Range(..) => true,
        Value::Tuple(t) => t.iter().all(has_safe_repr),
        Value::List(l) => l.borrow().iter().all(has_safe_repr),
        Value::Dict(d) => d.borrow().entries.iter().all(|(k, v)| has_safe_repr(k) && has_safe_repr(v)),
        _ => false,
    }
}

/// The name a folded constant's Python text fails on: `inf` or `nan`
/// (the first one in its repr), None if every float is finite
pub fn nonfinite_name(v: &Value) -> Option<&'static str> {
    match v {
        Value::Float(f) if f.is_nan() => Some("nan"),
        Value::Float(f) if f.is_infinite() => Some("inf"),
        Value::Tuple(t) => t.iter().find_map(nonfinite_name),
        Value::List(l) => l.borrow().iter().find_map(nonfinite_name),
        Value::Dict(d) => d.borrow().entries.iter().find_map(|(k, v)| nonfinite_name(k).or_else(|| nonfinite_name(v))),
        _ => None,
    }
}
