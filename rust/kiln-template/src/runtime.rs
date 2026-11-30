//! Runs a compiled template the way Jinja2's generated Python runs: the
//! identifiers of compile.rs in per-function activations (the root, each
//! macro call, a loop's filter function), frames entered and left as
//! enter_frame/leave_frame write them, Context.call, LoopContext, Macro,
//! Namespace, the globals (range, dict, namespace, ...) and klippy's
//! action_* through a Host.

use crate::ast::*;
use crate::bind::{bind, Sig};
use crate::error::{PyErr, PyResult};
use crate::filters::{call_filter, call_test, FilterEnv};
use crate::methods::{call_method, dict_update, env_getattr, env_getitem};
use crate::mt::Mt;
use crate::ops;
use crate::value::*;
use std::cell::RefCell;
use std::rc::Rc;

/// What a template's action_* calls reach (klippy: gcode.respond_info,
/// printer.invoke_shutdown, webhooks.call_remote_method)
pub trait Host {
    /// GCodeDispatch.respond_info(msg) (msg is a str)
    fn respond_info(&mut self, msg: &str);
    /// printer.invoke_shutdown(msg)
    fn invoke_shutdown(&mut self, msg: &str);
    /// webhooks.call_remote_method(method, **kwargs) (errors are logged
    /// by klippy, never raised into the template)
    fn call_remote_method(&mut self, method: &Value, kwargs: &[(String, Value)]);
}

/// One Python function's locals (the root render function, a macro, a
/// loop filter): identifiers from `base` up are its own, lower ones its
/// enclosing function's
pub struct Act {
    slots: RefCell<Vec<Option<Value>>>,
    base: u32,
    parent: Option<Rc<Act>>,
}

/// jinja2.runtime.LoopContext over the loop's items
#[derive(Debug)]
pub struct LoopState {
    pub items: Vec<Value>,
    pub index0: i64,
    pub depth0: i64,
    pub last_changed: Option<Vec<Value>>,
}

/// jinja2.runtime.Macro
pub struct MacroObj {
    pub node: Rc<Macro>,
    pub act: Rc<Act>,
    pub name: String,
    pub arguments: Vec<String>,
    pub catch_kwargs: bool,
    pub catch_varargs: bool,
    pub caller: bool,
}

impl std::fmt::Debug for MacroObj {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "<Macro {}>", self.name)
    }
}

pub fn loop_length(l: &Rc<RefCell<LoopState>>) -> PyResult<i64> {
    Ok(l.borrow().items.len() as i64)
}

/// LoopContext attributes
pub fn loop_attr(l: &Rc<RefCell<LoopState>>, name: &str) -> PyResult<Value> {
    let s = l.borrow();
    let len = s.items.len() as i64;
    let i0 = s.index0;
    Ok(match name {
        "index0" => Value::Int(i0),
        "index" => Value::Int(i0 + 1),
        "revindex0" => Value::Int(len - (i0 + 1)),
        "revindex" => Value::Int(len - i0),
        "first" => Value::Bool(i0 == 0),
        "last" => Value::Bool(i0 + 1 >= len),
        "length" => Value::Int(len),
        "depth" => Value::Int(s.depth0 + 1),
        "depth0" => Value::Int(s.depth0),
        "previtem" => {
            if i0 == 0 {
                Value::undefined_hint("there is no previous item")
            } else {
                s.items[(i0 - 1) as usize].clone()
            }
        }
        "nextitem" => match s.items.get((i0 + 1) as usize) {
            Some(v) => v.clone(),
            None => Value::undefined_hint("there is no next item"),
        },
        "cycle" => Value::func(Func::LoopMethod(l.clone(), "cycle")),
        "changed" => Value::func(Func::LoopMethod(l.clone(), "changed")),
        _ => {
            return Err(PyErr::new("AttributeError", format!("'LoopContext' object has no attribute '{name}'")));
        }
    })
}

pub struct Interp<'a> {
    tpl: &'a Template,
    vars: &'a [(String, Value)],
    host: &'a mut dyn Host,
    rng: Mt,
    depth: u32,
}

const RESPOND_INFO: Sig = Sig {
    name: "PrinterGCodeMacro._action_respond_info",
    params: &["self", "msg"],
    ndefaults: 0,
    varargs: false,
    varkw: false,
};
const RAISE_ERROR: Sig = Sig {
    name: "PrinterGCodeMacro._action_raise_error",
    params: &["self", "msg"],
    ndefaults: 0,
    varargs: false,
    varkw: false,
};
const EMERGENCY_STOP: Sig = Sig {
    name: "PrinterGCodeMacro._action_emergency_stop",
    params: &["self", "msg"],
    ndefaults: 1,
    varargs: false,
    varkw: false,
};
const CALL_REMOTE: Sig = Sig {
    name: "PrinterGCodeMacro._action_call_remote_method",
    params: &["self", "method"],
    ndefaults: 0,
    varargs: false,
    varkw: true,
};

fn not_callable(v: &Value) -> PyErr {
    PyErr::type_error(format!("'{}' object is not callable", v.type_name()))
}

fn index_arg(v: &Value) -> PyResult<i64> {
    match v {
        Value::Int(i) => Ok(*i),
        Value::Bool(b) => Ok(*b as i64),
        _ => Err(PyErr::type_error(format!("'{}' object cannot be interpreted as an integer", v.type_name()))),
    }
}

impl<'a> Interp<'a> {
    pub fn new(tpl: &'a Template, vars: &'a [(String, Value)], host: &'a mut dyn Host, seed: u64) -> Interp<'a> {
        Interp { tpl, vars, host, rng: Mt::seed(seed), depth: 0 }
    }

    // ---- identifiers --------------------------------------------------------

    fn owner<'b>(&self, act: &'b Rc<Act>, slot: u32) -> &'b Rc<Act> {
        let level = self.tpl.slot_level[slot as usize];
        let mut a = act;
        while level < a.base {
            a = a.parent.as_ref().expect("identifier of no enclosing function");
        }
        a
    }
    fn get(&self, act: &Rc<Act>, slot: u32) -> Option<Value> {
        self.owner(act, slot).slots.borrow()[slot as usize].clone()
    }
    fn set(&self, act: &Rc<Act>, slot: u32, v: Option<Value>) {
        self.owner(act, slot).slots.borrow_mut()[slot as usize] = v;
    }

    /// Context.resolve_or_missing: the render's vars, then the globals
    fn resolve(&self, name: &str) -> Option<Value> {
        if let Some((_, v)) = self.vars.iter().find(|(k, _)| k == name) {
            return Some(v.clone());
        }
        let b = match name {
            "range" => Builtin::Range,
            "dict" => Builtin::Dict,
            "lipsum" => Builtin::Lipsum,
            "cycler" => Builtin::Cycler,
            "joiner" => Builtin::Joiner,
            "namespace" => Builtin::Namespace,
            _ => return None,
        };
        Some(Value::func(Func::Builtin(b)))
    }

    fn enter(&self, act: &Rc<Act>, f: &FrameInfo) {
        for (s, n) in &f.resolve {
            self.set(act, *s, self.resolve(n));
        }
        for (s, o) in &f.alias {
            let v = self.get(act, *o);
            self.set(act, *s, v);
        }
        for s in &f.undef {
            self.set(act, *s, None);
        }
    }
    fn leave(&self, act: &Rc<Act>, f: &FrameInfo) {
        for s in &f.all {
            self.set(act, *s, None);
        }
    }

    fn new_act(&self, base: u32, parent: Option<Rc<Act>>) -> Rc<Act> {
        Rc::new(Act { slots: RefCell::new(vec![None; self.tpl.nslots as usize]), base, parent })
    }

    // ---- rendering ----------------------------------------------------------

    /// Template.render: the root render function, concatenated
    pub fn render(&mut self) -> PyResult<String> {
        let act = self.new_act(0, None);
        self.enter(&act, &self.tpl.frame);
        let mut out = String::new();
        let tpl = self.tpl;
        self.exec(&tpl.body, &act, &mut out)?;
        Ok(out)
    }

    fn exec(&mut self, nodes: &[Node], act: &Rc<Act>, out: &mut String) -> PyResult<()> {
        for n in nodes {
            self.exec_node(n, act, out)?;
        }
        Ok(())
    }

    fn exec_node(&mut self, n: &Node, act: &Rc<Act>, out: &mut String) -> PyResult<()> {
        match n {
            Node::Output(items) => {
                for e in items {
                    if let ExprKind::TemplateData(d) = &e.kind {
                        out.push_str(d);
                    } else {
                        let v = self.eval(e, act)?;
                        str_into(out, &v)?;
                    }
                }
            }
            Node::If { test, body, elif, else_ } => {
                if self.eval(test, act)?.truthy()? {
                    return self.exec(body, act, out);
                }
                for (t, b) in elif {
                    if self.eval(t, act)?.truthy()? {
                        return self.exec(b, act, out);
                    }
                }
                self.exec(else_, act, out)?;
            }
            Node::For(f) => self.exec_for(f, act, out)?,
            Node::Assign { target, value, .. } => {
                self.check_nsrefs(target, act)?;
                let v = self.eval(value, act)?;
                self.assign(target, v, act)?;
            }
            Node::AssignBlock { target, filter, body, frame } => {
                self.enter(act, frame);
                let mut buf = String::new();
                self.exec(body, act, &mut buf)?;
                // (no namespace check here: visit_AssignBlock has none)
                let v = match filter {
                    Some(fl) => self.eval_filter(fl, Some(Value::string(buf)), act)?,
                    None => Value::string(buf),
                };
                self.assign(target, v, act)?;
                self.leave(act, frame);
            }
            Node::Macro(m) => {
                let mut arguments = Vec::new();
                for a in &m.args {
                    if let ExprKind::Name { name, .. } = &a.kind {
                        arguments.push(name.clone());
                    }
                }
                let obj = MacroObj {
                    node: m.clone(),
                    act: act.clone(),
                    name: m.name.clone(),
                    arguments,
                    catch_kwargs: m.kwargs_slot.is_some(),
                    catch_varargs: m.varargs_slot.is_some(),
                    caller: m.caller,
                };
                self.set(act, m.slot, Some(Value::Macro(Rc::new(obj))));
            }
            Node::With { targets, values, body, frame } => {
                self.enter(act, frame);
                for (t, v) in targets.iter().zip(values.iter()) {
                    let x = self.eval(v, act)?;
                    self.assign(t, x, act)?;
                }
                self.exec(body, act, out)?;
                self.leave(act, frame);
            }
            Node::FilterBlock { filter, body, frame } => {
                self.enter(act, frame);
                let mut buf = String::new();
                self.exec(body, act, &mut buf)?;
                let v = self.eval_filter(filter, Some(Value::string(buf)), act)?;
                str_into(out, &v)?;
                self.leave(act, frame);
            }
            Node::Scope(body) => self.exec(body, act, out)?,
            Node::Unsupported(what, _) => {
                return Err(PyErr::unsupported(format!("{{% {what} %}} (no template loader)")));
            }
        }
        Ok(())
    }

    /// visit_Assign's check before the value: every ns.attr target must be
    /// a Namespace
    fn check_nsrefs(&self, target: &Expr, act: &Rc<Act>) -> PyResult<()> {
        match &target.kind {
            ExprKind::NSRef { slot, .. } => {
                if !matches!(self.get(act, *slot), Some(Value::Namespace(_))) {
                    return Err(PyErr::runtime("cannot assign attribute on non-namespace object"));
                }
            }
            ExprKind::Tuple(items, _) => {
                for i in items {
                    self.check_nsrefs(i, act)?;
                }
            }
            _ => {}
        }
        Ok(())
    }

    fn unpack(v: &Value, n: usize) -> PyResult<Vec<Value>> {
        let known = matches!(v, Value::List(_) | Value::Tuple(_) | Value::Coord(_));
        let items = match py_iter(v) {
            Ok(i) => i,
            Err(_) => {
                return Err(PyErr::type_error(format!("cannot unpack non-iterable {} object", v.type_name())));
            }
        };
        if items.len() < n {
            return Err(PyErr::value_error(format!(
                "not enough values to unpack (expected {n}, got {})",
                items.len()
            )));
        }
        if items.len() > n {
            return Err(PyErr::value_error(if known {
                format!("too many values to unpack (expected {n}, got {})", items.len())
            } else {
                format!("too many values to unpack (expected {n})")
            }));
        }
        Ok(items)
    }

    fn assign(&mut self, target: &Expr, v: Value, act: &Rc<Act>) -> PyResult<()> {
        match &target.kind {
            ExprKind::Name { slot, .. } => self.set(act, *slot, Some(v)),
            ExprKind::NSRef { slot, attr, .. } => {
                // l_ns[attr] = value
                match self.get(act, *slot) {
                    Some(Value::Namespace(d)) | Some(Value::Dict(d)) => d.borrow_mut().set(Value::str(attr), v),
                    Some(o) => {
                        return Err(PyErr::type_error(format!(
                            "'{}' object does not support item assignment",
                            o.type_name()
                        )));
                    }
                    None => return Err(PyErr::unsupported("an unbound namespace")),
                }
            }
            ExprKind::Tuple(items, _) => {
                let vals = Self::unpack(&v, items.len())?;
                for (t, x) in items.iter().zip(vals) {
                    self.assign(t, x, act)?;
                }
            }
            _ => return Err(PyErr::unsupported("assignment target")),
        }
        Ok(())
    }

    fn exec_for(&mut self, f: &For, act: &Rc<Act>, out: &mut String) -> PyResult<()> {
        if f.recursive {
            return Err(PyErr::unsupported("recursive for loops"));
        }
        let iterable = self.eval(&f.iter, act)?;
        let mut items = py_iter(&iterable)?;
        if let Some(test) = &f.test {
            // the loop filter function: its own locals
            let level = self.tpl.slot_level.get(slot_of_target(&f.target) as usize).copied().unwrap_or(0);
            let mut kept = Vec::with_capacity(items.len());
            for it in items {
                let tact = self.new_act(level, Some(act.clone()));
                self.assign(&f.target, it.clone(), &tact)?;
                self.enter(&tact, &f.test_frame);
                if self.eval(test, &tact)?.truthy()? {
                    kept.push(it);
                }
            }
            items = kept;
        }
        let state = f.loop_slot.map(|_| {
            Rc::new(RefCell::new(LoopState { items: items.clone(), index0: -1, depth0: 0, last_changed: None }))
        });
        let n = items.len();
        for it in items {
            self.assign(&f.target, it, act)?;
            if let (Some(slot), Some(st)) = (f.loop_slot, &state) {
                st.borrow_mut().index0 += 1;
                self.set(act, slot, Some(Value::Loop(st.clone())));
            }
            self.enter(act, &f.frame);
            self.exec(&f.body, act, out)?;
        }
        self.leave(act, &f.frame);
        if n == 0 && !f.else_.is_empty() {
            self.enter(act, &f.else_frame);
            self.exec(&f.else_, act, out)?;
            self.leave(act, &f.else_frame);
        }
        Ok(())
    }

    // ---- expressions --------------------------------------------------------

    pub fn eval(&mut self, e: &Expr, act: &Rc<Act>) -> PyResult<Value> {
        Ok(match &e.kind {
            ExprKind::Name { name, slot, .. } => match self.get(act, *slot) {
                Some(v) => v,
                None => Value::undefined_name(name),
            },
            ExprKind::NSRef { .. } => return Err(PyErr::unsupported("a namespace reference read")),
            // a folded list/dict is a literal in the Python: new each time
            ExprKind::Const(v @ (Value::List(_) | Value::Dict(_) | Value::Tuple(_))) => deepcopy(v),
            ExprKind::Const(v) => v.clone(),
            ExprKind::NameError(n) => return Err(PyErr::new("NameError", format!("name '{n}' is not defined"))),
            ExprKind::TemplateData(d) => Value::str(d),
            ExprKind::Tuple(items, _) => {
                let mut v = Vec::with_capacity(items.len());
                for i in items {
                    v.push(self.eval(i, act)?);
                }
                Value::tuple(v)
            }
            ExprKind::List(items) => {
                let mut v = Vec::with_capacity(items.len());
                for i in items {
                    v.push(self.eval(i, act)?);
                }
                Value::list(v)
            }
            ExprKind::Dict(pairs) => {
                let mut d = Dict::new();
                for (k, v) in pairs {
                    let kv = self.eval(k, act)?;
                    let vv = self.eval(v, act)?;
                    if kv.check_hashable().is_err() {
                        return Err(ops::dict_key_error(&kv));
                    }
                    d.set(kv, vv);
                }
                Value::dict(d)
            }
            ExprKind::Bin(op, a, b) => {
                let x = self.eval(a, act)?;
                let y = self.eval(b, act)?;
                ops::binop(*op, &x, &y)?
            }
            ExprKind::And(a, b) => {
                let x = self.eval(a, act)?;
                if !x.truthy()? {
                    return Ok(x);
                }
                self.eval(b, act)?
            }
            ExprKind::Or(a, b) => {
                let x = self.eval(a, act)?;
                if x.truthy()? {
                    return Ok(x);
                }
                self.eval(b, act)?
            }
            ExprKind::Not(a) => Value::Bool(!self.eval(a, act)?.truthy()?),
            ExprKind::Neg(a) => ops::neg(&self.eval(a, act)?)?,
            ExprKind::Pos(a) => ops::pos(&self.eval(a, act)?)?,
            ExprKind::Concat(items) => {
                // str_join: "".join(map(str, seq))
                let mut vals = Vec::with_capacity(items.len());
                for i in items {
                    vals.push(self.eval(i, act)?);
                }
                let mut s = String::new();
                for v in &vals {
                    str_into(&mut s, v)?;
                }
                Value::string(s)
            }
            ExprKind::Compare(first, ops_) => {
                let mut left = self.eval(first, act)?;
                for (op, re) in ops_ {
                    let right = self.eval(re, act)?;
                    let r = match op {
                        CmpOp::Eq => py_eq(&left, &right),
                        CmpOp::Ne => !py_eq(&left, &right),
                        CmpOp::Lt => py_cmp(&left, &right, std::cmp::Ordering::Less, false)?,
                        CmpOp::LtEq => py_cmp(&left, &right, std::cmp::Ordering::Less, true)?,
                        CmpOp::Gt => py_cmp(&left, &right, std::cmp::Ordering::Greater, false)?,
                        CmpOp::GtEq => py_cmp(&left, &right, std::cmp::Ordering::Greater, true)?,
                        CmpOp::In => ops::contains(&right, &left)?,
                        CmpOp::NotIn => !ops::contains(&right, &left)?,
                    };
                    if !r {
                        return Ok(Value::Bool(false));
                    }
                    left = right;
                }
                Value::Bool(true)
            }
            ExprKind::CondExpr { test, expr1, expr2 } => {
                if self.eval(test, act)?.truthy()? {
                    self.eval(expr1, act)?
                } else {
                    match expr2 {
                        Some(x) => self.eval(x, act)?,
                        None => Value::undefined_hint(&format!(
                            "the inline if-expression on line {} evaluated to false and no else section was defined.",
                            e.lineno
                        )),
                    }
                }
            }
            ExprKind::Getattr(node, attr) => {
                let obj = self.eval(node, act)?;
                env_getattr(&obj, attr)?
            }
            ExprKind::Getitem(node, arg) => {
                let obj = self.eval(node, act)?;
                if let ExprKind::Slice(a, b, c) = &arg.kind {
                    let mut ev = |x: &Option<Box<Expr>>| -> PyResult<Option<Value>> {
                        match x {
                            Some(x) => Ok(Some(self.eval(x, act)?)),
                            None => Ok(None),
                        }
                    };
                    let (a, b, c) = (ev(a)?, ev(b)?, ev(c)?);
                    return ops::getslice(&obj, a, b, c);
                }
                let key = self.eval(arg, act)?;
                env_getitem(&obj, &key)?
            }
            ExprKind::Slice(..) => return Err(PyErr::unsupported("a slice outside []")),
            ExprKind::Call(node, call) => {
                let f = self.eval(node, act)?;
                let (args, kwargs) = self.eval_args(call, act)?;
                self.call_value(&f, &args, &kwargs)?
            }
            ExprKind::Filter { .. } => self.eval_filter(e, None, act)?,
            ExprKind::Test { node, name, call } => {
                let v = self.eval(node, act)?;
                let (args, kwargs) = self.eval_args(call, act)?;
                if !crate::compile::TESTS.contains(&name.as_str()) {
                    return Err(PyErr::runtime(format!("No test named {} found.", kiln_py::repr_str(name))));
                }
                Value::Bool(call_test(name, v, &args, &kwargs)?)
            }
        })
    }

    /// a filter; `block`: the body of a filter block / set block
    fn eval_filter(&mut self, e: &Expr, block: Option<Value>, act: &Rc<Act>) -> PyResult<Value> {
        let ExprKind::Filter { node, name, call } = &e.kind else { unreachable!() };
        let v = match (node, block) {
            (Some(n), _) => self.eval(n, act)?,
            (None, Some(b)) => b,
            (None, None) => Value::str(""),
        };
        let (args, kwargs) = self.eval_args(call, act)?;
        if !crate::compile::FILTERS.contains(&name.as_str()) {
            return Err(PyErr::runtime(format!("No filter named {} found.", kiln_py::repr_str(name))));
        }
        let mut fe = FilterEnv { rng: &mut self.rng };
        call_filter(name, v, &args, &kwargs, &mut fe)
    }

    fn eval_args(&mut self, call: &Call, act: &Rc<Act>) -> PyResult<(Vec<Value>, Vec<(String, Value)>)> {
        let mut args = Vec::with_capacity(call.args.len());
        for a in &call.args {
            args.push(self.eval(a, act)?);
        }
        let mut kwargs = Vec::with_capacity(call.kwargs.len());
        for (k, v) in &call.kwargs {
            kwargs.push((k.clone(), self.eval(v, act)?));
        }
        if let Some(d) = &call.dyn_args {
            let v = self.eval(d, act)?;
            match py_iter(&v) {
                Ok(items) => args.extend(items),
                Err(_) => {
                    return Err(PyErr::type_error(format!(
                        "Value after * must be an iterable, not {}",
                        v.type_name()
                    )));
                }
            }
        }
        if let Some(d) = &call.dyn_kwargs {
            let v = self.eval(d, act)?;
            let Value::Dict(dd) = &v else {
                return Err(PyErr::type_error(format!("argument after ** must be a mapping, not {}", v.type_name())));
            };
            for (k, x) in dd.borrow().entries.iter() {
                let Value::Str(k) = k else {
                    return Err(PyErr::type_error("keywords must be strings"));
                };
                if kwargs.iter().any(|(n, _)| n == &**k) {
                    return Err(PyErr::type_error(format!("got multiple values for keyword argument '{k}'")));
                }
                kwargs.push((k.to_string(), x.clone()));
            }
        }
        Ok((args, kwargs))
    }

    /// Context.call(obj, *args, **kwargs)
    pub fn call_value(&mut self, f: &Value, args: &[Value], kwargs: &[(String, Value)]) -> PyResult<Value> {
        match f {
            Value::Func(func) => match &**func {
                Func::Builtin(b) => self.call_builtin(*b, args, kwargs),
                Func::Method(recv, name) => call_method(recv, name, args, kwargs),
                Func::LoopMethod(l, name) => {
                    if !kwargs.is_empty() {
                        return Err(PyErr::type_error(format!(
                            "LoopContext.{name}() got an unexpected keyword argument '{}'",
                            kwargs[0].0
                        )));
                    }
                    if *name == "cycle" {
                        if args.is_empty() {
                            return Err(PyErr::type_error("no items for cycling given"));
                        }
                        let i0 = l.borrow().index0;
                        return Ok(args[(i0.rem_euclid(args.len() as i64)) as usize].clone());
                    }
                    let mut st = l.borrow_mut();
                    let changed = match &st.last_changed {
                        None => true,
                        Some(prev) => prev.len() != args.len() || !prev.iter().zip(args).all(|(a, b)| py_eq(a, b)),
                    };
                    if changed {
                        st.last_changed = Some(args.to_vec());
                    }
                    Ok(Value::Bool(changed))
                }
            },
            Value::Macro(m) => self.call_macro(m, args, kwargs),
            Value::Undefined(u) => Err(undefined_error(u)),
            Value::Loop(_) => Err(PyErr::type_error("The loop must have the 'recursive' marker to be called recursively.")),
            _ => Err(not_callable(f)),
        }
    }

    fn call_builtin(&mut self, b: Builtin, args: &[Value], kwargs: &[(String, Value)]) -> PyResult<Value> {
        match b {
            Builtin::Range => {
                if !kwargs.is_empty() {
                    return Err(PyErr::type_error("range() takes no keyword arguments"));
                }
                let (start, stop, step) = match args.len() {
                    0 => return Err(PyErr::type_error("range expected at least 1 argument, got 0")),
                    1 => (0, index_arg(&args[0])?, 1),
                    2 => (index_arg(&args[0])?, index_arg(&args[1])?, 1),
                    3 => (index_arg(&args[0])?, index_arg(&args[1])?, index_arg(&args[2])?),
                    n => return Err(PyErr::type_error(format!("range expected at most 3 arguments, got {n}"))),
                };
                if step == 0 {
                    return Err(PyErr::value_error("range() arg 3 must not be zero"));
                }
                Ok(Value::Range(start, stop, step))
            }
            Builtin::Dict => {
                let mut d = Dict::new();
                dict_update(&mut d, "dict", args, kwargs)?;
                Ok(Value::dict(d))
            }
            Builtin::Namespace => {
                let mut d = Dict::new();
                dict_update(&mut d, "dict", args, kwargs)?;
                Ok(Value::Namespace(Rc::new(RefCell::new(d))))
            }
            Builtin::Lipsum | Builtin::Cycler | Builtin::Joiner => {
                Err(PyErr::unsupported(format!("{b:?} (not used by Klipper macros)")))
            }
            Builtin::ActionRespondInfo => {
                let bd = bind(&RESPOND_INFO, 1, args, kwargs)?;
                let msg = bd.get(1).unwrap();
                // GCodeDispatch.respond_info: logging.info(msg), msg.strip()
                match msg {
                    Value::Str(s) => {
                        let s = s.clone();
                        self.host.respond_info(&s);
                    }
                    Value::Undefined(u) => return Err(undefined_error(u)),
                    m => {
                        return Err(PyErr::new(
                            "AttributeError",
                            format!("'{}' object has no attribute 'strip'", m.type_name()),
                        ));
                    }
                }
                Ok(Value::str(""))
            }
            Builtin::ActionRaiseError => {
                let bd = bind(&RAISE_ERROR, 1, args, kwargs)?;
                Err(PyErr::new("gcode.CommandError", to_str(bd.get(1).unwrap())?))
            }
            Builtin::ActionEmergencyStop => {
                let bd = bind(&EMERGENCY_STOP, 1, args, kwargs)?;
                let msg = bd.get(1).cloned().unwrap_or_else(|| Value::str("action_emergency_stop"));
                let text = crate::pyfmt::percent_format("Shutdown due to %s", &Value::tuple(vec![msg]))?;
                self.host.invoke_shutdown(&text);
                Ok(Value::str(""))
            }
            Builtin::ActionCallRemoteMethod => {
                let bd = bind(&CALL_REMOTE, 1, args, kwargs)?;
                let method = bd.get(1).unwrap().clone();
                self.host.call_remote_method(&method, &bd.extra_kw);
                Ok(Value::str(""))
            }
        }
    }

    /// Macro.__call__ and the generated macro function
    fn call_macro(&mut self, m: &Rc<MacroObj>, args: &[Value], kwargs: &[(String, Value)]) -> PyResult<Value> {
        let node = &m.node;
        let nargs = m.arguments.len();
        let mut kwargs: Vec<(String, Value)> = kwargs.to_vec();
        let mut arguments: Vec<Option<Value>> = args.iter().take(nargs).cloned().map(Some).collect();
        if arguments.len() != nargs {
            for name in &m.arguments[arguments.len()..] {
                let v = match kwargs.iter().position(|(k, _)| k == name) {
                    Some(i) => Some(kwargs.remove(i).1),
                    None => None,
                };
                arguments.push(v);
            }
        }
        if m.caller {
            return Err(PyErr::unsupported("call blocks (caller)"));
        }
        let varkw = if m.catch_kwargs {
            let mut d = Dict::new();
            for (k, v) in kwargs.drain(..) {
                d.set(Value::string(k), v);
            }
            Some(Value::dict(d))
        } else {
            if let Some((k, _)) = kwargs.first() {
                return Err(PyErr::type_error(format!(
                    "macro {} takes no keyword argument {}",
                    kiln_py::repr_str(&m.name),
                    kiln_py::repr_str(k)
                )));
            }
            None
        };
        let varargs = if m.catch_varargs {
            Some(Value::tuple(args.iter().skip(nargs).cloned().collect()))
        } else {
            if args.len() > nargs {
                return Err(PyErr::type_error(format!(
                    "macro {} takes not more than {} argument(s)",
                    kiln_py::repr_str(&m.name),
                    nargs
                )));
            }
            None
        };
        self.depth += 1;
        if self.depth > 200 {
            self.depth -= 1;
            return Err(PyErr::unsupported("macro recursion (RecursionError)"));
        }
        let mact = self.new_act(node.level, Some(m.act.clone()));
        for (s, v) in node.arg_slots.iter().zip(arguments.iter()) {
            self.set(&mact, *s, v.clone());
        }
        if let (Some(s), Some(v)) = (node.kwargs_slot, varkw) {
            self.set(&mact, s, Some(v));
        }
        if let (Some(s), Some(v)) = (node.varargs_slot, varargs) {
            self.set(&mact, s, Some(v));
        }
        self.enter(&mact, &node.frame);
        let ndef = node.defaults.len();
        let r = (|| -> PyResult<String> {
            for (i, s) in node.arg_slots.iter().enumerate() {
                if self.get(&mact, *s).is_none() {
                    let v = if i + ndef >= nargs {
                        self.eval(&node.defaults[i + ndef - nargs], &mact)?
                    } else {
                        let name = &m.arguments[i];
                        Value::Undefined(Rc::new(Undef {
                            hint: Some(format!("parameter {} was not provided", kiln_py::repr_str(name))),
                            obj: None,
                            name: Some(Value::str(name)),
                        }))
                    };
                    self.set(&mact, *s, Some(v));
                }
            }
            let mut buf = String::new();
            self.exec(&node.body, &mact, &mut buf)?;
            Ok(buf)
        })();
        self.depth -= 1;
        Ok(Value::string(r?))
    }
}

fn slot_of_target(t: &Expr) -> u32 {
    match &t.kind {
        ExprKind::Name { slot, .. } => *slot,
        ExprKind::Tuple(items, _) => items.first().map(slot_of_target).unwrap_or(0),
        _ => 0,
    }
}
