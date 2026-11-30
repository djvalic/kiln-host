//! jinja2/idtracking.py and the scoping part of compiler.py: every name
//! gets the identifier the generated Python would use (`l_<level>_<name>`,
//! here a slot number), every frame its entry instructions (resolve from
//! the context, alias an outer identifier, or missing), so that a name
//! means in Rust what it means in Jinja2's compiled code:
//! `{% for %}{x}{% endfor %}{% set x = 5 %}` prints '' in the loop.
//! Also the compiler's TemplateAssertionErrors: unknown filters and tests
//! (outside if/conditional expressions), assignments to `loop`.

use crate::ast::*;
use crate::error::{PyErr, SyntaxError};
use crate::fold;
use std::collections::HashMap;
use std::rc::Rc;

#[derive(Clone, Debug)]
enum Load {
    Param,
    Resolve(String),
    Alias(u32),
    Undefined,
}

/// idtracking.Symbols
#[derive(Clone, Debug)]
struct Symbols {
    parent: Option<usize>,
    level: u32,
    refs: Vec<(String, u32)>,
    loads: Vec<(u32, Load)>,
    stores: Vec<String>,
}

pub const FILTERS: &[&str] = &[
    "abs", "attr", "batch", "capitalize", "center", "count", "d", "default", "dictsort", "e", "escape",
    "filesizeformat", "first", "float", "forceescape", "format", "groupby", "indent", "int", "join", "last",
    "length", "list", "lower", "items", "map", "min", "max", "pprint", "random", "reject", "rejectattr",
    "replace", "reverse", "round", "safe", "select", "selectattr", "slice", "sort", "string", "striptags",
    "sum", "title", "trim", "truncate", "unique", "upper", "urlencode", "urlize", "wordcount", "wordwrap",
    "xmlattr", "tojson",
];

pub const TESTS: &[&str] = &[
    "odd", "even", "divisibleby", "defined", "undefined", "filter", "test", "none", "boolean", "false",
    "true", "integer", "float", "lower", "upper", "string", "mapping", "number", "sequence", "iterable",
    "callable", "sameas", "escaped", "in", "==", "eq", "equalto", "!=", "ne", ">", "gt", "greaterthan",
    "ge", ">=", "<", "lt", "lessthan", "<=", "le",
];

struct Compiler {
    syms: Vec<Symbols>,
    idents: HashMap<(u32, String), u32>,
    slot_level: Vec<u32>,
}

/// A load failure: a TemplateSyntaxError (TemplateAssertionError), or
/// an exception the optimizer let through
#[derive(Debug)]
pub enum CompileError {
    Syntax(SyntaxError),
    Py(PyErr),
}

impl From<SyntaxError> for CompileError {
    fn from(e: SyntaxError) -> CompileError {
        CompileError::Syntax(e)
    }
}

type CResult<T> = Result<T, CompileError>;

/// The nodes whose code generator runs the optimizer first
/// (@optimizeconst in compiler.py)
fn optimizeconst(e: &Expr) -> bool {
    matches!(
        e.kind,
        ExprKind::Bin(..)
            | ExprKind::And(..)
            | ExprKind::Or(..)
            | ExprKind::Not(_)
            | ExprKind::Neg(_)
            | ExprKind::Pos(_)
            | ExprKind::Concat(_)
            | ExprKind::Compare(..)
            | ExprKind::Getattr(..)
            | ExprKind::Getitem(..)
            | ExprKind::Filter { .. }
            | ExprKind::Test { .. }
            | ExprKind::CondExpr { .. }
            | ExprKind::Call(..)
    )
}

/// Optimizer.visit: the children first, then the node folded to a
/// constant when it can be (and the value has a safe repr)
fn optimize(e: &mut Expr) -> Result<(), PyErr> {
    let mut err = None;
    for_each_child_mut(e, &mut |c| {
        if err.is_none() {
            if let Err(x) = optimize(c) {
                err = Some(x);
            }
        }
    });
    if let Some(x) = err {
        return Err(x);
    }
    if let Some(v) = fold::as_const(e)? {
        if fold::has_safe_repr(&v) {
            e.kind = ExprKind::Const(v);
        }
    }
    Ok(())
}

fn for_each_child_mut(e: &mut Expr, f: &mut dyn FnMut(&mut Expr)) {
    match &mut e.kind {
        ExprKind::Tuple(items, _) | ExprKind::List(items) | ExprKind::Concat(items) => items.iter_mut().for_each(f),
        ExprKind::Dict(pairs) => {
            for (k, v) in pairs {
                f(k);
                f(v);
            }
        }
        ExprKind::Bin(_, a, b) | ExprKind::And(a, b) | ExprKind::Or(a, b) | ExprKind::Getitem(a, b) => {
            f(a);
            f(b);
        }
        ExprKind::Not(a) | ExprKind::Neg(a) | ExprKind::Pos(a) | ExprKind::Getattr(a, _) => f(a),
        ExprKind::Compare(a, ops) => {
            f(a);
            ops.iter_mut().for_each(|(_, o)| f(o));
        }
        ExprKind::CondExpr { test, expr1, expr2 } => {
            f(test);
            f(expr1);
            if let Some(x) = expr2 {
                f(x);
            }
        }
        ExprKind::Slice(a, b, c) => [a, b, c].into_iter().flatten().for_each(|x| f(x)),
        ExprKind::Call(node, call) => {
            f(node);
            call_children_mut(call, f);
        }
        ExprKind::Filter { node, call, .. } => {
            if let Some(n) = node {
                f(n);
            }
            call_children_mut(call, f);
        }
        ExprKind::Test { node, call, .. } => {
            f(node);
            call_children_mut(call, f);
        }
        _ => {}
    }
}

fn call_children_mut(call: &mut Call, f: &mut dyn FnMut(&mut Expr)) {
    call.args.iter_mut().for_each(&mut *f);
    call.kwargs.iter_mut().for_each(|(_, v)| f(v));
    if let Some(d) = &mut call.dyn_args {
        f(d);
    }
    if let Some(d) = &mut call.dyn_kwargs {
        f(d);
    }
}

#[derive(Clone, Copy)]
struct Frame {
    sym: usize,
    soft: bool,
}

impl Compiler {
    fn new_symbols(&mut self, parent: Option<usize>) -> usize {
        let level = parent.map_or(0, |p| self.syms[p].level + 1);
        self.syms.push(Symbols { parent, level, refs: Vec::new(), loads: Vec::new(), stores: Vec::new() });
        self.syms.len() - 1
    }
    fn copy_symbols(&mut self, s: usize) -> usize {
        let c = self.syms[s].clone();
        self.syms.push(c);
        self.syms.len() - 1
    }
    fn ident(&mut self, level: u32, name: &str) -> u32 {
        if let Some(&i) = self.idents.get(&(level, name.to_string())) {
            return i;
        }
        let i = self.slot_level.len() as u32;
        self.slot_level.push(level);
        self.idents.insert((level, name.to_string()), i);
        i
    }
    // Symbols._define_ref
    fn define_ref(&mut self, s: usize, name: &str, load: Option<Load>) -> u32 {
        let level = self.syms[s].level;
        let ident = self.ident(level, name);
        let sy = &mut self.syms[s];
        if let Some(e) = sy.refs.iter_mut().find(|(n, _)| n == name) {
            e.1 = ident;
        } else {
            sy.refs.push((name.to_string(), ident));
        }
        if let Some(l) = load {
            if let Some(e) = sy.loads.iter_mut().find(|(t, _)| *t == ident) {
                e.1 = l;
            } else {
                sy.loads.push((ident, l));
            }
        }
        ident
    }
    fn find_ref(&self, s: usize, name: &str) -> Option<u32> {
        let sy = &self.syms[s];
        if let Some((_, i)) = sy.refs.iter().find(|(n, _)| n == name) {
            return Some(*i);
        }
        sy.parent.and_then(|p| self.find_ref(p, name))
    }
    #[allow(dead_code)]
    fn find_load(&self, s: usize, target: u32) -> Option<Load> {
        let sy = &self.syms[s];
        if let Some((_, l)) = sy.loads.iter().find(|(t, _)| *t == target) {
            return Some(l.clone());
        }
        sy.parent.and_then(|p| self.find_load(p, target))
    }
    fn add_store(&mut self, s: usize, name: &str) {
        if !self.syms[s].stores.iter().any(|n| n == name) {
            self.syms[s].stores.push(name.to_string());
        }
    }
    // Symbols.store
    fn store(&mut self, s: usize, name: &str) {
        self.add_store(s, name);
        if self.syms[s].refs.iter().any(|(n, _)| n == name) {
            return;
        }
        if let Some(p) = self.syms[s].parent {
            if let Some(outer) = self.find_ref(p, name) {
                self.define_ref(s, name, Some(Load::Alias(outer)));
                return;
            }
        }
        self.define_ref(s, name, Some(Load::Undefined));
    }
    fn declare_parameter(&mut self, s: usize, name: &str) -> u32 {
        self.add_store(s, name);
        self.define_ref(s, name, Some(Load::Param))
    }
    fn load(&mut self, s: usize, name: &str) {
        if self.find_ref(s, name).is_none() {
            self.define_ref(s, name, Some(Load::Resolve(name.to_string())));
        }
    }
    // Symbols.branch_update
    fn branch_update(&mut self, s: usize, branches: &[usize]) {
        let mut stores: Vec<String> = Vec::new();
        for &b in branches {
            for n in &self.syms[b].stores {
                if !stores.contains(n) {
                    stores.push(n.clone());
                }
            }
        }
        stores.retain(|n| !self.syms[s].stores.contains(n));
        for &b in branches {
            let bs = self.syms[b].clone();
            for (n, i) in bs.refs {
                let sy = &mut self.syms[s];
                if let Some(e) = sy.refs.iter_mut().find(|(m, _)| *m == n) {
                    e.1 = i;
                } else {
                    sy.refs.push((n, i));
                }
            }
            for (t, l) in bs.loads {
                let sy = &mut self.syms[s];
                if let Some(e) = sy.loads.iter_mut().find(|(u, _)| *u == t) {
                    e.1 = l;
                } else {
                    sy.loads.push((t, l));
                }
            }
            for n in bs.stores {
                self.add_store(s, &n);
            }
        }
        // a name stored in only some branches: its value before the if
        for name in stores {
            let target = self.find_ref(s, &name).expect("should not happen");
            if let Some(p) = self.syms[s].parent {
                if let Some(outer) = self.find_ref(p, &name) {
                    self.set_load(s, target, Load::Alias(outer));
                    continue;
                }
            }
            self.set_load(s, target, Load::Resolve(name));
        }
    }
    fn set_load(&mut self, s: usize, target: u32, l: Load) {
        let sy = &mut self.syms[s];
        if let Some(e) = sy.loads.iter_mut().find(|(u, _)| *u == target) {
            e.1 = l;
        } else {
            sy.loads.push((target, l));
        }
    }

    // ---- FrameSymbolVisitor ----------------------------------------------

    fn sym_expr(&mut self, s: usize, e: &Expr, store_as_param: bool) {
        match &e.kind {
            ExprKind::Name { name, ctx, .. } => {
                if store_as_param || *ctx == Ctx::Param {
                    self.declare_parameter(s, name);
                } else if *ctx == Ctx::Store {
                    self.store(s, name);
                } else {
                    self.load(s, name);
                }
            }
            ExprKind::NSRef { name, .. } => self.load(s, name),
            ExprKind::Tuple(items, _) => {
                for i in items {
                    self.sym_expr(s, i, store_as_param);
                }
            }
            _ => self.for_each_child(e, &mut |c, ch| c.sym_expr(s, ch, false)),
        }
    }

    /// generic_visit order of an expression's children (nodes.py fields)
    fn for_each_child(&mut self, e: &Expr, f: &mut dyn FnMut(&mut Compiler, &Expr)) {
        match &e.kind {
            ExprKind::Name { .. } | ExprKind::NSRef { .. } | ExprKind::Const(_) | ExprKind::TemplateData(_) | ExprKind::NameError(_) => {}
            ExprKind::Tuple(items, _) | ExprKind::List(items) | ExprKind::Concat(items) => {
                for i in items {
                    f(self, i);
                }
            }
            ExprKind::Dict(pairs) => {
                for (k, v) in pairs {
                    f(self, k);
                    f(self, v);
                }
            }
            ExprKind::Bin(_, a, b) | ExprKind::And(a, b) | ExprKind::Or(a, b) => {
                f(self, a);
                f(self, b);
            }
            ExprKind::Not(a) | ExprKind::Neg(a) | ExprKind::Pos(a) => f(self, a),
            ExprKind::Compare(a, ops) => {
                f(self, a);
                for (_, o) in ops {
                    f(self, o);
                }
            }
            ExprKind::CondExpr { test, expr1, expr2 } => {
                f(self, test);
                f(self, expr1);
                if let Some(x) = expr2 {
                    f(self, x);
                }
            }
            ExprKind::Getattr(a, _) => f(self, a),
            ExprKind::Getitem(a, b) => {
                f(self, a);
                f(self, b);
            }
            ExprKind::Slice(a, b, c) => {
                for x in [a, b, c].into_iter().flatten() {
                    f(self, x);
                }
            }
            ExprKind::Call(node, call) => {
                f(self, node);
                Self::call_children(self, call, f);
            }
            ExprKind::Filter { node, call, .. } => {
                if let Some(n) = node {
                    f(self, n);
                }
                Self::call_children(self, call, f);
            }
            ExprKind::Test { node, call, .. } => {
                f(self, node);
                Self::call_children(self, call, f);
            }
        }
    }
    fn call_children(c: &mut Compiler, call: &Call, f: &mut dyn FnMut(&mut Compiler, &Expr)) {
        for a in &call.args {
            f(c, a);
        }
        for (_, v) in &call.kwargs {
            f(c, v);
        }
        if let Some(d) = &call.dyn_args {
            f(c, d);
        }
        if let Some(d) = &call.dyn_kwargs {
            f(c, d);
        }
    }

    fn sym_node(&mut self, s: &mut usize, n: &Node) {
        match n {
            Node::Output(items) => {
                for i in items {
                    self.sym_expr(*s, i, false);
                }
            }
            Node::If { test, body, elif, else_ } => {
                self.sym_expr(*s, test, false);
                let original = *s;
                let inner = |c: &mut Compiler, nodes: &mut dyn Iterator<Item = &Node>| -> usize {
                    let mut rv = c.copy_symbols(original);
                    for sub in nodes {
                        c.sym_node(&mut rv, sub);
                    }
                    rv
                };
                let b = inner(self, &mut body.iter());
                // node.elif_ is a list of If nodes: their tests and bodies
                let mut elif_nodes: Vec<Node> = Vec::new();
                for (t, bd) in elif {
                    elif_nodes.push(Node::If { test: t.clone(), body: bd.clone(), elif: Vec::new(), else_: Vec::new() });
                }
                let e1 = inner(self, &mut elif_nodes.iter());
                let e2 = inner(self, &mut else_.iter());
                self.branch_update(original, &[b, e1, e2]);
            }
            Node::Macro(m) => self.store(*s, &m.name),
            Node::Assign { target, value, .. } => {
                self.sym_expr(*s, value, false);
                self.sym_expr(*s, target, false);
            }
            Node::For(f) => self.sym_expr(*s, &f.iter, false),
            Node::FilterBlock { filter, .. } => self.sym_expr(*s, filter, false),
            Node::With { values, .. } => {
                for v in values {
                    self.sym_expr(*s, v, false);
                }
            }
            Node::AssignBlock { target, .. } => self.sym_expr(*s, target, false),
            Node::Scope(_) | Node::Unsupported(..) => {}
        }
    }

    // ---- frames ------------------------------------------------------------

    fn frame_info(&self, s: usize) -> FrameInfo {
        let mut fi = FrameInfo::default();
        for (t, l) in &self.syms[s].loads {
            match l {
                Load::Param => {}
                Load::Resolve(n) => fi.resolve.push((*t, n.clone())),
                Load::Alias(o) => fi.alias.push((*t, *o)),
                Load::Undefined => fi.undef.push(*t),
            }
            fi.all.push(*t);
        }
        fi
    }

    fn inner(&mut self, f: Frame) -> usize {
        self.new_symbols(Some(f.sym))
    }

    // ---- the code generator's walk ------------------------------------------

    fn ref_of(&self, f: Frame, name: &str) -> u32 {
        self.find_ref(f.sym, name).expect("Tried to resolve a name to a reference that was unknown to the frame")
    }

    fn expr(&mut self, e: &mut Expr, f: Frame) -> CResult<()> {
        if optimizeconst(e) {
            optimize(e).map_err(CompileError::Py)?;
        }
        match &mut e.kind {
            ExprKind::Name { name, slot, .. } => *slot = self.ref_of(f, name),
            ExprKind::NSRef { name, slot, .. } => *slot = self.ref_of(f, name),
            ExprKind::Const(v) => {
                // visit_Const writes str(float) / repr(value) as Python
                if let Some(n) = fold::nonfinite_name(v) {
                    e.kind = ExprKind::NameError(n.to_string());
                }
            }
            ExprKind::TemplateData(_) | ExprKind::NameError(_) => {}
            ExprKind::Tuple(items, _) | ExprKind::List(items) | ExprKind::Concat(items) => {
                for i in items {
                    self.expr(i, f)?;
                }
            }
            ExprKind::Dict(pairs) => {
                for (k, v) in pairs {
                    self.expr(k, f)?;
                    self.expr(v, f)?;
                }
            }
            ExprKind::Bin(_, a, b) | ExprKind::And(a, b) | ExprKind::Or(a, b) => {
                self.expr(a, f)?;
                self.expr(b, f)?;
            }
            ExprKind::Not(a) | ExprKind::Neg(a) | ExprKind::Pos(a) => self.expr(a, f)?,
            ExprKind::Compare(a, ops) => {
                self.expr(a, f)?;
                for (_, o) in ops {
                    self.expr(o, f)?;
                }
            }
            ExprKind::CondExpr { test, expr1, expr2 } => {
                let soft = Frame { sym: f.sym, soft: true };
                self.expr(expr1, soft)?;
                self.expr(test, soft)?;
                if let Some(x) = expr2 {
                    self.expr(x, soft)?;
                }
            }
            ExprKind::Getattr(a, _) => self.expr(a, f)?,
            ExprKind::Getitem(a, b) => {
                self.expr(a, f)?;
                self.expr(b, f)?;
            }
            ExprKind::Slice(a, b, c) => {
                for x in [a, b, c].into_iter().flatten() {
                    self.expr(x, f)?;
                }
            }
            ExprKind::Call(node, call) => {
                self.expr(node, f)?;
                self.call(call, f)?;
            }
            ExprKind::Filter { node, name, call } => {
                if !f.soft && !FILTERS.contains(&name.as_str()) {
                    return Err(SyntaxError { lineno: e.lineno, message: format!("No filter named {}.", kiln_py::repr_str(name)) }.into());
                }
                if let Some(n) = node {
                    self.expr(n, f)?;
                }
                self.call(call, f)?;
            }
            ExprKind::Test { node, name, call } => {
                if !f.soft && !TESTS.contains(&name.as_str()) {
                    return Err(SyntaxError { lineno: e.lineno, message: format!("No test named {}.", kiln_py::repr_str(name)) }.into());
                }
                self.expr(node, f)?;
                self.call(call, f)?;
            }
        }
        Ok(())
    }

    fn call(&mut self, call: &mut Call, f: Frame) -> CResult<()> {
        // signature(): args, then kwargs, *args, **kwargs (kwargs after
        // *args only with a Python keyword as a key)
        for a in &mut call.args {
            self.expr(a, f)?;
        }
        let workaround = call.kwargs.iter().any(|(k, _)| is_python_keyword(k));
        if !workaround {
            for (_, v) in &mut call.kwargs {
                self.expr(v, f)?;
            }
        }
        if let Some(d) = &mut call.dyn_args {
            self.expr(d, f)?;
        }
        if workaround {
            for (_, v) in &mut call.kwargs {
                self.expr(v, f)?;
            }
        }
        if let Some(d) = &mut call.dyn_kwargs {
            self.expr(d, f)?;
        }
        Ok(())
    }

    fn body(&mut self, nodes: &mut [Node], f: Frame) -> CResult<()> {
        for n in nodes {
            self.node(n, f)?;
        }
        Ok(())
    }

    fn node(&mut self, n: &mut Node, f: Frame) -> CResult<()> {
        match n {
            Node::Output(items) => {
                for i in items {
                    if matches!(i.kind, ExprKind::TemplateData(_)) {
                        continue;
                    }
                    // _output_child_to_const: str() of a constant child at
                    // compile time (any exception: evaluated at runtime)
                    if let Ok(Some(v)) = fold::as_const(i) {
                        if let Ok(s) = crate::value::to_str(&v) {
                            i.kind = ExprKind::TemplateData(s);
                            continue;
                        }
                    }
                    self.expr(i, f)?;
                }
            }
            Node::If { test, body, elif, else_ } => {
                let soft = Frame { sym: f.sym, soft: true };
                self.expr(test, soft)?;
                self.body(body, soft)?;
                for (t, b) in elif {
                    self.expr(t, soft)?;
                    self.body(b, soft)?;
                }
                self.body(else_, soft)?;
            }
            Node::For(fr) => self.for_node(fr, f)?,
            Node::Assign { target, value, toplevel } => {
                *toplevel = self.syms[f.sym].parent.is_none();
                self.expr(target, f)?;
                self.expr(value, f)?;
            }
            Node::AssignBlock { target, filter, body, frame } => {
                let bs = self.inner(f);
                let bf = Frame { sym: bs, soft: false };
                // RootVisitor.visit_AssignBlock: the body only
                let mut cur = bs;
                for b in body.iter() {
                    self.sym_node(&mut cur, b);
                }
                *frame = self.frame_info(bs);
                self.body(body, bf)?;
                self.expr(target, f)?;
                if let Some(x) = filter {
                    self.expr(x, bf)?;
                }
            }
            Node::Macro(m) => {
                let m = Rc::get_mut(m).expect("macro node shared at compile time");
                self.macro_node(m, f)?;
            }
            Node::With { targets, values, body, frame } => {
                let ws = self.inner(f);
                let wf = Frame { sym: ws, soft: false };
                let mut cur = ws;
                for t in targets.iter() {
                    self.sym_expr(cur, t, false);
                }
                for b in body.iter() {
                    self.sym_node(&mut cur, b);
                }
                *frame = self.frame_info(ws);
                for (t, v) in targets.iter_mut().zip(values.iter_mut()) {
                    self.expr(t, wf)?;
                    self.expr(v, f)?;
                }
                self.body(body, wf)?;
            }
            Node::FilterBlock { filter, body, frame } => {
                let fs = self.inner(f);
                let ff = Frame { sym: fs, soft: false };
                // _simple_visit: the fields (body, filter)
                let mut cur = fs;
                for b in body.iter() {
                    self.sym_node(&mut cur, b);
                }
                self.sym_expr(cur, filter, false);
                *frame = self.frame_info(fs);
                self.body(body, ff)?;
                self.expr(filter, ff)?;
            }
            Node::Scope(body) => self.body(body, f)?,
            Node::Unsupported(..) => {}
        }
        Ok(())
    }

    fn for_node(&mut self, fr: &mut For, f: Frame) -> CResult<()> {
        let ls = self.inner(f);
        let ts = self.inner(f);
        let es = self.inner(f);
        let extended = fr.recursive || find_undeclared_loop(&fr.body);
        if extended {
            fr.loop_slot = Some(self.declare_parameter(ls, "loop"));
        }
        // RootVisitor.visit_For (body)
        self.sym_expr(ls, &fr.target, true);
        let mut cur = ls;
        for b in fr.body.iter() {
            self.sym_node(&mut cur, b);
        }
        if !fr.else_.is_empty() {
            let mut cur = es;
            for b in fr.else_.iter() {
                self.sym_node(&mut cur, b);
            }
        }
        let lf = Frame { sym: ls, soft: false };
        if let Some(test) = &mut fr.test {
            self.sym_expr(ts, &fr.target, true);
            self.sym_expr(ts, test, false);
            let tf = Frame { sym: ts, soft: false };
            fr.test_frame = self.frame_info(ts);
            self.expr(&mut fr.target, lf)?;
            self.expr(test, tf)?;
        }
        // no Name in the loop may store "loop"
        let mut bad = None;
        find_loop_store_for(fr, &mut bad);
        if let Some(lineno) = bad {
            return Err(SyntaxError {
                lineno,
                message: "Can't assign to special loop variable in for-loop target".into(),
            }
            .into());
        }
        self.expr(&mut fr.target, lf)?;
        self.expr(&mut fr.iter, f)?;
        fr.frame = self.frame_info(ls);
        self.body(&mut fr.body, lf)?;
        if !fr.else_.is_empty() {
            fr.else_frame = self.frame_info(es);
            self.body(&mut fr.else_, Frame { sym: es, soft: false })?;
        }
        Ok(())
    }

    fn macro_node(&mut self, m: &mut Macro, f: Frame) -> CResult<()> {
        m.slot = self.ref_of(f, &m.name);
        m.toplevel = self.syms[f.sym].parent.is_none();
        let ms = self.inner(f);
        // RootVisitor._simple_visit: args, defaults, body
        let analyze = |c: &mut Compiler, m: &Macro| {
            let mut cur = ms;
            for a in &m.args {
                c.sym_expr(cur, a, false);
            }
            for d in &m.defaults {
                c.sym_expr(cur, d, false);
            }
            for b in &m.body {
                c.sym_node(&mut cur, b);
            }
        };
        analyze(self, m);
        let mut explicit_caller = None;
        let mut skip_special = Vec::new();
        m.arg_slots.clear();
        for (i, a) in m.args.iter().enumerate() {
            let ExprKind::Name { name, .. } = &a.kind else { unreachable!() };
            if name == "caller" {
                explicit_caller = Some(i);
            }
            if name == "kwargs" || name == "varargs" {
                skip_special.push(name.clone());
            }
            let r = self.ref_of(Frame { sym: ms, soft: false }, name);
            m.arg_slots.push(r);
        }
        let und = find_undeclared(&m.body, &["caller", "kwargs", "varargs"]);
        if und.iter().any(|n| n == "caller") {
            if let Some(i) = explicit_caller {
                let ndef = m.defaults.len();
                let nargs = m.args.len();
                if i + ndef < nargs {
                    return Err(SyntaxError {
                        lineno: m.lineno,
                        message: "When defining macros or call blocks the special \"caller\" argument must be omitted or be given a default.".into(),
                    }
                    .into());
                }
            } else {
                self.declare_parameter(ms, "caller");
            }
            m.caller = true;
        }
        if und.iter().any(|n| n == "kwargs") && !skip_special.iter().any(|n| n == "kwargs") {
            m.kwargs_slot = Some(self.declare_parameter(ms, "kwargs"));
        }
        if und.iter().any(|n| n == "varargs") && !skip_special.iter().any(|n| n == "varargs") {
            m.varargs_slot = Some(self.declare_parameter(ms, "varargs"));
        }
        analyze(self, m);
        m.level = self.syms[ms].level;
        m.frame = self.frame_info(ms);
        let mf = Frame { sym: ms, soft: false };
        for d in &mut m.defaults {
            self.expr(d, mf)?;
        }
        for a in &mut m.args {
            self.expr(a, mf)?;
        }
        self.body(&mut m.body, mf)?;
        Ok(())
    }
}

fn is_python_keyword(k: &str) -> bool {
    matches!(
        k,
        "False" | "None" | "True" | "and" | "as" | "assert" | "async" | "await" | "break" | "class" | "continue"
            | "def" | "del" | "elif" | "else" | "except" | "finally" | "for" | "from" | "global" | "if"
            | "import" | "in" | "is" | "lambda" | "nonlocal" | "not" | "or" | "pass" | "raise" | "return"
            | "try" | "while" | "with" | "yield"
    )
}

// UndeclaredNameVisitor over nodes (stops at blocks)
struct Undeclared<'a> {
    names: Vec<&'a str>,
    undeclared: Vec<String>,
}

impl<'a> Undeclared<'a> {
    fn name(&mut self, name: &str, ctx: Ctx) {
        if ctx == Ctx::Load && self.names.contains(&name) {
            if !self.undeclared.iter().any(|n| n == name) {
                self.undeclared.push(name.to_string());
            }
        } else {
            self.names.retain(|n| *n != name);
        }
    }
    fn expr(&mut self, e: &Expr) {
        match &e.kind {
            ExprKind::Name { name, ctx, .. } => self.name(name, *ctx),
            ExprKind::Tuple(items, _) | ExprKind::List(items) | ExprKind::Concat(items) => {
                items.iter().for_each(|i| self.expr(i))
            }
            ExprKind::Dict(p) => p.iter().for_each(|(k, v)| {
                self.expr(k);
                self.expr(v)
            }),
            ExprKind::Bin(_, a, b) | ExprKind::And(a, b) | ExprKind::Or(a, b) => {
                self.expr(a);
                self.expr(b)
            }
            ExprKind::Not(a) | ExprKind::Neg(a) | ExprKind::Pos(a) | ExprKind::Getattr(a, _) => self.expr(a),
            ExprKind::Compare(a, ops) => {
                self.expr(a);
                ops.iter().for_each(|(_, o)| self.expr(o))
            }
            ExprKind::CondExpr { test, expr1, expr2 } => {
                self.expr(test);
                self.expr(expr1);
                if let Some(x) = expr2 {
                    self.expr(x)
                }
            }
            ExprKind::Getitem(a, b) => {
                self.expr(a);
                self.expr(b)
            }
            ExprKind::Slice(a, b, c) => [a, b, c].into_iter().flatten().for_each(|x| self.expr(x)),
            ExprKind::Call(n, c) => {
                self.expr(n);
                self.call(c)
            }
            ExprKind::Filter { node, call, .. } => {
                if let Some(n) = node {
                    self.expr(n)
                }
                self.call(call)
            }
            ExprKind::Test { node, call, .. } => {
                self.expr(node);
                self.call(call)
            }
            _ => {}
        }
    }
    fn call(&mut self, c: &Call) {
        c.args.iter().for_each(|a| self.expr(a));
        c.kwargs.iter().for_each(|(_, v)| self.expr(v));
        if let Some(d) = &c.dyn_args {
            self.expr(d)
        }
        if let Some(d) = &c.dyn_kwargs {
            self.expr(d)
        }
    }
    fn node(&mut self, n: &Node) {
        match n {
            Node::Output(items) => items.iter().for_each(|i| self.expr(i)),
            Node::If { test, body, elif, else_ } => {
                self.expr(test);
                body.iter().for_each(|b| self.node(b));
                for (t, b) in elif {
                    self.expr(t);
                    b.iter().for_each(|x| self.node(x));
                }
                else_.iter().for_each(|b| self.node(b));
            }
            Node::For(f) => {
                self.expr(&f.target);
                self.expr(&f.iter);
                f.body.iter().for_each(|b| self.node(b));
                f.else_.iter().for_each(|b| self.node(b));
                if let Some(t) = &f.test {
                    self.expr(t)
                }
            }
            Node::Assign { target, value, .. } => {
                self.expr(target);
                self.expr(value)
            }
            Node::AssignBlock { target, filter, body, .. } => {
                self.expr(target);
                if let Some(x) = filter {
                    self.expr(x)
                }
                body.iter().for_each(|b| self.node(b));
            }
            Node::Macro(m) => {
                m.args.iter().for_each(|a| self.expr(a));
                m.defaults.iter().for_each(|d| self.expr(d));
                m.body.iter().for_each(|b| self.node(b));
            }
            Node::With { targets, values, body, .. } => {
                targets.iter().for_each(|t| self.expr(t));
                values.iter().for_each(|v| self.expr(v));
                body.iter().for_each(|b| self.node(b));
            }
            Node::FilterBlock { filter, body, .. } => {
                body.iter().for_each(|b| self.node(b));
                self.expr(filter)
            }
            Node::Scope(b) => b.iter().for_each(|x| self.node(x)),
            Node::Unsupported(..) => {}
        }
    }
}

fn find_undeclared(nodes: &[Node], names: &[&str]) -> Vec<String> {
    let mut v = Undeclared { names: names.to_vec(), undeclared: Vec::new() };
    for n in nodes {
        v.node(n);
        if v.undeclared.len() == names.len() {
            break;
        }
    }
    v.undeclared
}

fn find_undeclared_loop(body: &[Node]) -> bool {
    !find_undeclared(body, &["loop"]).is_empty()
}

// For.find_all(Name) with ctx store and name "loop"
fn find_loop_store_for(f: &For, bad: &mut Option<u32>) {
    fn expr(e: &Expr, bad: &mut Option<u32>) {
        if bad.is_some() {
            return;
        }
        match &e.kind {
            ExprKind::Name { name, ctx: Ctx::Store, .. } if name == "loop" => *bad = Some(e.lineno),
            ExprKind::Tuple(items, _) => items.iter().for_each(|i| expr(i, bad)),
            _ => {}
        }
    }
    fn node(n: &Node, bad: &mut Option<u32>) {
        match n {
            Node::Assign { target, .. } | Node::AssignBlock { target, .. } => expr(target, bad),
            Node::For(f) => find_loop_store_for(f, bad),
            Node::If { body, elif, else_, .. } => {
                body.iter().for_each(|b| node(b, bad));
                elif.iter().for_each(|(_, b)| b.iter().for_each(|x| node(x, bad)));
                else_.iter().for_each(|b| node(b, bad));
            }
            Node::Macro(m) => m.body.iter().for_each(|b| node(b, bad)),
            Node::With { body, .. } | Node::FilterBlock { body, .. } | Node::Scope(body) => {
                body.iter().for_each(|b| node(b, bad))
            }
            _ => {}
        }
    }
    expr(&f.target, bad);
    f.body.iter().for_each(|b| node(b, bad));
    f.else_.iter().for_each(|b| node(b, bad));
}

/// The root frame and every name's slot (compiler.py visit_Template)
pub fn compile(mut body: Vec<Node>) -> CResult<Template> {
    let mut c = Compiler { syms: Vec::new(), idents: HashMap::new(), slot_level: Vec::new() };
    let root = c.new_symbols(None);
    let mut cur = root;
    for n in body.iter() {
        c.sym_node(&mut cur, n);
    }
    let frame = c.frame_info(root);
    c.body(&mut body, Frame { sym: root, soft: false })?;
    Ok(Template { body, frame, nslots: c.slot_level.len() as u32, slot_level: c.slot_level })
}
