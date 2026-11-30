//! jinja2/nodes.py: the nodes the parser makes. Names get their slot
//! (the compiler's `l_<level>_<name>` identifier) in compile.rs.

use crate::value::Value;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ctx {
    Load,
    Store,
    Param,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BinOp {
    Add,
    Sub,
    Mul,
    Div,
    FloorDiv,
    Mod,
    Pow,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CmpOp {
    Eq,
    Ne,
    Lt,
    LtEq,
    Gt,
    GtEq,
    In,
    NotIn,
}

#[derive(Clone, Debug)]
pub struct Call {
    pub args: Vec<Expr>,
    pub kwargs: Vec<(String, Expr)>,
    pub dyn_args: Option<Box<Expr>>,
    pub dyn_kwargs: Option<Box<Expr>>,
}

#[derive(Clone, Debug)]
pub enum ExprKind {
    /// a name; `slot` is set by the compiler
    Name { name: String, ctx: Ctx, slot: u32 },
    /// `ns.attr` as an assignment target
    NSRef { name: String, attr: String, slot: u32 },
    Const(Value),
    TemplateData(String),
    Tuple(Vec<Expr>, Ctx),
    List(Vec<Expr>),
    Dict(Vec<(Expr, Expr)>),
    Bin(BinOp, Box<Expr>, Box<Expr>),
    And(Box<Expr>, Box<Expr>),
    Or(Box<Expr>, Box<Expr>),
    Not(Box<Expr>),
    Neg(Box<Expr>),
    Pos(Box<Expr>),
    Concat(Vec<Expr>),
    Compare(Box<Expr>, Vec<(CmpOp, Expr)>),
    CondExpr { test: Box<Expr>, expr1: Box<Expr>, expr2: Option<Box<Expr>> },
    Getattr(Box<Expr>, String),
    Getitem(Box<Expr>, Box<Expr>),
    Slice(Option<Box<Expr>>, Option<Box<Expr>>, Option<Box<Expr>>),
    Call(Box<Expr>, Call),
    /// node None: a filter block's body
    Filter { node: Option<Box<Expr>>, name: String, call: Call },
    Test { node: Box<Expr>, name: String, call: Call },
    /// a folded constant whose Python text is `inf`/`nan` (fold.rs)
    NameError(String),
}

#[derive(Clone, Debug)]
pub struct Expr {
    pub lineno: u32,
    pub kind: ExprKind,
}

impl Expr {
    pub fn new(lineno: u32, kind: ExprKind) -> Expr {
        Expr { lineno, kind }
    }
    /// nodes.py can_assign
    pub fn can_assign(&self) -> bool {
        match &self.kind {
            ExprKind::Name { name, .. } => !matches!(name.as_str(), "true" | "false" | "none" | "True" | "False" | "None"),
            ExprKind::NSRef { .. } => true,
            ExprKind::Tuple(items, _) => items.iter().all(|i| i.can_assign()),
            _ => false,
        }
    }
    /// type(node).__name__.lower() for "can't assign to ..."
    pub fn node_name(&self) -> &'static str {
        match &self.kind {
            ExprKind::Name { .. } => "name",
            ExprKind::NSRef { .. } => "nsref",
            ExprKind::Const(_) => "const",
            ExprKind::TemplateData(_) => "templatedata",
            ExprKind::Tuple(..) => "tuple",
            ExprKind::List(_) => "list",
            ExprKind::Dict(_) => "dict",
            ExprKind::Bin(op, ..) => match op {
                BinOp::Add => "add",
                BinOp::Sub => "sub",
                BinOp::Mul => "mul",
                BinOp::Div => "div",
                BinOp::FloorDiv => "floordiv",
                BinOp::Mod => "mod",
                BinOp::Pow => "pow",
            },
            ExprKind::And(..) => "and",
            ExprKind::Or(..) => "or",
            ExprKind::Not(_) => "not",
            ExprKind::Neg(_) => "neg",
            ExprKind::Pos(_) => "pos",
            ExprKind::Concat(_) => "concat",
            ExprKind::Compare(..) => "compare",
            ExprKind::CondExpr { .. } => "condexpr",
            ExprKind::Getattr(..) => "getattr",
            ExprKind::Getitem(..) => "getitem",
            ExprKind::Slice(..) => "slice",
            ExprKind::Call(..) => "call",
            ExprKind::Filter { .. } => "filter",
            ExprKind::Test { .. } => "test",
            ExprKind::NameError(_) => "name",
        }
    }
    /// set_ctx on a target (nodes.py Node.set_ctx: every Name/Tuple below)
    pub fn set_ctx(&mut self, c: Ctx) {
        match &mut self.kind {
            ExprKind::Name { ctx, .. } => *ctx = c,
            ExprKind::Tuple(items, ctx) => {
                *ctx = c;
                for i in items {
                    i.set_ctx(c);
                }
            }
            _ => {}
        }
    }
}

/// A frame's entry: what each of its identifiers is set to
/// (compiler.py enter_frame from the symbols' loads)
#[derive(Clone, Debug, Default)]
pub struct FrameInfo {
    /// slot = resolve(name) from the template context
    pub resolve: Vec<(u32, String)>,
    /// slot = other slot
    pub alias: Vec<(u32, u32)>,
    /// slot = missing
    pub undef: Vec<u32>,
    /// every identifier of the frame (leave_frame sets them to missing)
    pub all: Vec<u32>,
}

#[derive(Clone, Debug)]
pub struct For {
    pub target: Expr,
    pub iter: Expr,
    pub body: Vec<Node>,
    pub else_: Vec<Node>,
    pub test: Option<Expr>,
    pub recursive: bool,
    pub lineno: u32,
    // set by the compiler
    pub loop_slot: Option<u32>,
    pub frame: FrameInfo,
    pub else_frame: FrameInfo,
    pub test_frame: FrameInfo,
}

#[derive(Clone, Debug)]
pub struct Macro {
    pub name: String,
    pub args: Vec<Expr>,
    pub defaults: Vec<Expr>,
    pub body: Vec<Node>,
    pub lineno: u32,
    // set by the compiler
    pub slot: u32,
    pub toplevel: bool,
    pub frame: FrameInfo,
    pub arg_slots: Vec<u32>,
    pub kwargs_slot: Option<u32>,
    pub varargs_slot: Option<u32>,
    pub caller: bool,
    /// the macro function's first identifier level
    pub level: u32,
}

#[derive(Clone, Debug)]
pub enum Node {
    Output(Vec<Expr>),
    If { test: Expr, body: Vec<Node>, elif: Vec<(Expr, Vec<Node>)>, else_: Vec<Node> },
    For(Box<For>),
    Assign { target: Expr, value: Expr, toplevel: bool },
    AssignBlock { target: Expr, filter: Option<Expr>, body: Vec<Node>, frame: FrameInfo },
    Macro(std::rc::Rc<Macro>),
    With { targets: Vec<Expr>, values: Vec<Expr>, body: Vec<Node>, frame: FrameInfo },
    FilterBlock { filter: Expr, body: Vec<Node>, frame: FrameInfo },
    Scope(Vec<Node>),
    /// parsed but not run here: blocks, extends, include, import,
    /// call blocks (from_string templates have no loader)
    Unsupported(&'static str, u32),
}

#[derive(Clone, Debug)]
pub struct Template {
    pub body: Vec<Node>,
    pub frame: FrameInfo,
    /// number of identifier slots
    pub nslots: u32,
    /// level of each slot (a slot below a function's level is its
    /// enclosing function's)
    pub slot_level: Vec<u32>,
}
