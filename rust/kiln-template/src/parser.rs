//! jinja2/parser.py (and lexer.py's TokenStream): the same grammar, the
//! same TemplateSyntaxError texts and line numbers, in the same order.

use crate::ast::*;
use crate::error::SyntaxError;
use crate::lexer::{describe_token, describe_token_expr, Lexed, Op, Tok, Token};
use crate::value::Value;
use std::collections::VecDeque;

type PResult<T> = Result<T, SyntaxError>;

/// lexer.py TokenStream over the lexed tokens; the lexer's error comes
/// when the stream reaches it
struct Stream {
    tokens: std::vec::IntoIter<Token>,
    error: Option<SyntaxError>,
    pushed: VecDeque<Token>,
    current: Token,
}

impl Stream {
    fn new(l: Lexed) -> PResult<Stream> {
        let mut s = Stream {
            tokens: l.tokens.into_iter(),
            error: l.error,
            pushed: VecDeque::new(),
            current: Token { lineno: 1, tok: Tok::Initial },
        };
        s.next()?;
        Ok(s)
    }
    /// TokenStream.__next__: the old current
    fn next(&mut self) -> PResult<Token> {
        let new = if let Some(t) = self.pushed.pop_front() {
            t
        } else if self.current.tok != Tok::Eof {
            match self.tokens.next() {
                Some(t) => t,
                None => {
                    if let Some(e) = self.error.take() {
                        return Err(e);
                    }
                    Token { lineno: self.current.lineno, tok: Tok::Eof }
                }
            }
        } else {
            self.current.clone()
        };
        Ok(std::mem::replace(&mut self.current, new))
    }
    fn look(&mut self) -> PResult<Token> {
        let old = self.next()?;
        let result = std::mem::replace(&mut self.current, old);
        self.pushed.push_back(result.clone());
        Ok(result)
    }
    fn skip(&mut self, n: usize) -> PResult<()> {
        for _ in 0..n {
            self.next()?;
        }
        Ok(())
    }
    fn alive(&self) -> bool {
        !self.pushed.is_empty() || self.current.tok != Tok::Eof
    }
    fn test(&self, expr: &str) -> bool {
        tok_test(&self.current.tok, expr)
    }
    fn ty(&self) -> &'static str {
        self.current.tok.type_name()
    }
    fn next_if(&mut self, expr: &str) -> PResult<Option<Token>> {
        if self.test(expr) { Ok(Some(self.next()?)) } else { Ok(None) }
    }
    fn skip_if(&mut self, expr: &str) -> PResult<bool> {
        Ok(self.next_if(expr)?.is_some())
    }
    fn expect(&mut self, expr: &str) -> PResult<Token> {
        if !self.test(expr) {
            let d = describe_token_expr(expr);
            if self.current.tok == Tok::Eof {
                return Err(SyntaxError {
                    lineno: self.current.lineno,
                    message: format!("unexpected end of template, expected {}.", kiln_py::repr_str(&d)),
                });
            }
            return Err(SyntaxError {
                lineno: self.current.lineno,
                message: format!(
                    "expected token {}, got {}",
                    kiln_py::repr_str(&d),
                    kiln_py::repr_str(&describe_token(&self.current.tok))
                ),
            });
        }
        self.next()
    }
}

/// Token.test: a type, or "type:value" (only string values)
fn tok_test(t: &Tok, expr: &str) -> bool {
    if t.type_name() == expr {
        return true;
    }
    if let Some((ty, val)) = expr.split_once(':') {
        if t.type_name() != ty {
            return false;
        }
        return match t {
            Tok::Name(n) | Tok::Str(n) | Tok::Data(n) => n == val,
            _ => false,
        };
    }
    false
}

const STATEMENT_KEYWORDS: [&str; 12] =
    ["for", "if", "block", "extends", "print", "macro", "include", "from", "import", "set", "with", "autoescape"];

pub struct Parser {
    stream: Stream,
    tag_stack: Vec<String>,
    end_token_stack: Vec<Vec<String>>,
}

fn fail<T>(msg: impl Into<String>, lineno: u32) -> PResult<T> {
    Err(SyntaxError { lineno, message: msg.into() })
}

fn repr(s: &str) -> String {
    kiln_py::repr_str(s)
}

impl Parser {
    pub fn new(l: Lexed) -> PResult<Parser> {
        Ok(Parser { stream: Stream::new(l)?, tag_stack: Vec::new(), end_token_stack: Vec::new() })
    }

    fn cur_lineno(&self) -> u32 {
        self.stream.current.lineno
    }

    // Parser._fail_ut_eof
    fn fail_ut_eof<T>(&self, name: Option<&str>, stack: &[Vec<String>], lineno: u32) -> PResult<T> {
        let mut expected: Vec<String> = Vec::new();
        for exprs in stack {
            for e in exprs {
                expected.push(describe_token_expr(e));
            }
        }
        let currently_looking = stack.last().map(|last| {
            last.iter().map(|e| repr(&describe_token_expr(e))).collect::<Vec<_>>().join(" or ")
        });
        let mut message = vec![match name {
            None => "Unexpected end of template.".to_string(),
            Some(n) => format!("Encountered unknown tag {}.", repr(n)),
        }];
        if let Some(cl) = currently_looking.filter(|s| !s.is_empty()) {
            if name.is_some_and(|n| expected.iter().any(|e| e == n)) {
                message.push(format!(
                    "You probably made a nesting mistake. Jinja is expecting this tag, but currently looking for {cl}."
                ));
            } else {
                message.push(format!("Jinja was looking for the following tags: {cl}."));
            }
        }
        if let Some(t) = self.tag_stack.last() {
            message.push(format!("The innermost block that needs to be closed is {}.", repr(t)));
        }
        fail(message.join(" "), lineno)
    }

    fn fail_unknown_tag<T>(&self, name: &str, lineno: u32) -> PResult<T> {
        let stack = self.end_token_stack.clone();
        self.fail_ut_eof(Some(name), &stack, lineno)
    }

    fn fail_eof<T>(&self, end_tokens: Option<&[&str]>, lineno: u32) -> PResult<T> {
        let mut stack = self.end_token_stack.clone();
        if let Some(e) = end_tokens {
            stack.push(e.iter().map(|s| s.to_string()).collect());
        }
        self.fail_ut_eof(None, &stack, lineno)
    }

    fn is_tuple_end(&self, extra: Option<&[&str]>) -> bool {
        if matches!(self.stream.ty(), "variable_end" | "block_end" | "rparen") {
            return true;
        }
        if let Some(e) = extra {
            return e.iter().any(|x| self.stream.test(x));
        }
        false
    }

    // Parser.parse_statement
    fn parse_statement(&mut self) -> PResult<Vec<Node>> {
        let token = self.stream.current.clone();
        let Tok::Name(value) = &token.tok else {
            return fail("tag name expected", token.lineno);
        };
        let value = value.clone();
        self.tag_stack.push(value.clone());
        let r = (|| -> PResult<Option<Vec<Node>>> {
            if STATEMENT_KEYWORDS.contains(&value.as_str()) {
                let n = match value.as_str() {
                    "for" => self.parse_for()?,
                    "if" => self.parse_if()?,
                    "block" => self.parse_block()?,
                    "extends" => self.parse_extends()?,
                    "print" => self.parse_print()?,
                    "macro" => self.parse_macro()?,
                    "include" => self.parse_include()?,
                    "from" => self.parse_from()?,
                    "import" => self.parse_import()?,
                    "set" => self.parse_set()?,
                    "with" => self.parse_with()?,
                    _ => self.parse_autoescape()?,
                };
                return Ok(Some(vec![n]));
            }
            if value == "call" {
                return Ok(Some(vec![self.parse_call_block()?]));
            }
            if value == "filter" {
                return Ok(Some(vec![self.parse_filter_block()?]));
            }
            Ok(None)
        })();
        match r {
            Ok(Some(n)) => {
                self.tag_stack.pop();
                Ok(n)
            }
            Ok(None) => {
                self.tag_stack.pop();
                self.fail_unknown_tag(&value, token.lineno)
            }
            Err(e) => {
                self.tag_stack.pop();
                Err(e)
            }
        }
    }

    // Parser.parse_statements
    fn parse_statements(&mut self, end_tokens: &[&str], drop_needle: bool) -> PResult<Vec<Node>> {
        self.stream.skip_if("colon")?;
        self.stream.expect("block_end")?;
        let result = self.subparse(Some(end_tokens))?;
        if self.stream.current.tok == Tok::Eof {
            return self.fail_eof(Some(end_tokens), self.cur_lineno());
        }
        if drop_needle {
            self.stream.next()?;
        }
        Ok(result)
    }

    fn parse_set(&mut self) -> PResult<Node> {
        let _lineno = self.stream.next()?.lineno;
        let target = self.parse_assign_target(true, false, None, true)?;
        if self.stream.skip_if("assign")? {
            let expr = self.parse_tuple(false, true, None, false, false)?;
            return Ok(Node::Assign { target, value: expr, toplevel: false });
        }
        let filter = self.parse_filter(None, false)?;
        let body = self.parse_statements(&["name:endset"], true)?;
        Ok(Node::AssignBlock { target, filter, body, frame: FrameInfo::default() })
    }

    fn parse_for(&mut self) -> PResult<Node> {
        let lineno = self.stream.expect("name:for")?.lineno;
        let target = self.parse_assign_target(true, false, Some(&["name:in"]), false)?;
        self.stream.expect("name:in")?;
        let iter = self.parse_tuple(false, false, Some(&["name:recursive"]), false, false)?;
        let mut test = None;
        if self.stream.skip_if("name:if")? {
            test = Some(self.parse_expression(true)?);
        }
        let recursive = self.stream.skip_if("name:recursive")?;
        let body = self.parse_statements(&["name:endfor", "name:else"], false)?;
        let else_ = if tok_test(&self.stream.next()?.tok, "name:endfor") {
            Vec::new()
        } else {
            self.parse_statements(&["name:endfor"], true)?
        };
        Ok(Node::For(Box::new(For {
            target,
            iter,
            body,
            else_,
            test,
            recursive,
            lineno,
            loop_slot: None,
            frame: FrameInfo::default(),
            else_frame: FrameInfo::default(),
            test_frame: FrameInfo::default(),
        })))
    }

    fn parse_if(&mut self) -> PResult<Node> {
        self.stream.expect("name:if")?;
        let mut tests = Vec::new();
        let mut else_ = Vec::new();
        loop {
            let test = self.parse_tuple(false, false, None, false, false)?;
            let body = self.parse_statements(&["name:elif", "name:else", "name:endif"], false)?;
            tests.push((test, body));
            let token = self.stream.next()?;
            if tok_test(&token.tok, "name:elif") {
                continue;
            } else if tok_test(&token.tok, "name:else") {
                else_ = self.parse_statements(&["name:endif"], true)?;
            }
            break;
        }
        let mut it = tests.into_iter();
        let (test, body) = it.next().unwrap();
        Ok(Node::If { test, body, elif: it.collect(), else_ })
    }

    fn parse_with(&mut self) -> PResult<Node> {
        self.stream.next()?;
        let mut targets = Vec::new();
        let mut values = Vec::new();
        while self.stream.ty() != "block_end" {
            if !targets.is_empty() {
                self.stream.expect("comma")?;
            }
            let mut target = self.parse_assign_target(true, false, None, false)?;
            target.set_ctx(Ctx::Param);
            targets.push(target);
            self.stream.expect("assign")?;
            values.push(self.parse_expression(true)?);
        }
        let body = self.parse_statements(&["name:endwith"], true)?;
        Ok(Node::With { targets, values, body, frame: FrameInfo::default() })
    }

    fn parse_autoescape(&mut self) -> PResult<Node> {
        let lineno = self.stream.next()?.lineno;
        self.parse_expression(true)?;
        self.parse_statements(&["name:endautoescape"], true)?;
        Ok(Node::Unsupported("autoescape", lineno))
    }

    fn parse_block(&mut self) -> PResult<Node> {
        let lineno = self.stream.next()?.lineno;
        let name = match self.stream.expect("name")?.tok {
            Tok::Name(n) => n,
            _ => unreachable!(),
        };
        self.stream.skip_if("name:scoped")?;
        let required = self.stream.skip_if("name:required")?;
        if self.stream.ty() == "sub" {
            return fail(
                "Block names in Jinja have to be valid Python identifiers and may not contain hyphens, use an underscore instead.",
                self.cur_lineno(),
            );
        }
        let body = self.parse_statements(&["name:endblock"], true)?;
        if required {
            for n in &body {
                let ok = match n {
                    Node::Output(items) => items.iter().all(|i| match &i.kind {
                        ExprKind::TemplateData(d) => !d.is_empty() && d.chars().all(kiln_py::is_space),
                        _ => false,
                    }),
                    _ => false,
                };
                if !ok {
                    return fail("Required blocks can only contain comments or whitespace", self.cur_lineno());
                }
            }
        }
        self.stream.skip_if(&format!("name:{name}"))?;
        Ok(Node::Unsupported("block", lineno))
    }

    fn parse_extends(&mut self) -> PResult<Node> {
        let lineno = self.stream.next()?.lineno;
        self.parse_expression(true)?;
        Ok(Node::Unsupported("extends", lineno))
    }

    fn parse_import_context(&mut self) -> PResult<()> {
        if (self.stream.test("name:with") || self.stream.test("name:without")) && tok_test(&self.stream.look()?.tok, "name:context")
        {
            self.stream.next()?;
            self.stream.skip(1)?;
        }
        Ok(())
    }

    fn parse_include(&mut self) -> PResult<Node> {
        let lineno = self.stream.next()?.lineno;
        self.parse_expression(true)?;
        if self.stream.test("name:ignore") && tok_test(&self.stream.look()?.tok, "name:missing") {
            self.stream.skip(2)?;
        }
        self.parse_import_context()?;
        Ok(Node::Unsupported("include", lineno))
    }

    fn parse_import(&mut self) -> PResult<Node> {
        let lineno = self.stream.next()?.lineno;
        self.parse_expression(true)?;
        self.stream.expect("name:as")?;
        self.parse_assign_target(true, true, None, false)?;
        self.parse_import_context()?;
        Ok(Node::Unsupported("import", lineno))
    }

    fn parse_from(&mut self) -> PResult<Node> {
        let lineno = self.stream.next()?.lineno;
        self.parse_expression(true)?;
        self.stream.expect("name:import")?;
        let mut names = 0;
        let parse_context = |p: &mut Parser| -> PResult<bool> {
            let is_wc = match &p.stream.current.tok {
                Tok::Name(n) | Tok::Str(n) => n == "with" || n == "without",
                _ => false,
            };
            if is_wc && tok_test(&p.stream.look()?.tok, "name:context") {
                p.stream.next()?;
                p.stream.skip(1)?;
                return Ok(true);
            }
            Ok(false)
        };
        loop {
            if names > 0 {
                self.stream.expect("comma")?;
            }
            if self.stream.ty() == "name" {
                if parse_context(self)? {
                    break;
                }
                let target = self.parse_assign_target(true, true, None, false)?;
                if let ExprKind::Name { name, .. } = &target.kind {
                    if name.starts_with('_') {
                        return fail("names starting with an underline can not be imported", target.lineno);
                    }
                }
                if self.stream.skip_if("name:as")? {
                    self.parse_assign_target(true, true, None, false)?;
                }
                names += 1;
                if parse_context(self)? || self.stream.ty() != "comma" {
                    break;
                }
            } else {
                self.stream.expect("name")?;
            }
        }
        Ok(Node::Unsupported("from", lineno))
    }

    // Parser.parse_signature: (args, defaults)
    fn parse_signature(&mut self) -> PResult<(Vec<Expr>, Vec<Expr>)> {
        let mut args = Vec::new();
        let mut defaults = Vec::new();
        self.stream.expect("lparen")?;
        while self.stream.ty() != "rparen" {
            if !args.is_empty() {
                self.stream.expect("comma")?;
            }
            let mut arg = self.parse_assign_target(true, true, None, false)?;
            arg.set_ctx(Ctx::Param);
            if self.stream.skip_if("assign")? {
                defaults.push(self.parse_expression(true)?);
            } else if !defaults.is_empty() {
                return fail("non-default argument follows default argument", self.cur_lineno());
            }
            args.push(arg);
        }
        self.stream.expect("rparen")?;
        Ok((args, defaults))
    }

    fn parse_call_block(&mut self) -> PResult<Node> {
        let lineno = self.stream.next()?.lineno;
        if self.stream.ty() == "lparen" {
            self.parse_signature()?;
        }
        let call_node = self.parse_expression(true)?;
        if !matches!(call_node.kind, ExprKind::Call(..)) {
            return fail("expected call", lineno);
        }
        self.parse_statements(&["name:endcall"], true)?;
        Ok(Node::Unsupported("call", lineno))
    }

    fn parse_filter_block(&mut self) -> PResult<Node> {
        self.stream.next()?;
        let filter = self.parse_filter(None, true)?.unwrap();
        let body = self.parse_statements(&["name:endfilter"], true)?;
        Ok(Node::FilterBlock { filter, body, frame: FrameInfo::default() })
    }

    fn parse_macro(&mut self) -> PResult<Node> {
        let lineno = self.stream.next()?.lineno;
        let name = match self.parse_assign_target(true, true, None, false)?.kind {
            ExprKind::Name { name, .. } => name,
            _ => unreachable!(),
        };
        let (args, defaults) = self.parse_signature()?;
        let body = self.parse_statements(&["name:endmacro"], true)?;
        Ok(Node::Macro(std::rc::Rc::new(Macro {
            name,
            args,
            defaults,
            body,
            lineno,
            slot: 0,
            toplevel: false,
            frame: FrameInfo::default(),
            arg_slots: Vec::new(),
            kwargs_slot: None,
            varargs_slot: None,
            caller: false,
            level: 0,
        })))
    }

    fn parse_print(&mut self) -> PResult<Node> {
        self.stream.next()?;
        let mut nodes = Vec::new();
        while self.stream.ty() != "block_end" {
            if !nodes.is_empty() {
                self.stream.expect("comma")?;
            }
            nodes.push(self.parse_expression(true)?);
        }
        Ok(Node::Output(nodes))
    }

    // Parser.parse_assign_target
    fn parse_assign_target(
        &mut self,
        with_tuple: bool,
        name_only: bool,
        extra_end_rules: Option<&[&str]>,
        with_namespace: bool,
    ) -> PResult<Expr> {
        let target = if name_only {
            let token = self.stream.expect("name")?;
            let Tok::Name(n) = token.tok else { unreachable!() };
            Expr::new(token.lineno, ExprKind::Name { name: n, ctx: Ctx::Store, slot: 0 })
        } else {
            let mut t = if with_tuple {
                self.parse_tuple(true, true, extra_end_rules, false, with_namespace)?
            } else {
                self.parse_primary(with_namespace)?
            };
            t.set_ctx(Ctx::Store);
            t
        };
        if !target.can_assign() {
            return fail(format!("can't assign to {}", repr(target.node_name())), target.lineno);
        }
        Ok(target)
    }

    fn parse_expression(&mut self, with_condexpr: bool) -> PResult<Expr> {
        if with_condexpr { self.parse_condexpr() } else { self.parse_or() }
    }

    fn parse_condexpr(&mut self) -> PResult<Expr> {
        let mut lineno = self.cur_lineno();
        let mut expr1 = self.parse_or()?;
        while self.stream.skip_if("name:if")? {
            let expr2 = self.parse_or()?;
            let expr3 =
                if self.stream.skip_if("name:else")? { Some(Box::new(self.parse_condexpr()?)) } else { None };
            expr1 = Expr::new(lineno, ExprKind::CondExpr { test: Box::new(expr2), expr1: Box::new(expr1), expr2: expr3 });
            lineno = self.cur_lineno();
        }
        Ok(expr1)
    }

    fn parse_or(&mut self) -> PResult<Expr> {
        let mut lineno = self.cur_lineno();
        let mut left = self.parse_and()?;
        while self.stream.skip_if("name:or")? {
            let right = self.parse_and()?;
            left = Expr::new(lineno, ExprKind::Or(Box::new(left), Box::new(right)));
            lineno = self.cur_lineno();
        }
        Ok(left)
    }

    fn parse_and(&mut self) -> PResult<Expr> {
        let mut lineno = self.cur_lineno();
        let mut left = self.parse_not()?;
        while self.stream.skip_if("name:and")? {
            let right = self.parse_not()?;
            left = Expr::new(lineno, ExprKind::And(Box::new(left), Box::new(right)));
            lineno = self.cur_lineno();
        }
        Ok(left)
    }

    fn parse_not(&mut self) -> PResult<Expr> {
        if self.stream.test("name:not") {
            let lineno = self.stream.next()?.lineno;
            let n = self.parse_not()?;
            return Ok(Expr::new(lineno, ExprKind::Not(Box::new(n))));
        }
        self.parse_compare()
    }

    fn parse_compare(&mut self) -> PResult<Expr> {
        let mut lineno = self.cur_lineno();
        let expr = self.parse_math1()?;
        let mut ops = Vec::new();
        loop {
            let op = match self.stream.ty() {
                "eq" => Some(CmpOp::Eq),
                "ne" => Some(CmpOp::Ne),
                "lt" => Some(CmpOp::Lt),
                "lteq" => Some(CmpOp::LtEq),
                "gt" => Some(CmpOp::Gt),
                "gteq" => Some(CmpOp::GtEq),
                _ => None,
            };
            if let Some(op) = op {
                self.stream.next()?;
                ops.push((op, self.parse_math1()?));
            } else if self.stream.skip_if("name:in")? {
                ops.push((CmpOp::In, self.parse_math1()?));
            } else if self.stream.test("name:not") && tok_test(&self.stream.look()?.tok, "name:in") {
                self.stream.skip(2)?;
                ops.push((CmpOp::NotIn, self.parse_math1()?));
            } else {
                break;
            }
            lineno = self.cur_lineno();
        }
        if ops.is_empty() {
            return Ok(expr);
        }
        Ok(Expr::new(lineno, ExprKind::Compare(Box::new(expr), ops)))
    }

    fn parse_math1(&mut self) -> PResult<Expr> {
        let mut lineno = self.cur_lineno();
        let mut left = self.parse_concat()?;
        while matches!(self.stream.ty(), "add" | "sub") {
            let op = if self.stream.ty() == "add" { BinOp::Add } else { BinOp::Sub };
            self.stream.next()?;
            let right = self.parse_concat()?;
            left = Expr::new(lineno, ExprKind::Bin(op, Box::new(left), Box::new(right)));
            lineno = self.cur_lineno();
        }
        Ok(left)
    }

    fn parse_concat(&mut self) -> PResult<Expr> {
        let lineno = self.cur_lineno();
        let mut args = vec![self.parse_math2()?];
        while self.stream.ty() == "tilde" {
            self.stream.next()?;
            args.push(self.parse_math2()?);
        }
        if args.len() == 1 {
            return Ok(args.pop().unwrap());
        }
        Ok(Expr::new(lineno, ExprKind::Concat(args)))
    }

    fn parse_math2(&mut self) -> PResult<Expr> {
        let mut lineno = self.cur_lineno();
        let mut left = self.parse_pow()?;
        loop {
            let op = match self.stream.ty() {
                "mul" => BinOp::Mul,
                "div" => BinOp::Div,
                "floordiv" => BinOp::FloorDiv,
                "mod" => BinOp::Mod,
                _ => break,
            };
            self.stream.next()?;
            let right = self.parse_pow()?;
            left = Expr::new(lineno, ExprKind::Bin(op, Box::new(left), Box::new(right)));
            lineno = self.cur_lineno();
        }
        Ok(left)
    }

    fn parse_pow(&mut self) -> PResult<Expr> {
        let mut lineno = self.cur_lineno();
        let mut left = self.parse_unary(true)?;
        while self.stream.ty() == "pow" {
            self.stream.next()?;
            let right = self.parse_unary(true)?;
            left = Expr::new(lineno, ExprKind::Bin(BinOp::Pow, Box::new(left), Box::new(right)));
            lineno = self.cur_lineno();
        }
        Ok(left)
    }

    fn parse_unary(&mut self, with_filter: bool) -> PResult<Expr> {
        let lineno = self.cur_lineno();
        let mut node = match self.stream.ty() {
            "sub" => {
                self.stream.next()?;
                let n = self.parse_unary(false)?;
                Expr::new(lineno, ExprKind::Neg(Box::new(n)))
            }
            "add" => {
                self.stream.next()?;
                let n = self.parse_unary(false)?;
                Expr::new(lineno, ExprKind::Pos(Box::new(n)))
            }
            _ => self.parse_primary(false)?,
        };
        node = self.parse_postfix(node)?;
        if with_filter {
            node = self.parse_filter_expr(node)?;
        }
        Ok(node)
    }

    fn parse_primary(&mut self, with_namespace: bool) -> PResult<Expr> {
        let token = self.stream.current.clone();
        match &token.tok {
            Tok::Name(v) => {
                self.stream.next()?;
                match v.as_str() {
                    "true" | "True" => Ok(Expr::new(token.lineno, ExprKind::Const(Value::Bool(true)))),
                    "false" | "False" => Ok(Expr::new(token.lineno, ExprKind::Const(Value::Bool(false)))),
                    "none" | "None" => Ok(Expr::new(token.lineno, ExprKind::Const(Value::None))),
                    _ if with_namespace && self.stream.ty() == "dot" => {
                        self.stream.next()?;
                        let attr = match self.stream.expect("name")?.tok {
                            Tok::Name(a) => a,
                            _ => unreachable!(),
                        };
                        Ok(Expr::new(token.lineno, ExprKind::NSRef { name: v.clone(), attr, slot: 0 }))
                    }
                    _ => Ok(Expr::new(token.lineno, ExprKind::Name { name: v.clone(), ctx: Ctx::Load, slot: 0 })),
                }
            }
            Tok::Str(s) => {
                self.stream.next()?;
                let mut buf = s.clone();
                while let Tok::Str(more) = &self.stream.current.tok {
                    buf.push_str(more);
                    self.stream.next()?;
                }
                Ok(Expr::new(token.lineno, ExprKind::Const(Value::str(&buf))))
            }
            Tok::Int(i) => {
                self.stream.next()?;
                Ok(Expr::new(token.lineno, ExprKind::Const(Value::Int(*i))))
            }
            Tok::BigInt(s) => {
                self.stream.next()?;
                Ok(Expr::new(token.lineno, ExprKind::Const(Value::BigInt(std::rc::Rc::from(s.as_str())))))
            }
            Tok::Float(f) => {
                self.stream.next()?;
                Ok(Expr::new(token.lineno, ExprKind::Const(Value::Float(*f))))
            }
            Tok::Op(Op::LParen) => {
                self.stream.next()?;
                let node = self.parse_tuple(false, true, None, true, false)?;
                self.stream.expect("rparen")?;
                Ok(node)
            }
            Tok::Op(Op::LBracket) => self.parse_list(),
            Tok::Op(Op::LBrace) => self.parse_dict(),
            t => fail(format!("unexpected {}", repr(&describe_token(t))), token.lineno),
        }
    }

    // Parser.parse_tuple
    fn parse_tuple(
        &mut self,
        simplified: bool,
        with_condexpr: bool,
        extra_end_rules: Option<&[&str]>,
        explicit_parentheses: bool,
        with_namespace: bool,
    ) -> PResult<Expr> {
        let mut lineno = self.cur_lineno();
        let mut args: Vec<Expr> = Vec::new();
        let mut is_tuple = false;
        loop {
            if !args.is_empty() {
                self.stream.expect("comma")?;
            }
            if self.is_tuple_end(extra_end_rules) {
                break;
            }
            let e = if simplified { self.parse_primary(with_namespace)? } else { self.parse_expression(with_condexpr)? };
            args.push(e);
            if self.stream.ty() == "comma" {
                is_tuple = true;
            } else {
                break;
            }
            lineno = self.cur_lineno();
        }
        if !is_tuple {
            if let Some(a) = args.pop() {
                return Ok(a);
            }
            if !explicit_parentheses {
                return fail(
                    format!("Expected an expression, got {}", repr(&describe_token(&self.stream.current.tok))),
                    self.cur_lineno(),
                );
            }
        }
        Ok(Expr::new(lineno, ExprKind::Tuple(args, Ctx::Load)))
    }

    fn parse_list(&mut self) -> PResult<Expr> {
        let token = self.stream.expect("lbracket")?;
        let mut items = Vec::new();
        while self.stream.ty() != "rbracket" {
            if !items.is_empty() {
                self.stream.expect("comma")?;
            }
            if self.stream.ty() == "rbracket" {
                break;
            }
            items.push(self.parse_expression(true)?);
        }
        self.stream.expect("rbracket")?;
        Ok(Expr::new(token.lineno, ExprKind::List(items)))
    }

    fn parse_dict(&mut self) -> PResult<Expr> {
        let token = self.stream.expect("lbrace")?;
        let mut items = Vec::new();
        while self.stream.ty() != "rbrace" {
            if !items.is_empty() {
                self.stream.expect("comma")?;
            }
            if self.stream.ty() == "rbrace" {
                break;
            }
            let key = self.parse_expression(true)?;
            self.stream.expect("colon")?;
            let value = self.parse_expression(true)?;
            items.push((key, value));
        }
        self.stream.expect("rbrace")?;
        Ok(Expr::new(token.lineno, ExprKind::Dict(items)))
    }

    fn parse_postfix(&mut self, mut node: Expr) -> PResult<Expr> {
        loop {
            match self.stream.ty() {
                "dot" | "lbracket" => node = self.parse_subscript(node)?,
                "lparen" => node = self.parse_call(node)?,
                _ => break,
            }
        }
        Ok(node)
    }

    fn parse_filter_expr(&mut self, mut node: Expr) -> PResult<Expr> {
        loop {
            let ty = self.stream.ty();
            if ty == "pipe" {
                node = self.parse_filter(Some(node), false)?.unwrap();
            } else if self.stream.test("name:is") {
                node = self.parse_test(node)?;
            } else if ty == "lparen" {
                node = self.parse_call(node)?;
            } else {
                break;
            }
        }
        Ok(node)
    }

    fn parse_subscript(&mut self, node: Expr) -> PResult<Expr> {
        let token = self.stream.next()?;
        if token.tok == Tok::Op(Op::Dot) {
            let attr_token = self.stream.current.clone();
            self.stream.next()?;
            match attr_token.tok {
                Tok::Name(a) => return Ok(Expr::new(token.lineno, ExprKind::Getattr(Box::new(node), a))),
                Tok::Int(i) => {
                    let arg = Expr::new(attr_token.lineno, ExprKind::Const(Value::Int(i)));
                    return Ok(Expr::new(token.lineno, ExprKind::Getitem(Box::new(node), Box::new(arg))));
                }
                Tok::BigInt(s) => {
                    let arg = Expr::new(attr_token.lineno, ExprKind::Const(Value::BigInt(std::rc::Rc::from(s.as_str()))));
                    return Ok(Expr::new(token.lineno, ExprKind::Getitem(Box::new(node), Box::new(arg))));
                }
                _ => return fail("expected name or number", attr_token.lineno),
            }
        }
        if token.tok == Tok::Op(Op::LBracket) {
            let mut args = Vec::new();
            while self.stream.ty() != "rbracket" {
                if !args.is_empty() {
                    self.stream.expect("comma")?;
                }
                args.push(self.parse_subscribed()?);
            }
            self.stream.expect("rbracket")?;
            let arg = if args.len() == 1 {
                args.pop().unwrap()
            } else {
                Expr::new(token.lineno, ExprKind::Tuple(args, Ctx::Load))
            };
            return Ok(Expr::new(token.lineno, ExprKind::Getitem(Box::new(node), Box::new(arg))));
        }
        fail("expected subscript expression", token.lineno)
    }

    fn parse_subscribed(&mut self) -> PResult<Expr> {
        let lineno = self.cur_lineno();
        let mut args: Vec<Option<Box<Expr>>>;
        if self.stream.ty() == "colon" {
            self.stream.next()?;
            args = vec![None];
        } else {
            let node = self.parse_expression(true)?;
            if self.stream.ty() != "colon" {
                return Ok(node);
            }
            self.stream.next()?;
            args = vec![Some(Box::new(node))];
        }
        if self.stream.ty() == "colon" {
            args.push(None);
        } else if !matches!(self.stream.ty(), "rbracket" | "comma") {
            args.push(Some(Box::new(self.parse_expression(true)?)));
        } else {
            args.push(None);
        }
        if self.stream.ty() == "colon" {
            self.stream.next()?;
            if !matches!(self.stream.ty(), "rbracket" | "comma") {
                args.push(Some(Box::new(self.parse_expression(true)?)));
            } else {
                args.push(None);
            }
        } else {
            args.push(None);
        }
        let step = args.pop().unwrap();
        let stop = args.pop().unwrap();
        let start = args.pop().unwrap();
        Ok(Expr::new(lineno, ExprKind::Slice(start, stop, step)))
    }

    fn parse_call_args(&mut self) -> PResult<Call> {
        let token = self.stream.expect("lparen")?;
        let mut args = Vec::new();
        let mut kwargs = Vec::new();
        let mut dyn_args = None;
        let mut dyn_kwargs = None;
        let mut require_comma = false;
        let ensure = |ok: bool| -> PResult<()> {
            if !ok {
                return fail("invalid syntax for function call expression", token.lineno);
            }
            Ok(())
        };
        while self.stream.ty() != "rparen" {
            if require_comma {
                self.stream.expect("comma")?;
                if self.stream.ty() == "rparen" {
                    break;
                }
            }
            if self.stream.ty() == "mul" {
                ensure(dyn_args.is_none() && dyn_kwargs.is_none())?;
                self.stream.next()?;
                dyn_args = Some(Box::new(self.parse_expression(true)?));
            } else if self.stream.ty() == "pow" {
                ensure(dyn_kwargs.is_none())?;
                self.stream.next()?;
                dyn_kwargs = Some(Box::new(self.parse_expression(true)?));
            } else if self.stream.ty() == "name" && self.stream.look()?.tok == Tok::Op(Op::Assign) {
                ensure(dyn_kwargs.is_none())?;
                let key = match &self.stream.current.tok {
                    Tok::Name(n) => n.clone(),
                    _ => unreachable!(),
                };
                self.stream.skip(2)?;
                let value = self.parse_expression(true)?;
                kwargs.push((key, value));
            } else {
                ensure(dyn_args.is_none() && dyn_kwargs.is_none() && kwargs.is_empty())?;
                args.push(self.parse_expression(true)?);
            }
            require_comma = true;
        }
        self.stream.expect("rparen")?;
        Ok(Call { args, kwargs, dyn_args, dyn_kwargs })
    }

    fn parse_call(&mut self, node: Expr) -> PResult<Expr> {
        let lineno = self.cur_lineno();
        let call = self.parse_call_args()?;
        Ok(Expr::new(lineno, ExprKind::Call(Box::new(node), call)))
    }

    fn parse_filter(&mut self, mut node: Option<Expr>, mut start_inline: bool) -> PResult<Option<Expr>> {
        while self.stream.ty() == "pipe" || start_inline {
            if !start_inline {
                self.stream.next()?;
            }
            let token = self.stream.expect("name")?;
            let Tok::Name(mut name) = token.tok else { unreachable!() };
            while self.stream.ty() == "dot" {
                self.stream.next()?;
                match self.stream.expect("name")?.tok {
                    Tok::Name(n) => {
                        name.push('.');
                        name.push_str(&n);
                    }
                    _ => unreachable!(),
                }
            }
            let call = if self.stream.ty() == "lparen" {
                self.parse_call_args()?
            } else {
                Call { args: Vec::new(), kwargs: Vec::new(), dyn_args: None, dyn_kwargs: None }
            };
            node = Some(Expr::new(token.lineno, ExprKind::Filter { node: node.map(Box::new), name, call }));
            start_inline = false;
        }
        Ok(node)
    }

    fn parse_test(&mut self, node: Expr) -> PResult<Expr> {
        let token = self.stream.next()?;
        let negated = if self.stream.test("name:not") {
            self.stream.next()?;
            true
        } else {
            false
        };
        let Tok::Name(mut name) = self.stream.expect("name")?.tok else { unreachable!() };
        while self.stream.ty() == "dot" {
            self.stream.next()?;
            match self.stream.expect("name")?.tok {
                Tok::Name(n) => {
                    name.push('.');
                    name.push_str(&n);
                }
                _ => unreachable!(),
            }
        }
        let call = if self.stream.ty() == "lparen" {
            self.parse_call_args()?
        } else if matches!(self.stream.ty(), "name" | "string" | "integer" | "float" | "lparen" | "lbracket" | "lbrace")
            && !(self.stream.test("name:else") || self.stream.test("name:or") || self.stream.test("name:and"))
        {
            if self.stream.test("name:is") {
                return fail("You cannot chain multiple tests with is", self.cur_lineno());
            }
            let arg = self.parse_primary(false)?;
            let arg = self.parse_postfix(arg)?;
            Call { args: vec![arg], kwargs: Vec::new(), dyn_args: None, dyn_kwargs: None }
        } else {
            Call { args: Vec::new(), kwargs: Vec::new(), dyn_args: None, dyn_kwargs: None }
        };
        let mut n = Expr::new(token.lineno, ExprKind::Test { node: Box::new(node), name, call });
        if negated {
            n = Expr::new(token.lineno, ExprKind::Not(Box::new(n)));
        }
        Ok(n)
    }

    // Parser.subparse
    fn subparse(&mut self, end_tokens: Option<&[&str]>) -> PResult<Vec<Node>> {
        let mut body: Vec<Node> = Vec::new();
        let mut data_buffer: Vec<Expr> = Vec::new();
        if let Some(e) = end_tokens {
            self.end_token_stack.push(e.iter().map(|s| s.to_string()).collect());
        }
        let r = (|| -> PResult<()> {
            while self.stream.alive() {
                let token = self.stream.current.clone();
                match &token.tok {
                    Tok::Data(d) => {
                        if !d.is_empty() {
                            data_buffer.push(Expr::new(token.lineno, ExprKind::TemplateData(d.clone())));
                        }
                        self.stream.next()?;
                    }
                    Tok::VariableBegin => {
                        self.stream.next()?;
                        data_buffer.push(self.parse_tuple(false, true, None, false, false)?);
                        self.stream.expect("variable_end")?;
                    }
                    Tok::BlockBegin => {
                        if !data_buffer.is_empty() {
                            body.push(Node::Output(std::mem::take(&mut data_buffer)));
                        }
                        self.stream.next()?;
                        if let Some(e) = end_tokens {
                            if e.iter().any(|x| self.stream.test(x)) {
                                return Ok(());
                            }
                        }
                        let rv = self.parse_statement()?;
                        body.extend(rv);
                        self.stream.expect("block_end")?;
                    }
                    _ => return fail("internal parsing error", token.lineno),
                }
            }
            if !data_buffer.is_empty() {
                body.push(Node::Output(std::mem::take(&mut data_buffer)));
            }
            Ok(())
        })();
        if end_tokens.is_some() {
            self.end_token_stack.pop();
        }
        r?;
        Ok(body)
    }

    pub fn parse(mut self) -> PResult<Vec<Node>> {
        self.subparse(None)
    }
}
