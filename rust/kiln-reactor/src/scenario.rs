//! The reactor oracle's scenarios (tools/edge-oracle/reactor-py): the same
//! interpreter and trace text as reactor_ref.py, which runs them on
//! klippy's own reactor.py. See reactor_ref.py for the ops and the
//! scripted clock; this file follows it line for line.

use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;

use serde_json::Value;

use crate::{Completion, FdHandle, Gid, Mutex, Reactor, Root, ScriptClock, Timer, NEVER, NOW, POLLHUP, POLLIN, POLLOUT};

/// A Python value as the scenarios use them
#[derive(Clone, Debug, PartialEq)]
pub enum PyV {
    None,
    Float(f64),
    Str(String),
    Bool(bool),
}

/// reactor_ref.py rp()
fn rp(v: &PyV) -> String {
    match v {
        PyV::None => "None".into(),
        PyV::Float(x) => kiln_py::repr(*x),
        PyV::Str(s) => kiln_py::repr_str(s),
        PyV::Bool(b) => if *b { "True" } else { "False" }.into(),
    }
}

fn rf(x: f64) -> String {
    kiln_py::repr(x)
}

fn rb(b: bool) -> String {
    rp(&PyV::Bool(b))
}

struct Event {
    at: f64,
    fd: i32,
    bits: i16,
    done: bool,
}

/// reactor_ref.py Clock
struct ClockState {
    now: f64,
    step: f64,
    max_polls: u64,
    polls: u64,
    events: Vec<Event>,
}

struct Interp {
    sc: Value,
    trace: RefCell<Vec<String>>,
    clock: Rc<RefCell<ClockState>>,
    timers: RefCell<HashMap<String, Timer<SRoot>>>,
    comps: RefCell<HashMap<String, Completion<PyV>>>,
    mutexes: RefCell<HashMap<String, Mutex>>,
    fds: RefCell<HashMap<i32, FdHandle<SRoot>>>,
    /// lines the script clock traces (it runs inside the reactor)
    clock_trace: Rc<RefCell<Vec<String>>>,
}

pub struct SRoot {
    reactor: Reactor<SRoot>,
    it: Rc<Interp>,
}

impl Root for SRoot {
    fn reactor(&self) -> &Reactor<SRoot> {
        &self.reactor
    }
}

struct Script {
    st: Rc<RefCell<ClockState>>,
    out: Rc<RefCell<Vec<String>>>,
    /// the async pipe's read end, once known
    pipe: Rc<RefCell<Option<i32>>>,
    end: Rc<RefCell<bool>>,
}

impl ScriptClock for Script {
    fn monotonic(&mut self) -> f64 {
        self.st.borrow().now
    }

    fn sys_pause(&mut self, _waketime: f64) -> f64 {
        // reactor.py sleeps for real; the scripted clock doesn't move
        self.st.borrow().now
    }

    fn check_fd_activity(&mut self, timeout: f64, fds: &[(i32, i16)], g: Gid) -> Vec<(i32, i16)> {
        let mut st = self.st.borrow_mut();
        let ms = crate::poll_ms(timeout);
        let gid = gname(g);
        self.out.borrow_mut().push(format!("{gid} poll {ms}"));
        st.polls += 1;
        if st.polls > st.max_polls {
            self.out.borrow_mut().push(format!("{gid} max polls"));
            *self.end.borrow_mut() = true;
            return Vec::new();
        }
        let flags = |fd: i32| fds.iter().find(|(f, _)| *f == fd).map(|(_, fl)| *fl);
        let wanted = |e: &Event| flags(e.fd).is_some_and(|fl| fl & e.bits != 0);
        let pipe = *self.pipe.borrow();
        let pipe_ready = match pipe {
            Some(p) => {
                let mut pf = libc::pollfd { fd: p, events: POLLIN, revents: 0 };
                // SAFETY: one pollfd, no wait
                unsafe { libc::poll(&mut pf, 1, 0) > 0 && pf.revents & POLLIN != 0 }
            }
            None => false,
        };
        let now = st.now;
        let mut due: Vec<usize> =
            (0..st.events.len()).filter(|&i| !st.events[i].done && st.events[i].at <= now && wanted(&st.events[i])).collect();
        if due.is_empty() && !pipe_ready && timeout > 0. {
            let cand: Vec<f64> = st
                .events
                .iter()
                .filter(|e| !e.done && wanted(e) && e.at <= now + timeout)
                .map(|e| e.at)
                .collect();
            if !cand.is_empty() {
                // Python's min(): the first of equal values
                let mut m = cand[0];
                for &c in &cand[1..] {
                    if c < m {
                        m = c;
                    }
                }
                st.now = m;
            } else {
                st.now = now + timeout;
            }
            let now = st.now;
            due = (0..st.events.len()).filter(|&i| !st.events[i].done && st.events[i].at <= now && wanted(&st.events[i])).collect();
        }
        st.now = st.now + st.step;
        let mut res = Vec::new();
        for &(fd, fl) in fds {
            let mut bits = 0;
            for &i in &due {
                if st.events[i].fd == fd {
                    bits |= st.events[i].bits & fl;
                    st.events[i].done = true;
                }
            }
            if Some(fd) == pipe && pipe_ready {
                bits |= POLLIN;
            }
            if bits != 0 {
                res.push((fd, bits));
            }
        }
        if !res.is_empty() {
            let ev: Vec<String> = res
                .iter()
                .map(|&(f, b)| if Some(f) == pipe { format!("pipe:{b}") } else { format!("{f}:{b}") })
                .collect();
            self.out.borrow_mut().push(format!("{gid} events {}", ev.join(" ")));
        }
        res
    }
}

fn gname(g: Gid) -> String {
    format!("g{g}")
}

impl SRoot {
    fn t(&mut self, msg: String) {
        self.flush_clock();
        let g = self.reactor.current();
        self.it.trace.borrow_mut().push(format!("{} {msg}", gname(g)));
    }

    /// the script clock's lines, in their place
    fn flush_clock(&mut self) {
        let lines: Vec<String> = std::mem::take(&mut *self.it.clock_trace.borrow_mut());
        self.it.trace.borrow_mut().extend(lines);
    }

    fn now(&self) -> f64 {
        self.reactor.monotonic()
    }
}

struct Ctx {
    e: f64,
    ret: PyV,
}

fn tspec(c: &SRoot, v: &Value, ctx: &Ctx) -> f64 {
    match v {
        Value::String(s) if s == "NOW" => NOW,
        Value::String(s) if s == "NEVER" => NEVER,
        Value::String(s) if s.starts_with("e+") => ctx.e + kiln_py::parse_float(&s[2..]).expect("e+X"),
        Value::String(s) if s.starts_with('+') => c.now() + kiln_py::parse_float(&s[1..]).expect("+X"),
        Value::Number(n) => n.as_f64().unwrap(),
        other => panic!("scenario: bad time {other}"),
    }
}

fn s(v: &Value) -> String {
    v.as_str().map(str::to_string).unwrap_or_else(|| v.to_string())
}

fn cbs(c: &SRoot, name: &str) -> Vec<Value> {
    c.it.sc["cbs"][name].as_array().unwrap_or_else(|| panic!("scenario: no callback {name}")).clone()
}

fn timer_cb(name: String) -> crate::TimerFn<SRoot> {
    Rc::new(move |c: &mut SRoot, eventtime: f64| {
        c.t(format!("timer {name} e={}", rf(eventtime)));
        let mut ctx = Ctx { e: eventtime, ret: PyV::Float(NEVER) };
        let ops = cbs(c, &name);
        run_ops(c, &ops, &mut ctx);
        c.t(format!("return {name} {}", rp(&ctx.ret)));
        match ctx.ret {
            PyV::Float(x) => x,
            _ => NEVER,
        }
    })
}

fn fd_cb(name: String, fd: i32, kind: &'static str) -> crate::FdFn<SRoot> {
    Rc::new(move |c: &mut SRoot, eventtime: f64| {
        c.t(format!("fd {fd} {kind} {name} e={}", rf(eventtime)));
        let mut ctx = Ctx { e: eventtime, ret: PyV::None };
        let ops = cbs(c, &name);
        run_ops(c, &ops, &mut ctx);
        c.t(format!("done {name}"));
    })
}

fn leak(s: &str) -> &'static str {
    Box::leak(s.to_string().into_boxed_str())
}

fn run_ops(c: &mut SRoot, ops: &[Value], ctx: &mut Ctx) {
    for op in ops {
        let a = op.as_array().expect("op");
        let k = a[0].as_str().expect("op name");
        match k {
            "log" => {
                let m = format!("log {} t={}", s(&a[1]), rf(c.now()));
                c.t(m);
            }
            "pause" => {
                let w = tspec(c, &a[1], ctx);
                c.t(format!("pause {}", rf(w)));
                match crate::pause(c, w) {
                    Ok(res) => c.t(format!("resumed {}", rf(res))),
                    Err(e) => panic!("scenario: pause raised outside nopause: {e}"),
                }
            }
            "reg" => {
                let w = tspec(c, &a[3], ctx);
                let name = s(&a[2]);
                let tm = c.reactor.register_timer(&name, timer_cb(name.clone()), w);
                c.it.timers.borrow_mut().insert(s(&a[1]), tm);
                c.t(format!("reg {} {}", s(&a[1]), rf(w)));
            }
            "unreg" => {
                let tm = c.it.timers.borrow()[&s(&a[1])].clone();
                c.reactor.unregister_timer(&tm);
                c.t(format!("unreg {}", s(&a[1])));
            }
            "upd" => {
                let w = tspec(c, &a[2], ctx);
                let tm = c.it.timers.borrow()[&s(&a[1])].clone();
                c.reactor.update_timer(&tm, w);
                c.t(format!("upd {} {}", s(&a[1]), rf(w)));
            }
            "ret" => ctx.ret = PyV::Float(tspec(c, &a[1], ctx)),
            "cb" => {
                let w = tspec(c, &a[3], ctx);
                let name = s(&a[2]);
                let f = timer_cb(name.clone());
                let comp = c.reactor.register_callback(&name, move |c: &mut SRoot, e| PyV::Float(f(c, e)), w);
                c.it.comps.borrow_mut().insert(s(&a[1]), comp);
                c.t(format!("cb {} {} {}", s(&a[1]), name, rf(w)));
            }
            "comp" => {
                let comp = c.reactor.completion::<PyV>();
                c.it.comps.borrow_mut().insert(s(&a[1]), comp);
            }
            "wait" => {
                let w = tspec(c, &a[2], ctx);
                c.t(format!("wait {} {}", s(&a[1]), rf(w)));
                let comp = c.it.comps.borrow()[&s(&a[1])].clone();
                let res = comp.wait(c, w).unwrap_or_else(|e| panic!("scenario: wait raised outside nopause: {e}"));
                c.t(format!("waited {} -> {}", s(&a[1]), rp(&res.unwrap_or(PyV::None))));
            }
            "complete" => {
                let comp = c.it.comps.borrow()[&s(&a[1])].clone();
                let v = PyV::Str(s(&a[2]));
                comp.complete(v.clone());
                c.t(format!("complete {} {}", s(&a[1]), rp(&v)));
            }
            "test" => {
                let comp = c.it.comps.borrow()[&s(&a[1])].clone();
                c.t(format!("test {} {}", s(&a[1]), rb(comp.test())));
            }
            "mutex" => {
                let m = c.reactor.mutex(a[2].as_bool().unwrap_or(false));
                c.it.mutexes.borrow_mut().insert(s(&a[1]), m);
            }
            "lock" => {
                c.t(format!("lock {}", s(&a[1])));
                let m = c.it.mutexes.borrow()[&s(&a[1])].clone();
                m.lock(c).unwrap_or_else(|e| panic!("scenario: lock raised outside nopause: {e}"));
                c.t(format!("locked {}", s(&a[1])));
            }
            "unlock" => {
                let m = c.it.mutexes.borrow()[&s(&a[1])].clone();
                m.unlock();
                c.t(format!("unlock {}", s(&a[1])));
            }
            "mtest" => {
                let m = c.it.mutexes.borrow()[&s(&a[1])].clone();
                c.t(format!("mtest {} {}", s(&a[1]), rb(m.test())));
            }
            "nopause" => {
                let inner = a[1].as_array().unwrap().clone();
                let guard = c.reactor.assert_no_pause();
                let r = run_ops_checked(c, &inner, ctx);
                drop(guard);
                if let Err(e) = r {
                    c.t(format!("error {e}"));
                }
            }
            "async_cb" => {
                let w = tspec(c, &a[2], ctx);
                let name = s(&a[1]);
                let h = c.reactor.async_handle();
                let n2 = leak(&name);
                std::thread::spawn(move || {
                    h.register_async_callback(
                        n2,
                        move |c: &mut SRoot, e| {
                            let f = timer_cb(n2.to_string());
                            f(c, e);
                        },
                        w,
                    )
                })
                .join()
                .unwrap();
                c.t(format!("async_cb {name} {}", rf(w)));
            }
            "async_complete" => {
                let comp = c.it.comps.borrow()[&s(&a[1])].clone();
                let tok = c.reactor.async_token(&comp);
                let h = c.reactor.async_handle();
                let v = s(&a[2]);
                let v2 = v.clone();
                std::thread::spawn(move || h.async_complete(&tok, PyV::Str(v2))).join().unwrap();
                c.t(format!("async_complete {} {}", s(&a[1]), rp(&PyV::Str(v))));
            }
            "run" => {
                c.t("run".into());
                Reactor::run(c);
                c.t("run returned".into());
            }
            "end" => {
                c.reactor.end();
                c.t("end".into());
            }
            "spend" => {
                let mut st = c.it.clock.borrow_mut();
                st.now = st.now + a[1].as_f64().unwrap();
            }
            "call" => {
                let ops = cbs(c, &s(&a[1]));
                run_ops(c, &ops, ctx);
            }
            "repeat" => {
                let inner = a[2].as_array().unwrap().clone();
                for _ in 0..a[1].as_u64().unwrap() {
                    run_ops(c, &inner, ctx);
                }
            }
            "regfd" => {
                let fd = a[1].as_i64().unwrap() as i32;
                let rname = s(&a[2]);
                let wcb = if a[3].is_null() { None } else { Some(fd_cb(s(&a[3]), fd, "write")) };
                let h = c.reactor.register_fd(&rname, fd, fd_cb(rname.clone(), fd, "read"), wcb);
                c.it.fds.borrow_mut().insert(fd, h);
                c.t(format!("regfd {fd}"));
            }
            "unregfd" => {
                let fd = a[1].as_i64().unwrap() as i32;
                let h = c.it.fds.borrow()[&fd].clone();
                c.reactor.unregister_fd(&h);
                c.t(format!("unregfd {fd}"));
            }
            "fdwake" => {
                let fd = a[1].as_i64().unwrap() as i32;
                let (rd, wr) = (truthy(&a[2]), truthy(&a[3]));
                let h = c.it.fds.borrow()[&fd].clone();
                c.reactor.set_fd_wake(&h, rd, wr);
                c.t(format!("fdwake {fd} {} {}", rb(rd), rb(wr)));
            }
            "idle" => {
                let vals: Rc<RefCell<Vec<bool>>> =
                    Rc::new(RefCell::new(a[1].as_array().unwrap().iter().map(truthy).collect()));
                c.reactor.set_idle_notifier(Rc::new(move |c: &mut SRoot, e, sbt| {
                    let busy = {
                        let mut v = vals.borrow_mut();
                        if v.is_empty() { false } else { v.remove(0) }
                    };
                    c.t(format!("idle e={} sbt={} -> {}", rf(e), rf(sbt), rb(busy)));
                    busy
                }));
            }
            "latency" => {
                c.reactor.set_latency_notifier(
                    a[1].as_f64().unwrap(),
                    Rc::new(|c: &mut SRoot, e, prev, cbs: &[Rc<str>]| {
                        let names: Vec<&str> = cbs.iter().map(|x| &**x).collect();
                        c.t(format!("latency e={} prev={} cbs=[{}]", rf(e), rf(prev), names.join(",")));
                    }),
                );
            }
            other => panic!("scenario: unknown op {other}"),
        }
    }
}

fn truthy(v: &Value) -> bool {
    match v {
        Value::Bool(b) => *b,
        Value::Number(n) => n.as_f64() != Some(0.),
        Value::Null => false,
        _ => true,
    }
}

/// The ops of a nopause block: the first error (a pause, wait or lock
/// that raised) stops them, as the exception would
fn run_ops_checked(c: &mut SRoot, ops: &[Value], ctx: &mut Ctx) -> Result<(), crate::ReactorError> {
    for op in ops {
        let a = op.as_array().expect("op");
        match a[0].as_str().unwrap() {
            "pause" => {
                let w = tspec(c, &a[1], ctx);
                c.t(format!("pause {}", rf(w)));
                let res = crate::pause(c, w)?;
                c.t(format!("resumed {}", rf(res)));
            }
            "wait" => {
                let w = tspec(c, &a[2], ctx);
                c.t(format!("wait {} {}", s(&a[1]), rf(w)));
                let comp = c.it.comps.borrow()[&s(&a[1])].clone();
                let res = comp.wait(c, w)?;
                c.t(format!("waited {} -> {}", s(&a[1]), rp(&res.unwrap_or(PyV::None))));
            }
            "lock" => {
                c.t(format!("lock {}", s(&a[1])));
                let m = c.it.mutexes.borrow()[&s(&a[1])].clone();
                m.lock(c)?;
                c.t(format!("locked {}", s(&a[1])));
            }
            _ => run_ops(c, std::slice::from_ref(op), ctx),
        }
    }
    Ok(())
}

/// Run a scenario; the trace's lines
pub fn run(sc: Value, force_nesting: bool) -> Vec<String> {
    let clock = sc.get("clock").cloned().unwrap_or(Value::Null);
    let ev = |e: &Value| match e["ev"].as_str().unwrap() {
        "r" => POLLIN,
        "w" => POLLOUT,
        "h" => POLLHUP,
        x => panic!("scenario: event {x}"),
    };
    let st = Rc::new(RefCell::new(ClockState {
        now: clock.get("start").and_then(Value::as_f64).unwrap_or(1.0),
        step: clock.get("step").and_then(Value::as_f64).unwrap_or(0.),
        max_polls: sc.get("max_polls").and_then(Value::as_u64).unwrap_or(1000),
        polls: 0,
        events: sc
            .get("events")
            .and_then(Value::as_array)
            .map(|v| {
                v.iter()
                    .map(|e| Event { at: e["at"].as_f64().unwrap(), fd: e["fd"].as_i64().unwrap() as i32, bits: ev(e), done: false })
                    .collect()
            })
            .unwrap_or_default(),
    }));
    let out = Rc::new(RefCell::new(Vec::new()));
    let pipe = Rc::new(RefCell::new(None));
    let end = Rc::new(RefCell::new(false));
    let script = Script { st: st.clone(), out: out.clone(), pipe: pipe.clone(), end: end.clone() };
    let reactor = Reactor::new(crate::Clock::Script(Box::new(script)));
    reactor.set_force_nesting(force_nesting);
    let it = Rc::new(Interp {
        sc: sc.clone(),
        trace: RefCell::new(Vec::new()),
        clock: st,
        timers: RefCell::new(HashMap::new()),
        comps: RefCell::new(HashMap::new()),
        mutexes: RefCell::new(HashMap::new()),
        fds: RefCell::new(HashMap::new()),
        clock_trace: out,
    });
    let mut root = SRoot { reactor: reactor.clone(), it: it.clone() };
    let main_ops = sc.get("main").and_then(Value::as_array).cloned().unwrap_or_default();
    run_ops(&mut root, &main_ops, &mut Ctx { e: 0., ret: PyV::None });
    root.t("run".into());
    // the pipe is made at run(): the script clock polls it
    reactor.setup_async_callbacks();
    *pipe.borrow_mut() = reactor.pipe_read_fd();
    // max polls: reactor_ref.py's clock calls r.end() from inside the poll
    let end2 = end.clone();
    let r2 = reactor.clone();
    reactor.set_poll_hook(Rc::new(move || {
        if *end2.borrow() {
            r2.end();
        }
    }));
    Reactor::run(&mut root);
    root.t("run returned".into());
    let after = sc.get("after").and_then(Value::as_array).cloned().unwrap_or_default();
    run_ops(&mut root, &after, &mut Ctx { e: 0., ret: PyV::None });
    reactor.finalize();
    root.t("finalized".into());
    root.flush_clock();
    let v = it.trace.borrow().clone();
    v
}
