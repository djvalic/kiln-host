//! kiln-api-replay SCRIPT.jsonl: kiln-host's webhooks module (src/webhooks)
//! driven by a tools/edge-oracle/api/replay script, with the same fake
//! printer, reactor, G-code object and sockets as tools/edge-oracle/api/
//! replay.py gives klippy's webhooks.py; the output must be the same bytes
//! (tools/edge-oracle/api/check-replay.sh). A test tool, not shipped.

#![allow(dead_code)]

#[path = "../pyval.rs"]
mod pyval;
#[path = "../webhooks/mod.rs"]
mod webhooks;

use std::rc::Rc;

use pyval::{PyExc, PyVal};
use webhooks::query::StatusSource;
use webhooks::request::{dict_get_str, WebRequest};
use webhooks::{Api, ConnId, Endpoint, HostInfo, Outcome, Wait, WebErr, WebHost};

#[derive(Default)]
struct Sock {
    name: String,
    uid: ConnId,
    inbuf: Vec<u8>,
    recv_errno: Option<i32>,
    cap: Option<usize>,
    send_errno: Option<i32>,
}

struct Obj {
    name: String,
    has_status: bool,
    value: PyVal,
    same: Option<Rc<PyVal>>,
}

struct Host {
    out: Vec<String>,
    objects: Vec<String>,
    objs: Vec<Obj>,
    state: (String, String),
    start_args: Vec<(PyVal, PyVal)>,
    info: HostInfo,
    help: PyVal,
    fail: Vec<(String, String)>,
    timer: bool,
    output_registered: bool,
    socks: Vec<Sock>,
    actions: Vec<(String, PyVal)>,
}

impl Host {
    fn emit(&mut self, s: String) {
        self.out.push(s);
    }
    fn sock(&mut self, uid: ConnId) -> &mut Sock {
        self.socks.iter_mut().find(|s| s.uid == uid).expect("sock")
    }
    fn name(&self, uid: ConnId) -> String {
        self.socks.iter().find(|s| s.uid == uid).map(|s| s.name.clone()).unwrap_or_default()
    }
}

fn pybool(b: bool) -> &'static str {
    if b { "True" } else { "False" }
}

impl StatusSource for Host {
    fn status_objects(&self) -> Vec<String> {
        self.objects
            .iter()
            .filter(|n| self.objs.iter().any(|o| o.name == **n && o.has_status))
            .cloned()
            .collect()
    }
    fn get_status(&mut self, name: &str, _eventtime: f64) -> Option<Rc<PyVal>> {
        if !self.objects.iter().any(|n| n == name) {
            return None;
        }
        let o = self.objs.iter().find(|o| o.name == name)?;
        if !o.has_status {
            return None;
        }
        Some(match &o.same {
            Some(rc) => rc.clone(),
            None => Rc::new(o.value.clone()),
        })
    }
}

impl WebHost for Host {
    fn state_message(&self) -> (String, String) {
        self.state.clone()
    }
    fn start_arg(&self, name: &str) -> PyVal {
        dict_get_str(&self.start_args, name).cloned().unwrap_or(PyVal::None)
    }
    fn host_info(&self) -> HostInfo {
        self.info.clone()
    }
    fn invoke_shutdown(&mut self, msg: &str) {
        self.emit(format!("shutdown {msg}"));
    }
    fn log_info(&mut self, msg: &str) {
        self.emit(format!("log info {msg}"));
    }
    fn log_exception(&mut self, msg: &str, exc: &PyExc) {
        self.emit(format!("log exception {msg}"));
        self.emit(format!("  exc {}", exc.text()));
        for n in &exc.notes {
            self.emit(format!("  note {n}"));
        }
    }
    fn set_rollover_info(&mut self, name: &str, info: Option<&str>) {
        let v = info.map_or("None".to_string(), pyval::repr_str);
        self.emit(format!("rollover {name} {v}"));
    }
    fn gcode_help(&self) -> PyVal {
        self.help.clone()
    }
    fn register_output_handler(&mut self) {
        self.output_registered = true;
        self.emit("register_output_handler".into());
    }
    fn register_query_timer(&mut self) {
        self.timer = true;
        self.emit("timer register".into());
    }
    fn unregister_query_timer(&mut self) {
        self.timer = false;
        self.emit("timer unregister".into());
    }
    fn sock_recv(&mut self, conn: ConnId, max: usize) -> Result<Vec<u8>, i32> {
        let s = self.sock(conn);
        if let Some(e) = s.recv_errno.take() {
            return Err(e);
        }
        let n = max.min(s.inbuf.len());
        Ok(s.inbuf.drain(..n).collect())
    }
    fn sock_send(&mut self, conn: ConnId, data: &[u8]) -> Result<usize, i32> {
        let s = self.sock(conn);
        if let Some(e) = s.send_errno {
            return Err(e);
        }
        let n = s.cap.map_or(data.len(), |c| c.min(data.len()));
        let line = format!("sent {} {}", s.name, kiln_py::repr_bytes(&data[..n]));
        self.emit(line);
        Ok(n)
    }
    fn set_fd_wake(&mut self, conn: ConnId, readable: bool, writable: bool) {
        let n = self.name(conn);
        self.emit(format!("fd_wake {n} {} {}", pybool(readable), pybool(writable)));
    }
    fn unregister_fd(&mut self, conn: ConnId) {
        let n = self.name(conn);
        self.emit(format!("unregister_fd {n}"));
    }
    fn sock_close(&mut self, conn: ConnId) {
        let n = self.name(conn);
        self.emit(format!("sock_close {n}"));
    }
}

fn field<'a>(op: &'a [(PyVal, PyVal)], k: &str) -> Option<&'a PyVal> {
    dict_get_str(op, k).filter(|v| !matches!(v, PyVal::None))
}

fn s(op: &[(PyVal, PyVal)], k: &str) -> String {
    match field(op, k) {
        Some(PyVal::Str(s)) => s.clone(),
        v => panic!("field {k}: {v:?}"),
    }
}

fn f(op: &[(PyVal, PyVal)], k: &str) -> f64 {
    match field(op, k) {
        Some(PyVal::Float(x)) => *x,
        Some(PyVal::Int(i)) => *i as f64,
        v => panic!("field {k}: {v:?}"),
    }
}

fn int(op: &[(PyVal, PyVal)], k: &str) -> Option<i128> {
    match field(op, k) {
        Some(PyVal::Int(i)) => Some(*i),
        None => None,
        v => panic!("field {k}: {v:?}"),
    }
}

fn truthy(op: &[(PyVal, PyVal)], k: &str) -> bool {
    matches!(field(op, k), Some(PyVal::Bool(true)))
}

struct Replay {
    api: Api,
    host: Host,
    queries: Vec<Wait>,
}

impl Replay {
    fn uid(&self, name: &str) -> ConnId {
        self.host.socks.iter().find(|s| s.name == name).expect("client").uid
    }

    fn module(&mut self, handler: &str, req: &mut WebRequest) -> Result<(), WebErr> {
        self.host.emit(format!("module {handler}"));
        let PyVal::Dict(action) = self.host.actions.iter().find(|(h, _)| h == handler).unwrap().1.clone() else {
            panic!("action")
        };
        if let Some(v) = dict_get_str(&action, "send") {
            return req.send(v.clone());
        }
        if let Some(PyVal::Str(m)) = dict_get_str(&action, "fail") {
            return Err(WebErr::Command(m.clone()));
        }
        if let Some(PyVal::Str(m)) = dict_get_str(&action, "crash") {
            return Err(WebErr::Internal(PyExc::new("ValueError", m.clone())));
        }
        if let Some(PyVal::List(g)) = dict_get_str(&action, "get") {
            let (PyVal::Str(getter), PyVal::Str(item)) = (&g[0], &g[1]) else { panic!("get") };
            let default = g.get(2).cloned();
            let v = match getter.as_str() {
                "get" => req.get(item, default, None)?,
                "get_str" => req.get_str(item, default)?,
                "get_int" => req.get_int(item, default)?,
                "get_float" => PyVal::Float(req.get_float(item, default)?),
                "get_dict" => req.get_dict(item, default)?,
                g => panic!("getter {g}"),
            };
            return req.send(PyVal::dict(vec![("value", v)]));
        }
        Ok(())
    }

    fn run_request(&mut self, wr: WebRequest) {
        let o = self.api.process_request(&mut self.host, wr);
        self.run_outcome(o);
    }

    /// the waits run here as their greenlet would run them
    fn run_outcome(&mut self, mut o: Outcome) {
        while let Outcome::Wait(w) = o {
            o = match w {
                Wait::Script { ref script, .. } => {
                    let script = script.clone();
                    self.host.emit(format!("run_script {script}"));
                    let r = match self.host.fail.iter().find(|(s, _)| *s == script) {
                        Some((_, m)) => Err(WebErr::Command(m.clone())),
                        None => Ok(()),
                    };
                    self.api.resume(&mut self.host, w, r)
                }
                Wait::Module { mut req, handler } => {
                    let r = self.module(&handler, &mut req);
                    self.api.resume(&mut self.host, Wait::Module { req, handler }, r)
                }
                Wait::Shutdown { ref msg, .. } => {
                    let m = msg.clone();
                    self.host.invoke_shutdown(&m);
                    self.api.resume(&mut self.host, w, Ok(()))
                }
                Wait::Query { .. } => {
                    self.queries.push(w);
                    Outcome::Done
                }
            };
        }
    }

    fn run(&mut self, op: &[(PyVal, PyVal)]) {
        let k = s(op, "op");
        match k.as_str() {
            "objects" => {
                let Some(PyVal::List(l)) = field(op, "list") else { panic!("list") };
                self.host.objects.clear();
                for e in l {
                    let PyVal::List(e) = e else { panic!("objects entry") };
                    let (PyVal::Str(name), PyVal::Bool(has)) = (&e[0], &e[1]) else { panic!("objects entry") };
                    if !self.host.objs.iter().any(|o| o.name == *name) {
                        self.host.objs.push(Obj {
                            name: name.clone(),
                            has_status: *has,
                            value: PyVal::Dict(Vec::new()),
                            same: None,
                        });
                    }
                    self.host.objects.push(name.clone());
                }
            }
            "status" => {
                let name = s(op, "name");
                let value = field(op, "value").cloned().unwrap_or(PyVal::None);
                let same = truthy(op, "same");
                let o = self.host.objs.iter_mut().find(|o| o.name == name).expect("status object");
                o.same = same.then(|| Rc::new(value.clone()));
                o.value = value;
            }
            "connect" => {
                let name = s(op, "client");
                let uid = int(op, "uid").unwrap() as ConnId;
                self.host.socks.push(Sock { name, uid, ..Default::default() });
                self.api.server.accept(&mut self.host, uid);
            }
            "recv" => {
                let uid = self.uid(&s(op, "client"));
                let et = f(op, "eventtime");
                if let Some(PyVal::Str(d)) = field(op, "data") {
                    self.host.sock(uid).inbuf.extend_from_slice(d.as_bytes());
                } else if let Some(PyVal::Str(h)) = field(op, "hex") {
                    let b: Vec<u8> = (0..h.len()).step_by(2).map(|i| u8::from_str_radix(&h[i..i + 2], 16).unwrap()).collect();
                    self.host.sock(uid).inbuf.extend_from_slice(&b);
                }
                let mut reqs = Vec::new();
                while !self.host.sock(uid).inbuf.is_empty() {
                    reqs.extend(self.api.server.process_received(&mut self.host, uid, et));
                }
                if let Some(e) = int(op, "errno") {
                    self.host.sock(uid).recv_errno = Some(e as i32);
                    reqs.extend(self.api.server.process_received(&mut self.host, uid, et));
                }
                if truthy(op, "eof") {
                    reqs.extend(self.api.server.process_received(&mut self.host, uid, et));
                }
                for r in reqs {
                    self.run_request(r);
                }
            }
            "sendcap" => {
                let uid = self.uid(&s(op, "client"));
                let cap = int(op, "cap").map(|c| c as usize);
                let errno = int(op, "errno").map(|e| e as i32);
                let sock = self.host.sock(uid);
                sock.cap = cap;
                sock.send_errno = errno;
            }
            "writable" => {
                let uid = self.uid(&s(op, "client"));
                self.api.server.do_send(&mut self.host, uid);
            }
            "close" => {
                let uid = self.uid(&s(op, "client"));
                self.api.server.close(&mut self.host, uid);
            }
            "tick" => {
                let et = f(op, "eventtime");
                if !self.host.timer {
                    self.host.emit("tick (no timer)".into());
                } else {
                    let ret = self.api.do_query(&mut self.host, et);
                    self.host.emit(format!("tick {} -> {}", kiln_py::repr(et), kiln_py::repr(ret)));
                }
                for (t, msg) in self.api.take_completed() {
                    let i = self
                        .queries
                        .iter()
                        .position(|w| matches!(w, Wait::Query { ticket, .. } if *ticket == t))
                        .expect("waiting query");
                    let w = self.queries.remove(i);
                    let o = self.api.resume_query(&mut self.host, w, msg);
                    self.run_outcome(o);
                }
            }
            "output" => {
                if self.host.output_registered {
                    let msg = s(op, "msg");
                    self.api.gcode_output(&mut self.host, &msg);
                }
            }
            "remote" => {
                let method = s(op, "method");
                let kwargs = field(op, "kwargs").cloned().unwrap_or(PyVal::Dict(Vec::new()));
                if let Err(e) = self.api.call_remote_method(&mut self.host, &method, kwargs) {
                    self.host.emit(format!("error {e}"));
                }
            }
            "endpoint" => {
                let handler = s(op, "handler");
                let action = field(op, "action").cloned().unwrap();
                self.host.actions.push((handler.clone(), action));
                if let Err(e) = self.api.register_endpoint(&s(op, "path"), Endpoint::Module(handler)) {
                    self.host.emit(format!("error {e}"));
                }
            }
            "mux" => {
                let handler = s(op, "handler");
                let action = field(op, "action").cloned().unwrap();
                self.host.actions.push((handler.clone(), action));
                let value = dict_get_str(op, "value").cloned().unwrap_or(PyVal::None);
                if let Err(e) = self.api.register_mux_endpoint(&s(op, "path"), &s(op, "key"), value, &handler) {
                    self.host.emit(format!("error {e}"));
                }
            }
            "help" => self.host.help = field(op, "value").cloned().unwrap(),
            "script_fail" => {
                let (sc, m) = (s(op, "script"), s(op, "msg"));
                self.host.fail.push((sc, m));
            }
            "state" => self.host.state = (s(op, "message"), s(op, "state")),
            "start_args" => {
                let Some(PyVal::Dict(d)) = field(op, "args") else { panic!("args") };
                self.host.start_args = d.clone();
            }
            "host_info" => {
                let hi = &mut self.host.info;
                if let Some(PyVal::Str(v)) = field(op, "hostname") {
                    hi.hostname = v.clone();
                }
                if let Some(PyVal::Str(v)) = field(op, "klipper_path") {
                    hi.klipper_path = v.clone();
                }
                if let Some(PyVal::Str(v)) = field(op, "python_path") {
                    hi.python_path = v.clone();
                }
                if let Some(v) = int(op, "process_id") {
                    hi.process_id = v as i64;
                }
                if let Some(v) = int(op, "user_id") {
                    hi.user_id = v as i64;
                }
                if let Some(v) = int(op, "group_id") {
                    hi.group_id = v as i64;
                }
            }
            "stats" => {
                let (b, m) = self.api.stats(&mut self.host);
                self.host.emit(format!("stats ({}, {})", pybool(b), pyval::repr_str(&m)));
            }
            "analyze_shutdown" => self.api.analyze_shutdown(&mut self.host),
            k => panic!("kiln-api-replay: unknown op '{k}'"),
        }
    }
}

/// Runs a replay script; the output text
fn replay(text: &str) -> String {
    let mut r = Replay {
        api: Api::new(),
        host: Host {
            out: Vec::new(),
            objects: Vec::new(),
            objs: Vec::new(),
            state: ("Printer is ready".into(), "ready".into()),
            start_args: Vec::new(),
            info: HostInfo {
                hostname: "printer".into(),
                klipper_path: "/opt/klipper".into(),
                python_path: "/usr/bin/python3".into(),
                process_id: 100,
                user_id: 1000,
                group_id: 1000,
            },
            help: PyVal::Dict(Vec::new()),
            fail: Vec::new(),
            timer: false,
            output_registered: false,
            socks: Vec::new(),
            actions: Vec::new(),
        },
        queries: Vec::new(),
    };
    for line in text.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let Ok(PyVal::Dict(op)) = pyval::json_loads_str(line) else { panic!("script line: {line}") };
        r.run(&op);
    }
    let mut out = String::new();
    for l in &r.host.out {
        out.push_str(l);
        out.push('\n');
    }
    out
}

fn main() {
    let path = std::env::args().nth(1).expect("usage: kiln-api-replay SCRIPT.jsonl");
    let text = std::fs::read_to_string(&path).expect("read script");
    print!("{}", replay(&text));
}

#[cfg(test)]
mod tests {
    /// the replay scripts against klippy's output for them, as
    /// tools/edge-oracle/api/check-replay.sh --update recorded it (that
    /// script checks the recording against a fresh klippy run)
    #[test]
    fn replay_scripts_equal_klippy() {
        macro_rules! case {
            ($n:literal) => {
                (
                    $n,
                    include_str!(concat!("../../../../data/api-replay/", $n, ".jsonl")),
                    include_str!(concat!("../../../../data/api-replay/", $n, ".klippy.txt")),
                )
            };
        }
        for (name, script, want) in [case!("r01-basics"), case!("r02-query"), case!("r03-identity")] {
            let got = super::replay(script);
            if got != want {
                let n = got.lines().zip(want.lines()).position(|(a, b)| a != b).unwrap_or(0);
                panic!(
                    "{name}: differs from klippy at line {}:\n  kiln-host: {}\n  klippy:    {}",
                    n + 1,
                    got.lines().nth(n).unwrap_or("(end)"),
                    want.lines().nth(n).unwrap_or("(end)")
                );
            }
        }
    }
}
