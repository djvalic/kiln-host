//! Stage 6 package W: its G-code commands, status objects and runtime
//! state (docs/bleeding-edge.md, "Stage 6 R0", in the layout of "Stage 4
//! S0"). Only package W edits this file; its modules go in their own
//! files, declared in mod.rs's "W" block.
//!
//! Package W: the API server (webhooks.py: the Unix socket, info,
//! objects/list|query|subscribe, gcode/script, gcode/subscribe_output,
//! register_remote_method, emergency_stop, restart) on kiln-reactor:
//! - the `Api` (src/webhooks) in `Host.pkg_w`, taken out for each call
//!   (`with_api`): the Host is its `WebHost` and `StatusSource`;
//! - each request's _process_request as a reactor callback in its own
//!   greenlet (`schedule_request`, `run_request`): a query waits on a
//!   completion that the query timer's round completes, a script takes
//!   the G-code mutex, a module's endpoint runs its handler
//!   (webhooks_ep.rs), a shutdown runs with the Api back in place;
//! - the query timer as a reactor timer (`_do_query`);
//! - the server socket and the client fds on the reactor's poll
//!   (webhooks_server.rs, live mode's -a);
//! - the `webhooks` and `configfile` status objects; G-code responses to
//!   gcode/subscribe_output (`output`); action_call_remote_method.
//!
//! The oracle's [edge_api] (tools/edge-oracle/api/edge_api.py) is
//! edge_api.rs.

use std::cell::Cell;
use std::rc::Rc;

use kiln_motion::gcode::GCodeCommand;
use kiln_serial::log;

use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::{self, PyExc, PyVal};
use crate::webhooks::query::{StatusSource, Ticket};
use crate::webhooks::request::WebRequest;
use crate::webhooks::{Api, ConnId, Endpoint, HostInfo, Outcome, Wait, WebErr, WebHost};

/// A request greenlet's state (edge_api's settle and exit checks)
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ReqState {
    Running,
    /// waiting for the G-code mutex
    Mutex,
    /// waiting on its query's completion
    Query,
    Done,
}

pub type ReqCell = Rc<Cell<ReqState>>;

/// A connection's socket (the Host side of ClientConnection)
pub struct Sock {
    pub uid: ConnId,
    pub stream: std::os::unix::net::UnixStream,
    /// the reactor's fd handle (live); None for edge_api's connections
    pub fd: Option<kiln_reactor::FdHandle<Host>>,
}

/// The package's runtime state (Host.pkg_w; Modules.pkg_w while the
/// config loads)
#[derive(Default)]
pub struct State {
    /// webhooks.py's state; None while a call has it out (`with_api`)
    pub api: Option<Api>,
    pub api_made: bool,
    /// motion_report's dump_trapq values are in `api` (after klippy:connect)
    pub trapq_endpoints: bool,
    pub socks: Vec<Sock>,
    /// QueryStatusHelper.query_timer (a reactor timer; edge_api: recorded
    /// only, its TICK runs the round)
    pub query_timer: Option<kiln_reactor::Timer<Host>>,
    pub edge_timer: bool,
    /// edge_api's LIVE: QueryStatusHelper's own reactor timer meanwhile
    pub edge_live: bool,
    /// the queries' completions (complete.wait()) and their greenlets'
    /// states
    pub waits: Vec<(Ticket, kiln_reactor::Completion<PyVal>, Option<ReqCell>)>,
    /// the last status object per name: an unchanged status is the same
    /// object again (`Rc`), as most klippy modules return the same values
    pub status_cache: Vec<(String, Rc<PyVal>)>,
    /// where in status_cache the next lookup looks first (a round asks
    /// the objects in the same order each time)
    pub status_cache_next: usize,
    /// GCodeHelper registered its output handler
    pub output_registered: bool,
    /// printer.set_rollover_info (no log rotation here: kept only)
    pub rollover: Vec<(String, String)>,
    /// shutdowns and G-code responses that came while the Api was out
    pub deferred_shutdown: Vec<String>,
    pub deferred_output: Vec<String>,
    /// [edge_api] (the oracle's test module)
    pub edge: Option<super::edge_api::EdgeApi>,
    /// the API server (live mode's -a)
    pub server: Option<super::webhooks_server::Listener>,
    pub next_uid: ConnId,
    /// objects whose status kiln-host doesn't port, logged once
    pub not_ported_logged: Vec<String>,
    /// configfile's status by what can change after the load (the
    /// warnings, SAVE_CONFIG's pending items): rebuilding it is most of a
    /// round's time (--api-bench)
    pub configfile_cache: Option<(String, Rc<PyVal>)>,
    /// gcode's status by (GCodeCommands.version, is_printer_ready):
    /// klippy keeps it as status_commands, rebuilt when commands change
    pub gcode_cache: Option<((u32, bool), Rc<PyVal>)>,
    /// --api-bench: the test-harness build's cache checks off (they
    /// rebuild what the cache saves)
    pub no_cache_check: bool,
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    match name {
        "EDGE_API" => Some(super::edge_api::cmd_edge_api(h, gcmd)),
        _ => None,
    }
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
pub fn status(h: &mut Host, name: &str, _eventtime: f64) -> Option<Result<PyVal, String>> {
    match name {
        // webhooks.get_status
        "webhooks" => Some(Ok(Api::get_status(h))),
        // configfile.PrinterConfig.get_status
        "configfile" => {
            let st = h.printer.configfile().borrow().get_status();
            Some(Ok(from_json(&st)))
        }
        _ => None,
    }
}

/// serde JSON (kiln-config's configfile status) as Python values
pub fn from_json(j: &serde_json::Value) -> PyVal {
    match j {
        serde_json::Value::Null => PyVal::None,
        serde_json::Value::Bool(b) => PyVal::Bool(*b),
        serde_json::Value::Number(n) => match (n.as_i64(), n.as_f64()) {
            (Some(i), _) if !n.is_f64() => PyVal::Int(i as i128),
            (_, Some(f)) => PyVal::Float(f),
            _ => PyVal::Str(n.to_string()),
        },
        serde_json::Value::String(s) => PyVal::Str(s.clone()),
        serde_json::Value::Array(a) => PyVal::List(a.iter().map(from_json).collect()),
        serde_json::Value::Object(o) => PyVal::Dict(o.iter().map(|(k, v)| (PyVal::Str(k.clone()), from_json(v))).collect()),
    }
}

// ---- the Api ----

/// The endpoints kiln-config registered (in klippy's order); motion_report's
/// dump_trapq values come at klippy:connect (`sync_trapq_endpoints`)
fn make_api(h: &mut Host) -> Api {
    let mut api = Api::new();
    for (path, e) in h.printer.webhooks.list.clone() {
        match e {
            kiln_config::webhooks::Endpoint::Builtin => {}
            kiln_config::webhooks::Endpoint::Module => {
                api.register_endpoint(&path, Endpoint::Module(path.clone())).expect("endpoints");
            }
            kiln_config::webhooks::Endpoint::Mux { key, values } => {
                for v in values {
                    api.register_mux_endpoint(&path, &key, PyVal::Str(v.py_str()), &path).expect("mux endpoints");
                }
            }
        }
    }
    api
}

/// motion_report._connect's DumpTrapQ objects (the toolhead, the
/// extruders, the manual steppers, in that order): each registers its
/// "motion_report/dump_trapq" mux value at klippy:connect, so a
/// list_endpoints answered while the host still connects (Moonraker's
/// first one) has no dump_trapq. `names` is empty until
/// motion_report_connect ran; `done` says they are in `api`.
pub fn sync_trapq_endpoints(api: &mut Api, done: &mut bool, names: &[String]) {
    if *done || names.is_empty() {
        return;
    }
    for t in names {
        api.register_mux_endpoint("motion_report/dump_trapq", "name", PyVal::Str(t.clone()), "motion_report/dump_trapq").expect("dump_trapq");
    }
    *done = true;
}

/// The Api for one call, with the Host as its WebHost; what came while it
/// was out (a shutdown from send's json error, a G-code response) runs
/// after
pub fn with_api<R>(h: &mut Host, f: impl FnOnce(&mut Api, &mut Host) -> R) -> R {
    if !h.pkg_w.api_made {
        let a = make_api(h);
        h.pkg_w.api = Some(a);
        h.pkg_w.api_made = true;
    }
    let mut api = h.pkg_w.api.take().expect("kiln-host: webhooks' Api used from inside itself");
    if !h.pkg_w.trapq_endpoints && h.printer.has_object("motion_report") {
        let names: Vec<String> = h.pkg_m.motion_report.dtrapqs.iter().map(|(n, _)| n.clone()).collect();
        sync_trapq_endpoints(&mut api, &mut h.pkg_w.trapq_endpoints, &names);
    }
    let r = f(&mut api, h);
    h.pkg_w.api = Some(api);
    for msg in std::mem::take(&mut h.pkg_w.deferred_output) {
        output(h, &msg);
    }
    for msg in std::mem::take(&mut h.pkg_w.deferred_shutdown) {
        h.invoke_shutdown(&msg);
    }
    r
}

/// GCodeHelper._output_callback (after the other output handlers, as
/// gcode.respond_raw calls them in registration order)
pub fn output(h: &mut Host, msg: &str) {
    if !h.pkg_w.output_registered {
        return;
    }
    if h.pkg_w.api.is_none() && h.pkg_w.api_made {
        h.pkg_w.deferred_output.push(msg.to_string());
        return;
    }
    with_api(h, |a, h| a.gcode_output(h, msg));
}

/// webhooks.call_remote_method from a template
/// (gcode_macro._action_call_remote_method): a command error is logged
/// as "Remote Call Error"
pub fn call_remote_method(h: &mut Host, method: &str, kwargs: PyVal) {
    let r = with_api(h, |a, h| a.call_remote_method(h, method, kwargs));
    if let Err(e) = r {
        log_exception("Remote Call Error", &PyExc::new("gcode.CommandError", e));
    }
}

/// logging.exception(msg): the message, a traceback in Python's form
/// (compare_log drops it) and the exception, then its notes
pub fn log_exception(msg: &str, exc: &PyExc) {
    let mut s = format!("{msg}\nTraceback (most recent call last):\n  (kiln-host: no Python traceback)\n{}", exc.text());
    for n in &exc.notes {
        s.push('\n');
        s.push_str(n);
    }
    log::error(&s);
}

// ---- the requests ----

/// process_received's callbacks: each request's _process_request in its
/// own greenlet (reactor.register_callback)
pub fn schedule_request(h: &mut Host, wr: WebRequest, st: Option<ReqCell>) {
    h.reactor.clone().register_callback(
        "_process_request",
        move |h: &mut Host, _eventtime| {
            run_request(h, wr, st);
        },
        kiln_reactor::NOW,
    );
}

/// ClientConnection._process_request(web_request), in the greenlet it
/// runs in (it may pause: the mutex, a query)
pub fn run_request(h: &mut Host, wr: WebRequest, st: Option<ReqCell>) {
    let set = |s: ReqState| {
        if let Some(c) = &st {
            c.set(s);
        }
    };
    let mut o = with_api(h, |a, h| a.process_request(h, wr));
    while let Outcome::Wait(w) = o {
        o = match w {
            Wait::Script { ref script, hand, .. } => {
                let script = script.clone();
                set(ReqState::Mutex);
                h.gcode_mutex_lock();
                set(ReqState::Running);
                // gcode/script: ad5x_envelope's _handle_script when it is
                // installed (each line on its own, the jog commands marked)
                let r = if hand { super::ad5x_envelope::run_script(h, &script) } else { h.run_script_from_command(&script) };
                h.gcode_mutex_unlock();
                let r = r.map_err(command_err);
                with_api(h, |a, h| a.resume(h, w, r))
            }
            Wait::Module { mut req, handler } => {
                let r = super::webhooks_ep::run(h, &handler, &mut req, &set);
                with_api(h, |a, h| a.resume(h, Wait::Module { req, handler }, r))
            }
            Wait::Shutdown { ref msg, .. } => {
                let m = msg.clone();
                h.invoke_shutdown(&m);
                with_api(h, |a, h| a.resume(h, w, Ok(())))
            }
            Wait::Query { ticket, .. } => {
                let c = h.reactor.completion::<PyVal>();
                h.pkg_w.waits.push((ticket, c.clone(), st.clone()));
                set(ReqState::Query);
                let msg = match c.wait(h, kiln_reactor::NEVER) {
                    Ok(Some(m)) => m,
                    Ok(None) => panic!("kiln-host: a query's completion ended without a result"),
                    Err(e) => panic!("kiln-host: a query paused where pauses are disabled: {e}"),
                };
                set(ReqState::Running);
                with_api(h, |a, h| a.resume_query(h, w, msg))
            }
        };
    }
    set(ReqState::Done);
}

/// A command error from a G-code run as the request's error (an
/// internal one: the exception's text)
pub fn command_err(e: kiln_motion::CommandError) -> WebErr {
    if crate::gcode::is_internal(&e) {
        WebErr::Internal(PyExc::new("Exception", e.0.trim_start_matches(crate::gcode::INTERNAL).to_string()))
    } else {
        WebErr::Command(e.0)
    }
}

/// QueryStatusHelper._do_query as the timer's callback: the round, then
/// the queries' completions completed in order (their greenlets wake)
pub fn query_round(h: &mut Host, eventtime: f64) -> f64 {
    let next = {
        let _np = h.reactor.assert_no_pause();
        with_api(h, |a, h| a.do_query(h, eventtime))
    };
    let done = with_api(h, |a, _| a.take_completed());
    for (t, msg) in done {
        if let Some(i) = h.pkg_w.waits.iter().position(|(x, _, _)| *x == t) {
            let (_, c, st) = h.pkg_w.waits.remove(i);
            // woken, not waiting any more (edge_api's settle)
            if let Some(s) = st {
                s.set(ReqState::Running);
            }
            c.complete(msg);
        }
    }
    next
}

// ---- Host as webhooks.py's printer and sockets ----

/// util.get_cpu_info
fn cpu_info() -> String {
    let Ok(data) = std::fs::read_to_string("/proc/cpuinfo") else { return "?".into() };
    let lines: Vec<(&str, &str)> = data.split('\n').filter_map(|l| l.split_once(':')).map(|(k, v)| (k.trim(), v.trim())).collect();
    let cores = lines.iter().filter(|(k, _)| *k == "processor").count();
    // dict(lines): the last "model name" wins
    let model = lines.iter().rev().find(|(k, _)| *k == "model name").map(|(_, v)| *v).unwrap_or("?");
    format!("{cores} core {model}")
}

fn proc_id(key: &str) -> i64 {
    std::fs::read_to_string("/proc/self/status")
        .ok()
        .and_then(|s| s.lines().find(|l| l.starts_with(key)).and_then(|l| l.split_whitespace().nth(1)).and_then(|v| v.parse().ok()))
        .unwrap_or(0)
}

/// The objects klippy has without get_status (pkg_j's table; [edge_api]
/// has none either)
fn no_status(name: &str) -> bool {
    let first = name.split(' ').next().unwrap_or("");
    first == "edge_api" || super::pkg_j::has_no_status(name)
}

/// What configfile's status depends on after the load
fn configfile_key(h: &Host) -> String {
    let pc = h.printer.configfile();
    let pc = pc.borrow();
    let pending: Vec<String> = pc
        .autosave
        .status_save_pending
        .iter()
        .map(|(s, o)| format!("{s}={:?}", o.as_ref().map(|m| m.iter().map(|(k, v)| format!("{k}:{v}")).collect::<Vec<_>>())))
        .collect();
    format!("{} {} {}", pc.shared.warnings.borrow().status.len(), pc.autosave.save_config_pending, pending.join(";"))
}

impl StatusSource for Host {
    fn status_objects(&self) -> Vec<String> {
        self.printer.object_names().into_iter().filter(|n| !no_status(n)).collect()
    }
    fn get_status(&mut self, name: &str, eventtime: f64) -> Option<Rc<PyVal>> {
        if !self.printer.has_object(name) || no_status(name) {
            return None;
        }
        if name == "configfile" {
            let key = configfile_key(self);
            if let Some((k, v)) = &self.pkg_w.configfile_cache
                && *k == key
            {
                return Some(v.clone());
            }
            let st = status(self, name, eventtime).unwrap().unwrap();
            let rc = Rc::new(st);
            self.pkg_w.configfile_cache = Some((key, rc.clone()));
            return Some(rc);
        }
        if name == "gcode" {
            let key = (self.printer.gcode.version, self.gcode.is_printer_ready);
            if let Some((k, v)) = &self.pkg_w.gcode_cache
                && *k == key
            {
                let v = v.clone();
                // the oracle's builds check that it is still what a
                // rebuild gives (a change that bypassed the version)
                #[cfg(feature = "test-harness")]
                if !self.pkg_w.no_cache_check {
                    let v2 = Host::get_status(self, name, eventtime).unwrap().unwrap();
                    assert!(same_value(&v, &v2), "kiln-host: the cached gcode status is stale");
                }
                return Some(v);
            }
            let st = Host::get_status(self, name, eventtime).unwrap().unwrap();
            let rc = match &self.pkg_w.gcode_cache {
                Some((_, old)) if same_value(old, &st) => old.clone(),
                _ => Rc::new(st),
            };
            self.pkg_w.gcode_cache = Some((key, rc.clone()));
            return Some(rc);
        }
        let st = if let Some(&i) = self.pkg_j.by_object.get(name) {
            // GCodeMacro.get_status: self.variables
            value_to_pyval(&self.pkg_j.macros[i].variables)
        } else {
            match Host::get_status(self, name, eventtime) {
                Some(r) => r,
                None => Err(format!("kiln-host: the status of '{name}' is not ported yet")),
            }
        };
        let st = match st {
            Ok(v) => v,
            Err(e) => {
                if !self.pkg_w.not_ported_logged.iter().any(|n| n == name) {
                    log::error(&e);
                    self.pkg_w.not_ported_logged.push(name.to_string());
                }
                return Some(Rc::new(PyVal::Dict(Vec::new())));
            }
        };
        // the same object again for an unchanged status
        let w = &mut self.pkg_w;
        let at = w.status_cache_next;
        let pos = match w.status_cache.get(at) {
            Some((n, _)) if n == name => Some(at),
            _ => w.status_cache.iter().position(|(n, _)| n == name),
        };
        let Some(i) = pos else {
            let rc = Rc::new(st);
            w.status_cache.push((name.to_string(), rc.clone()));
            w.status_cache_next = w.status_cache.len();
            return Some(rc);
        };
        w.status_cache_next = i + 1;
        let old = &mut w.status_cache[i].1;
        if same_value(old, &st) {
            return Some(old.clone());
        }
        let rc = Rc::new(st);
        *old = rc.clone();
        Some(rc)
    }
}

/// The same value, bit for bit (a NaN is the same NaN; 1 and 1.0 differ)
fn same_value(a: &PyVal, b: &PyVal) -> bool {
    use PyVal::*;
    match (a, b) {
        (None, None) => true,
        (Bool(x), Bool(y)) => x == y,
        (Int(x), Int(y)) => x == y,
        (BigInt(x), BigInt(y)) => x == y,
        (Float(x), Float(y)) => x.to_bits() == y.to_bits(),
        (Str(x), Str(y)) => x == y,
        (Bytes(x), Bytes(y)) => x == y,
        (List(x), List(y)) | (Tuple(x), Tuple(y)) | (Set(x), Set(y)) => {
            x.len() == y.len() && x.iter().zip(y).all(|(p, q)| same_value(p, q))
        }
        (Dict(x), Dict(y)) => x.len() == y.len() && x.iter().zip(y).all(|((k1, v1), (k2, v2))| same_value(k1, k2) && same_value(v1, v2)),
        _ => false,
    }
}

impl Host {
    fn sock(&mut self, conn: ConnId) -> Option<&mut Sock> {
        self.pkg_w.socks.iter_mut().find(|s| s.uid == conn)
    }
}

impl WebHost for Host {
    fn state_message(&self) -> (String, String) {
        // klippy.py get_state_message
        let m = self.printer.state_message.clone();
        let cat = if m == kiln_config::printer::MESSAGE_READY {
            "ready"
        } else if m == kiln_config::printer::MESSAGE_STARTUP {
            "startup"
        } else if self.printer.in_shutdown_state {
            "shutdown"
        } else {
            "error"
        };
        (m, cat.into())
    }
    fn start_arg(&self, name: &str) -> PyVal {
        match name {
            "software_version" => PyVal::Str(self.gcode.software_version.clone()),
            "cpu_info" => PyVal::Str(cpu_info()),
            _ => self.printer.get_start_args().get(name).map(|v| PyVal::Str(v.clone())).unwrap_or(PyVal::None),
        }
    }
    fn host_info(&self) -> HostInfo {
        let klippy = kiln_config::modules::heaters::klippy_dir(&self.printer);
        let klipper_path = std::path::Path::new(&klippy).parent().map(|p| p.display().to_string()).unwrap_or_default();
        HostInfo {
            hostname: std::fs::read_to_string("/proc/sys/kernel/hostname").map(|s| s.trim().to_string()).unwrap_or_default(),
            klipper_path,
            python_path: std::env::current_exe().map(|p| p.display().to_string()).unwrap_or_default(),
            process_id: std::process::id() as i64,
            user_id: proc_id("Uid:"),
            group_id: proc_id("Gid:"),
        }
    }
    fn invoke_shutdown(&mut self, msg: &str) {
        // the Api is out (send's json error): after the call
        self.pkg_w.deferred_shutdown.push(msg.to_string());
    }
    fn log_info(&mut self, msg: &str) {
        log::info(msg);
    }
    fn log_exception(&mut self, msg: &str, exc: &PyExc) {
        log_exception(msg, exc);
    }
    fn set_rollover_info(&mut self, name: &str, info: Option<&str>) {
        self.pkg_w.rollover.retain(|(n, _)| n != name);
        if let Some(i) = info {
            self.pkg_w.rollover.push((name.to_string(), i.to_string()));
        }
    }
    fn gcode_help(&self) -> PyVal {
        // gcode.get_command_help: gcode_help's dict (registration order)
        let help = &self.printer.gcode.help;
        let mut out = Vec::new();
        for name in self.printer.gcode.help_order() {
            if let Some(h) = help.get(&name) {
                out.push((PyVal::Str(name), PyVal::Str(h.clone())));
            }
        }
        PyVal::Dict(out)
    }
    fn register_output_handler(&mut self) {
        self.pkg_w.output_registered = true;
    }
    fn register_query_timer(&mut self) {
        if self.pkg_w.edge.is_some() && !self.pkg_w.edge_live {
            self.pkg_w.edge_timer = true;
            return;
        }
        let t = self.reactor.register_timer("_do_query", Rc::new(query_round), kiln_reactor::NOW);
        self.pkg_w.query_timer = Some(t);
    }
    fn unregister_query_timer(&mut self) {
        self.pkg_w.edge_timer = false;
        if let Some(t) = self.pkg_w.query_timer.take() {
            self.reactor.unregister_timer(&t);
        }
    }
    fn sock_recv(&mut self, conn: ConnId, max: usize) -> Result<Vec<u8>, i32> {
        use std::io::Read;
        let Some(s) = self.sock(conn) else { return Err(crate::webhooks::conn::EBADF) };
        let mut buf = vec![0u8; max];
        match s.stream.read(&mut buf) {
            Ok(n) => {
                buf.truncate(n);
                Ok(buf)
            }
            Err(e) => Err(e.raw_os_error().unwrap_or(crate::webhooks::conn::EBADF)),
        }
    }
    fn sock_send(&mut self, conn: ConnId, data: &[u8]) -> Result<usize, i32> {
        use std::io::Write;
        let Some(s) = self.sock(conn) else { return Err(crate::webhooks::conn::EBADF) };
        if data.is_empty() {
            return Ok(0);
        }
        s.stream.write(data).map_err(|e| e.raw_os_error().unwrap_or(crate::webhooks::conn::EBADF))
    }
    fn set_fd_wake(&mut self, conn: ConnId, readable: bool, writable: bool) {
        let r = self.reactor.clone();
        if let Some(s) = self.sock(conn)
            && let Some(fd) = &s.fd
        {
            r.set_fd_wake(fd, readable, writable);
        }
    }
    fn unregister_fd(&mut self, conn: ConnId) {
        let r = self.reactor.clone();
        if let Some(s) = self.sock(conn)
            && let Some(fd) = s.fd.take()
        {
            r.unregister_fd(&fd);
        }
    }
    fn sock_close(&mut self, conn: ConnId) {
        // the socket closes when dropped
        self.pkg_w.socks.retain(|s| s.uid != conn);
    }
}

/// A new connection's uid (klippy's id(): an address; masked by the
/// oracle's compare)
pub fn new_uid(h: &mut Host) -> ConnId {
    // a live replay numbers them (live_replay.py's id())
    if let Some(n) = crate::live::replay::api_uid() {
        return n as ConnId;
    }
    h.pkg_w.next_uid += 1;
    0x7f00_0000_0000 + h.pkg_w.next_uid * 0x40
}

/// A template's Python value as a PyVal (a macro's variables, a remote
/// call's arguments)
pub fn value_to_pyval(v: &kiln_template::Value) -> Result<PyVal, String> {
    use kiln_template::Value as V;
    Ok(match v {
        V::None => PyVal::None,
        V::Bool(b) => PyVal::Bool(*b),
        V::Int(i) => PyVal::Int(*i as i128),
        V::BigInt(d) => PyVal::BigInt(d.to_string()),
        V::Float(f) => PyVal::Float(*f),
        V::Str(s) => PyVal::Str(s.to_string()),
        V::List(l) => PyVal::List(l.borrow().iter().map(value_to_pyval).collect::<Result<_, _>>()?),
        V::Tuple(t) | V::Coord(t) => PyVal::Tuple(t.iter().map(value_to_pyval).collect::<Result<_, _>>()?),
        V::Dict(d) => PyVal::Dict(
            d.borrow().entries.iter().map(|(k, x)| Ok((value_to_pyval(k)?, value_to_pyval(x)?))).collect::<Result<_, String>>()?,
        ),
        _ => return Err("kiln-host: a template value of this type in the API is not ported yet".into()),
    })
}

/// `kiln-host --api-bench ROUNDS` (after klippy:ready, before the G-code
/// file runs): one client subscribed to every object of objects/list with
/// None items (the union Moonraker subscribes for Fluidd/Mainsail and the
/// screens), then ROUNDS query rounds at 0.25 s steps of the batch clock;
/// the first round (every status in full), the steady rounds (nothing
/// changed: get_status, change detection, nothing sent) and a full
/// objects/query each round's JSON size, timed on this CPU.
pub fn api_bench(h: &mut Host, rounds: usize) -> String {
    h.pkg_w.no_cache_check = true;
    let (ksock, csock) = std::os::unix::net::UnixStream::pair().expect("socketpair");
    ksock.set_nonblocking(true).unwrap();
    csock.set_nonblocking(true).unwrap();
    let uid = new_uid(h);
    h.pkg_w.socks.push(Sock { uid, stream: ksock, fd: None });
    with_api(h, |a, h| a.server.accept(h, uid));
    let names = h.status_objects();
    let objs: Vec<(PyVal, PyVal)> = names.iter().map(|n| (PyVal::Str(n.clone()), PyVal::None)).collect();
    let req = PyVal::dict(vec![
        ("id", PyVal::Int(1)),
        ("method", PyVal::str("objects/subscribe")),
        ("params", PyVal::dict(vec![("objects", PyVal::Dict(objs)), ("response_template", PyVal::dict(vec![("method", PyVal::str("notify_status_update"))]))])),
    ]);
    let bytes = pyval::json_dumps_compact(&req).unwrap();
    let wr = WebRequest::new(uid, bytes.as_bytes()).unwrap();
    // the request as a greenlet would run it, without the reactor: the
    // subscription is made by the first round
    let o = with_api(h, |a, h| a.process_request(h, wr));
    let Outcome::Wait(w) = o else { panic!("api-bench: the subscription did not wait") };
    let read = |cs: &std::os::unix::net::UnixStream| -> usize {
        use std::io::Read;
        let mut n = 0;
        let mut buf = vec![0u8; 1 << 20];
        let mut s = cs;
        while let Ok(k) = s.read(&mut buf) {
            if k == 0 {
                break;
            }
            n += k;
        }
        n
    };
    let Wait::Query { ticket, .. } = &w else { panic!() };
    let c = h.reactor.completion::<PyVal>();
    h.pkg_w.waits.push((*ticket, c.clone(), None));
    let mut t = h.monotonic();
    let t0 = std::time::Instant::now();
    query_round(h, t);
    let msg = c.result().expect("api-bench: the first round's answer");
    with_api(h, |a, h| a.resume_query(h, w, msg));
    let first = t0.elapsed().as_secs_f64();
    let first_bytes = read(&csock);
    let mut steady = Vec::with_capacity(rounds);
    let mut sent = 0;
    for _ in 0..rounds {
        t += 0.25;
        let s = std::time::Instant::now();
        query_round(h, t);
        steady.push(s.elapsed().as_secs_f64());
        sent += read(&csock);
    }
    kiln_py::sort_by(&mut steady, |a, b| a.partial_cmp(b).unwrap());
    let avg = steady.iter().sum::<f64>() / steady.len().max(1) as f64;
    let max = steady.last().copied().unwrap_or(0.);
    let med = steady.get(steady.len() / 2).copied().unwrap_or(0.);
    // json.dumps of the full answer (the encoder alone)
    let full = {
        let st: Vec<(PyVal, PyVal)> = names
            .iter()
            .filter_map(|n| StatusSource::get_status(h, n, t).map(|v| (PyVal::Str(n.clone()), (*v).clone())))
            .collect();
        PyVal::Dict(st)
    };
    let s = std::time::Instant::now();
    let mut enc = 0;
    for _ in 0..rounds.max(1) {
        enc = pyval::json_dumps_compact(&full).unwrap().len();
    }
    let t_enc = s.elapsed().as_secs_f64() / rounds.max(1) as f64;
    // the costliest get_status calls
    let mut per: Vec<(f64, String)> = names
        .iter()
        .map(|n| {
            let s = std::time::Instant::now();
            for _ in 0..20 {
                StatusSource::get_status(h, n, t);
            }
            (s.elapsed().as_secs_f64() / 20., n.clone())
        })
        .collect();
    let all: f64 = per.iter().map(|(t, _)| t).sum();
    kiln_py::sort_by(&mut per, |a, b| b.0.partial_cmp(&a.0).unwrap());
    let top: Vec<String> = per.iter().take(5).map(|(t, n)| format!("{n} {:.3} ms", t * 1e3)).collect();
    format!(
        "api-bench: {} objects subscribed (None items); first round {:.3} ms ({} bytes sent); {} steady rounds: median {:.3} ms, mean {:.3} ms, max {:.3} ms ({} bytes sent); json.dumps of every status {:.3} ms ({} bytes); every get_status once {:.3} ms; costliest get_status: {}",
        names.len(),
        first * 1e3,
        first_bytes,
        rounds,
        med * 1e3,
        avg * 1e3,
        max * 1e3,
        sent,
        t_enc * 1e3,
        enc,
        all * 1e3,
        top.join(", ")
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn paths(api: &Api) -> Vec<String> {
        api.endpoint_paths().into_iter().map(String::from).collect()
    }

    // motion_report.DumpTrapQ registers at klippy:connect: not before,
    // once after, in _connect's order
    #[test]
    fn dump_trapq_after_connect() {
        let mut api = Api::new();
        let mut done = false;
        sync_trapq_endpoints(&mut api, &mut done, &[]);
        assert!(!done);
        assert!(!paths(&api).iter().any(|p| p == "motion_report/dump_trapq"));
        let names = ["toolhead".to_string(), "extruder".to_string(), "manual_stepper ifs_feeder".to_string()];
        sync_trapq_endpoints(&mut api, &mut done, &names);
        assert!(done);
        assert_eq!(paths(&api).last().map(String::as_str), Some("motion_report/dump_trapq"));
        // a second call registers nothing again (a value twice would panic)
        sync_trapq_endpoints(&mut api, &mut done, &names);
        assert_eq!(api.mux_values("motion_report/dump_trapq"), vec!["toolhead", "extruder", "manual_stepper ifs_feeder"]);
    }
}
