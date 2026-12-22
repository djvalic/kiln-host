//! klippy's webhooks.py (the API server's request side) without the fd
//! and timer side: WebRequest (`request`), ClientConnection's framing and
//! ServerSocket's client table (`conn`), WebHooks' endpoints, GCodeHelper
//! and QueryStatusHelper (`query`), over a `WebHost` trait (stage 6 W,
//! part 1). The socket fds, kiln-reactor's callbacks and timers and the
//! printer objects are the host's (part 2).
//!
//! The requests that wait in klippy (objects/query and objects/subscribe
//! on complete.wait(), gcode/* on the G-code mutex, a module's endpoint)
//! come back from `Api::process_request` as a `Wait`, so the caller holds
//! no borrow of the Api while it waits; `Api::resume` finishes them.
//! Everything else runs to the response as _process_request does.

pub mod conn;
pub mod query;
pub mod request;

use crate::pyval::{self, PyExc, PyVal};
use conn::Server;
use query::{QueryOut, QueryStatusHelper, StatusSource, Ticket};
use request::{dict_set, WebRequest};

/// A connection: klippy's `id(conn)` (ClientConnection.uid)
pub type ConnId = u64;

/// What a request handler raised
#[derive(Clone, Debug, PartialEq)]
pub enum WebErr {
    /// gcode.CommandError (WebRequestError is one): the error response
    Command(String),
    /// any other exception: "Internal Error on WebRequest", a shutdown
    Internal(PyExc),
}

/// info's host fields (socket.gethostname(), the klipper dir,
/// sys.executable, os.getpid(), os.getuid(), os.getgid())
#[derive(Clone, Debug)]
pub struct HostInfo {
    pub hostname: String,
    pub klipper_path: String,
    pub python_path: String,
    pub process_id: i64,
    pub user_id: i64,
    pub group_id: i64,
}

/// What webhooks.py reaches outside itself
pub trait WebHost: StatusSource {
    /// printer.get_state_message(): (message, state)
    fn state_message(&self) -> (String, String);
    /// printer.get_start_args().get(name) (None if absent)
    fn start_arg(&self, name: &str) -> PyVal;
    fn host_info(&self) -> HostInfo;
    /// printer.invoke_shutdown(msg) (called with the Api borrowed: the
    /// host defers what needs the Api, e.g. `Api::analyze_shutdown`)
    fn invoke_shutdown(&mut self, msg: &str);
    /// logging.info
    fn log_info(&mut self, msg: &str);
    /// logging.exception(msg) with the exception that is handled
    fn log_exception(&mut self, msg: &str, exc: &PyExc);
    /// printer.set_rollover_info(name, info, log=False)
    fn set_rollover_info(&mut self, name: &str, info: Option<&str>);
    /// gcode.get_command_help()
    fn gcode_help(&self) -> PyVal;
    /// gcode.register_output_handler(GCodeHelper._output_callback), once
    fn register_output_handler(&mut self);
    /// the query timer: register_timer(_do_query, NOW) / unregister_timer
    fn register_query_timer(&mut self);
    fn unregister_query_timer(&mut self);
    /// the connection's socket and fd handle
    fn sock_recv(&mut self, conn: ConnId, max: usize) -> Result<Vec<u8>, i32>;
    fn sock_send(&mut self, conn: ConnId, data: &[u8]) -> Result<usize, i32>;
    fn set_fd_wake(&mut self, conn: ConnId, readable: bool, writable: bool);
    fn unregister_fd(&mut self, conn: ConnId);
    fn sock_close(&mut self, conn: ConnId);
}

/// An endpoint's handler (register_endpoint's callback)
#[derive(Clone, Debug, PartialEq)]
pub enum Endpoint {
    ListEndpoints,
    Info,
    EmergencyStop,
    RegisterRemoteMethod,
    GcodeHelp,
    GcodeScript,
    GcodeRestart,
    GcodeFirmwareRestart,
    GcodeSubscribeOutput,
    ObjectsList,
    ObjectsQuery,
    ObjectsSubscribe,
    /// _handle_mux
    Mux,
    /// a module's handler, by the name its host gave it
    Module(String),
}

/// A request waiting outside the Api (see the module doc)
#[derive(Debug)]
pub enum Wait {
    /// complete.wait() in _handle_query; `Api::resume_query` after the
    /// round that completed the ticket
    Query { req: WebRequest, ticket: Ticket },
    /// gcode.run_script(script) (gcode/script, restart, firmware_restart);
    /// `hand`: gcode/script's (ad5x_envelope's wrapper runs it line by
    /// line)
    Script { req: WebRequest, script: String, hand: bool },
    /// a module's endpoint handler
    Module { req: WebRequest, handler: String },
    /// printer.invoke_shutdown(msg) (emergency_stop, or after an internal
    /// error, its error answer already set), then the answer: `resume`
    /// with Ok after the shutdown. Outside the Api, as the shutdown's
    /// handlers reach the Api (the request logs, the output to the
    /// subscribers).
    Shutdown { req: WebRequest, msg: String },
}

pub enum Outcome {
    Done,
    Wait(Wait),
}

/// webhooks.py's state: WebHooks, ServerSocket's clients, GCodeHelper,
/// QueryStatusHelper (add_early_printer_objects)
pub struct Api {
    endpoints: Vec<(String, Endpoint)>,
    /// path -> (key, [(value, handler)])
    mux_endpoints: Vec<(String, (String, Vec<(PyVal, String)>))>,
    /// method -> [(conn, template)]
    remote_methods: Vec<(String, Vec<(ConnId, PyVal)>)>,
    pub server: Server,
    /// GCodeHelper: output subscriptions (conn -> template)
    output_clients: Vec<(ConnId, PyVal)>,
    is_output_registered: bool,
    pub query: QueryStatusHelper,
    /// queries completed by a round, in completion order
    completed: Vec<(Ticket, PyVal)>,
}

impl Default for Api {
    fn default() -> Self {
        Self::new()
    }
}

impl Api {
    /// WebHooks.__init__, GCodeHelper.__init__, QueryStatusHelper.__init__
    pub fn new() -> Api {
        let mut a = Api {
            endpoints: vec![("list_endpoints".into(), Endpoint::ListEndpoints)],
            mux_endpoints: Vec::new(),
            remote_methods: Vec::new(),
            server: Server::default(),
            output_clients: Vec::new(),
            is_output_registered: false,
            query: QueryStatusHelper::default(),
            completed: Vec::new(),
        };
        use Endpoint::*;
        for (path, e) in [
            ("info", Info),
            ("emergency_stop", EmergencyStop),
            ("register_remote_method", RegisterRemoteMethod),
            ("gcode/help", GcodeHelp),
            ("gcode/script", GcodeScript),
            ("gcode/restart", GcodeRestart),
            ("gcode/firmware_restart", GcodeFirmwareRestart),
            ("gcode/subscribe_output", GcodeSubscribeOutput),
            ("objects/list", ObjectsList),
            ("objects/query", ObjectsQuery),
            ("objects/subscribe", ObjectsSubscribe),
        ] {
            a.register_endpoint(path, e).unwrap();
        }
        a
    }

    /// The registered paths, in registration order (list_endpoints)
    #[cfg(test)]
    pub fn endpoint_paths(&self) -> Vec<&str> {
        self.endpoints.iter().map(|(p, _)| p.as_str()).collect()
    }

    /// A mux endpoint's values as str(), in registration order
    #[cfg(test)]
    pub fn mux_values(&self, path: &str) -> Vec<String> {
        self.mux_endpoints
            .iter()
            .find(|(p, _)| p == path)
            .map(|(_, (_, vs))| vs.iter().map(|(v, _)| pyval::str_of(v)).collect())
            .unwrap_or_default()
    }

    /// register_endpoint (a WebRequestError for a path taken)
    pub fn register_endpoint(&mut self, path: &str, cb: Endpoint) -> Result<(), String> {
        if self.endpoints.iter().any(|(p, _)| p == path) {
            return Err("Path already registered to an endpoint".into());
        }
        self.endpoints.push((path.to_string(), cb));
        Ok(())
    }

    /// register_mux_endpoint (Err: the config_error's text)
    pub fn register_mux_endpoint(&mut self, path: &str, key: &str, value: PyVal, handler: &str) -> Result<(), String> {
        if !self.mux_endpoints.iter().any(|(p, _)| p == path) {
            self.register_endpoint(path, Endpoint::Mux)?;
            self.mux_endpoints.push((path.to_string(), (key.to_string(), Vec::new())));
        }
        let (_, (prev_key, prev_values)) = self.mux_endpoints.iter_mut().find(|(p, _)| p == path).unwrap();
        if prev_key != key {
            return Err(format!(
                "mux endpoint {} {} {} may have only one key ({})",
                path,
                key,
                pyval::str_of(&value),
                prev_key
            ));
        }
        if prev_values.iter().any(|(v, _)| v.py_eq_bool(&value)) {
            let d = PyVal::Dict(prev_values.iter().map(|(v, h)| (v.clone(), PyVal::Str(format!("<{h}>")))).collect());
            return Err(format!(
                "mux endpoint {} {} {} already registered ({})",
                path,
                key,
                pyval::str_of(&value),
                pyval::repr(&d)
            ));
        }
        prev_values.push((value, handler.to_string()));
        Ok(())
    }

    pub fn endpoints(&self) -> impl Iterator<Item = &str> {
        self.endpoints.iter().map(|(p, _)| p.as_str())
    }

    /// get_callback
    fn get_callback(&self, host: &mut dyn WebHost, path: &str) -> Result<Endpoint, WebErr> {
        match self.endpoints.iter().find(|(p, _)| p == path) {
            Some((_, cb)) => Ok(cb.clone()),
            None => {
                let msg = format!("webhooks: No registered callback for path '{path}'");
                host.log_info(&msg);
                Err(WebErr::Command(msg))
            }
        }
    }

    /// webhooks.get_status
    pub fn get_status(host: &dyn WebHost) -> PyVal {
        let (state_message, state) = host.state_message();
        PyVal::dict(vec![("state", PyVal::Str(state)), ("state_message", PyVal::Str(state_message))])
    }

    /// WebHooks.stats (ServerSocket.stats)
    pub fn stats(&mut self, host: &mut dyn WebHost) -> (bool, String) {
        self.server.stats(host)
    }

    /// ServerSocket._handle_analyze_shutdown
    pub fn analyze_shutdown(&self, host: &mut dyn WebHost) {
        self.server.dump_request_logs(host);
    }

    /// ClientConnection.send: json_dumps (an error is "json encoding
    /// error" and a shutdown), the buffer, _do_send unless blocking
    pub fn send(&mut self, host: &mut dyn WebHost, conn: ConnId, data: &PyVal) {
        let jmsg = match pyval::json_dumps_compact(data) {
            Ok(j) => j,
            Err(e) => {
                let msg = format!("json encoding error: {}", e.msg);
                host.log_exception(&msg, &e);
                host.invoke_shutdown(&msg);
                return;
            }
        };
        let Some(c) = self.server.get_mut(conn) else { return };
        if c.queue(jmsg.as_bytes()) {
            self.server.do_send(host, conn);
        }
    }

    /// _process_request up to the handler's first wait
    pub fn process_request(&mut self, host: &mut dyn WebHost, mut wr: WebRequest) -> Outcome {
        match self.call(host, &mut wr) {
            Ok(Some(w)) => Outcome::Wait(w(wr)),
            Ok(None) => self.finish(host, wr, Ok(())),
            Err(e) => self.finish(host, wr, Err(e)),
        }
    }

    /// the rest of _process_request: the error response (and the
    /// shutdown for an internal error), finish, send
    pub fn finish(&mut self, host: &mut dyn WebHost, mut wr: WebRequest, result: Result<(), WebErr>) -> Outcome {
        match result {
            Ok(()) => {}
            Err(WebErr::Command(m)) => wr.set_error(&m),
            Err(WebErr::Internal(e)) => {
                let msg = format!("Internal Error on WebRequest: {}", wr.get_method());
                host.log_exception(&msg, &e);
                wr.set_error(&e.msg);
                return Outcome::Wait(Wait::Shutdown { req: wr, msg });
            }
        }
        self.finish_send(host, wr);
        Outcome::Done
    }

    /// _process_request's end: finish() and the answer sent
    fn finish_send(&mut self, host: &mut dyn WebHost, mut wr: WebRequest) {
        if let Some(result) = wr.finish() {
            let conn = wr.conn;
            self.send(host, conn, &result);
        }
    }

    /// A finished Script or Module wait (the script's or handler's result)
    pub fn resume(&mut self, host: &mut dyn WebHost, wait: Wait, result: Result<(), WebErr>) -> Outcome {
        match wait {
            Wait::Script { req, .. } | Wait::Module { req, .. } => self.finish(host, req, result),
            Wait::Shutdown { req, .. } => {
                self.finish_send(host, req);
                Outcome::Done
            }
            Wait::Query { .. } => panic!("resume_query for a query"),
        }
    }

    /// The queries the last round completed, in order (their greenlets
    /// woken): each goes to `resume_query`
    pub fn take_completed(&mut self) -> Vec<(Ticket, PyVal)> {
        std::mem::take(&mut self.completed)
    }

    /// _handle_query after complete.wait()
    pub fn resume_query(&mut self, host: &mut dyn WebHost, wait: Wait, msg: PyVal) -> Outcome {
        let Wait::Query { mut req, ticket } = wait else { panic!("not a query") };
        let r = self.query.finish_query(&mut req, ticket, msg);
        self.finish(host, req, r)
    }

    /// The query timer's callback (_do_query): the subscribed clients'
    /// sends now, the queries' results kept for `take_completed`; the
    /// next waketime (NEVER: the timer was unregistered)
    pub fn do_query(&mut self, host: &mut dyn WebHost, eventtime: f64) -> f64 {
        let open: Vec<ConnId> = self.server.clients.iter().map(|c| c.uid).collect();
        let (out, next) = self.query.do_query(host, &|c| !open.contains(&c), eventtime);
        for o in out {
            match o {
                QueryOut::Send(conn, data) => self.send(host, conn, &data),
                QueryOut::Complete(t, data) => self.completed.push((t, data)),
            }
        }
        if next == query::NEVER {
            host.unregister_query_timer();
        }
        next
    }

    /// GCodeHelper._output_callback (a G-code response)
    pub fn gcode_output(&mut self, host: &mut dyn WebHost, msg: &str) {
        let clients = self.output_clients.clone();
        for (cconn, template) in clients {
            if self.server.is_closed(cconn) {
                self.output_clients.retain(|(c, _)| *c != cconn);
                continue;
            }
            let PyVal::Dict(mut tmp) = template else { unreachable!() };
            dict_set(&mut tmp, PyVal::str("params"), PyVal::dict(vec![("response", PyVal::str(msg))]));
            self.send(host, cconn, &PyVal::Dict(tmp));
        }
    }

    /// WebHooks.call_remote_method(method, **kwargs) (Err: the
    /// command_error's text)
    pub fn call_remote_method(&mut self, host: &mut dyn WebHost, method: &str, kwargs: PyVal) -> Result<(), String> {
        let Some(i) = self.remote_methods.iter().position(|(m, _)| m == method) else {
            return Err(format!("Remote method '{method}' not registered"));
        };
        let conn_map = self.remote_methods[i].1.clone();
        let mut valid = Vec::new();
        for (conn, template) in conn_map {
            if !self.server.is_closed(conn) {
                valid.push((conn, template.clone()));
                let mut out = vec![(PyVal::str("params"), kwargs.clone())];
                if let PyVal::Dict(t) = &template {
                    for (k, v) in t {
                        dict_set(&mut out, k.clone(), v.clone());
                    }
                }
                self.send(host, conn, &PyVal::Dict(out));
            }
        }
        if valid.is_empty() {
            self.remote_methods.remove(i);
            return Err(format!("No active connections for method '{method}'"));
        }
        self.remote_methods[i].1 = valid;
        Ok(())
    }

    /// get_callback and the handler, up to a wait (Some: the wait to make
    /// with the request)
    #[allow(clippy::type_complexity)]
    fn call(&mut self, host: &mut dyn WebHost, wr: &mut WebRequest) -> Result<Option<Box<dyn FnOnce(WebRequest) -> Wait>>, WebErr> {
        let mut cb = self.get_callback(host, wr.get_method())?;
        if cb == Endpoint::Mux {
            cb = self.handle_mux(wr)?;
        }
        match cb {
            Endpoint::ListEndpoints => {
                let eps = self.endpoints.iter().map(|(p, _)| PyVal::Str(p.clone())).collect();
                wr.send(PyVal::dict(vec![("endpoints", PyVal::List(eps))]))?;
            }
            Endpoint::Info => self.handle_info(host, wr)?,
            Endpoint::EmergencyStop => {
                return Ok(Some(Box::new(|req| Wait::Shutdown { req, msg: "Shutdown due to webhooks request".into() })));
            }
            Endpoint::RegisterRemoteMethod => {
                let template = wr.get_dict("response_template", None)?;
                let PyVal::Str(method) = wr.get_str("remote_method", None)? else { unreachable!() };
                let conn = wr.get_client_connection();
                host.log_info(&format!(
                    "webhooks: registering remote method '{method}' for connection id: {conn}"
                ));
                match self.remote_methods.iter_mut().find(|(m, _)| *m == method) {
                    Some((_, conns)) => match conns.iter_mut().find(|(c, _)| *c == conn) {
                        Some(e) => e.1 = template,
                        None => conns.push((conn, template)),
                    },
                    None => self.remote_methods.push((method, vec![(conn, template)])),
                }
            }
            Endpoint::GcodeHelp => wr.send(host.gcode_help())?,
            Endpoint::GcodeScript => {
                let PyVal::Str(script) = wr.get_str("script", None)? else { unreachable!() };
                return Ok(Some(Box::new(move |req| Wait::Script { req, script, hand: true })));
            }
            Endpoint::GcodeRestart => {
                return Ok(Some(Box::new(|req| Wait::Script { req, script: "restart".into(), hand: false })));
            }
            Endpoint::GcodeFirmwareRestart => {
                return Ok(Some(Box::new(|req| Wait::Script { req, script: "firmware_restart".into(), hand: false })));
            }
            Endpoint::GcodeSubscribeOutput => {
                let cconn = wr.get_client_connection();
                let template = wr.get_dict("response_template", Some(PyVal::Dict(Vec::new())))?;
                match self.output_clients.iter_mut().find(|(c, _)| *c == cconn) {
                    Some(e) => e.1 = template,
                    None => self.output_clients.push((cconn, template)),
                }
                if !self.is_output_registered {
                    host.register_output_handler();
                    self.is_output_registered = true;
                }
            }
            Endpoint::ObjectsList => self.query.handle_list(host, wr)?,
            Endpoint::ObjectsQuery | Endpoint::ObjectsSubscribe => {
                let st = self.query.handle_query(wr, cb == Endpoint::ObjectsSubscribe)?;
                if st.register_timer {
                    host.register_query_timer();
                }
                let ticket = st.ticket;
                return Ok(Some(Box::new(move |req| Wait::Query { req, ticket })));
            }
            Endpoint::Module(handler) => {
                return Ok(Some(Box::new(move |req| Wait::Module { req, handler })));
            }
            Endpoint::Mux => unreachable!(),
        }
        Ok(None)
    }

    /// _handle_mux: the handler for the request's key value
    fn handle_mux(&self, wr: &WebRequest) -> Result<Endpoint, WebErr> {
        let (_, (key, values)) = self.mux_endpoints.iter().find(|(p, _)| p == wr.get_method()).unwrap();
        let key_param = if values.iter().any(|(v, _)| matches!(v, PyVal::None)) {
            wr.get(key, Some(PyVal::None), None)?
        } else {
            wr.get(key, None, None)?
        };
        if !key_param.is_hashable() {
            // `key_param not in values` hashes it (Python 3.14's text)
            let t = pyval::type_name(&key_param);
            return Err(WebErr::Internal(PyExc::new(
                "TypeError",
                format!("cannot use '{t}' as a dict key (unhashable type: '{t}')"),
            )));
        }
        match values.iter().find(|(v, _)| v.py_eq_bool(&key_param)) {
            Some((_, h)) => Ok(Endpoint::Module(h.clone())),
            None => Err(WebErr::Command(format!(
                "The value '{}' is not valid for {}",
                pyval::str_of(&key_param),
                key
            ))),
        }
    }

    /// _handle_info_request
    fn handle_info(&mut self, host: &mut dyn WebHost, wr: &mut WebRequest) -> Result<(), WebErr> {
        let client_info = wr.get_dict("client_info", Some(PyVal::None))?;
        if !matches!(client_info, PyVal::None) {
            conn::set_client_info(host, wr.get_client_connection(), Some(&client_info), None);
        }
        let (state_message, state) = host.state_message();
        let hi = host.host_info();
        let mut response = vec![
            ("state", PyVal::Str(state)),
            ("state_message", PyVal::Str(state_message)),
            ("hostname", PyVal::Str(hi.hostname)),
            ("klipper_path", PyVal::Str(hi.klipper_path)),
            ("python_path", PyVal::Str(hi.python_path)),
            ("process_id", PyVal::Int(hi.process_id as i128)),
            ("user_id", PyVal::Int(hi.user_id as i128)),
            ("group_id", PyVal::Int(hi.group_id as i128)),
        ];
        for sa in ["log_file", "config_file", "software_version", "cpu_info"] {
            response.push((sa, host.start_arg(sa)));
        }
        wr.send(PyVal::dict(response))
    }
}

#[cfg(test)]
mod tests {
    use super::conn::ClientConnection;
    use super::query::{QueryOut, QueryStatusHelper, StatusSource, NEVER};
    use super::request::{PyType, WebRequest};
    use super::*;
    use std::rc::Rc;

    fn wr(s: &str) -> Result<WebRequest, PyExc> {
        WebRequest::new(7, s.as_bytes())
    }

    #[test]
    fn web_request() {
        assert_eq!(wr("[1]").unwrap_err().text(), "ValueError: Not a top-level dictionary");
        assert_eq!(wr("{\"id\":1}").unwrap_err().text(), "ValueError: Invalid request type");
        assert_eq!(wr("{\"method\":\"x\",\"params\":[]}").unwrap_err().text(), "ValueError: Invalid request type");
        assert!(wr("{\"id\":1,").unwrap_err().ty.ends_with("JSONDecodeError"));
        let mut r = wr("{\"id\":[1,2.0],\"method\":\"m\",\"params\":{\"b\":true,\"i\":3,\"f\":2.5,\"s\":\"x\"}}").unwrap();
        // a bool is not an int; a default is not type-checked
        assert_eq!(r.get_int("b", None).unwrap_err(), WebErr::Command("Invalid Argument Type [b]".into()));
        assert_eq!(pyval::repr(&r.get_int("i", None).unwrap()), "3");
        assert_eq!(pyval::repr(&r.get_int("nope", Some(PyVal::str("d"))).unwrap()), "'d'");
        assert_eq!(r.get_float("i", None), Ok(3.0));
        assert_eq!(r.get_float("b", None), Err(WebErr::Command("Invalid Argument Type [b]".into())));
        assert_eq!(r.get("nope", None, None).unwrap_err(), WebErr::Command("Missing Argument [nope]".into()));
        assert_eq!(r.get("s", None, Some(&[PyType::Dict])).unwrap_err(), WebErr::Command("Invalid Argument Type [s]".into()));
        r.send(PyVal::Int(1)).unwrap();
        assert_eq!(r.send(PyVal::Int(2)), Err(WebErr::Command("Multiple calls to send not allowed".into())));
        let f = r.finish().unwrap();
        assert_eq!(pyval::json_dumps_compact(&f).unwrap(), "{\"id\":[1,2.0],\"result\":1}");
        let mut r = wr("{\"id\":null,\"method\":\"m\"}").unwrap();
        assert!(r.finish().is_none());
        let mut r = wr("{\"id\":\"x\",\"method\":\"m\"}").unwrap();
        r.set_error("boom");
        assert_eq!(
            pyval::json_dumps_compact(&r.finish().unwrap()).unwrap(),
            "{\"id\":\"x\",\"error\":{\"error\":\"WebRequestError\",\"message\":\"boom\"}}"
        );
    }

    #[derive(Default)]
    struct H {
        log: Vec<String>,
        status: Vec<(String, Rc<PyVal>)>,
    }
    impl StatusSource for H {
        fn status_objects(&self) -> Vec<String> {
            self.status.iter().map(|(n, _)| n.clone()).collect()
        }
        fn get_status(&mut self, name: &str, _e: f64) -> Option<Rc<PyVal>> {
            self.log.push(format!("get_status {name}"));
            self.status.iter().find(|(n, _)| n == name).map(|(_, s)| s.clone())
        }
    }
    impl WebHost for H {
        fn state_message(&self) -> (String, String) {
            ("Printer is ready".into(), "ready".into())
        }
        fn start_arg(&self, _n: &str) -> PyVal {
            PyVal::None
        }
        fn host_info(&self) -> HostInfo {
            HostInfo {
                hostname: "h".into(),
                klipper_path: "/k".into(),
                python_path: "/p".into(),
                process_id: 1,
                user_id: 2,
                group_id: 3,
            }
        }
        fn invoke_shutdown(&mut self, msg: &str) {
            self.log.push(format!("shutdown {msg}"));
        }
        fn log_info(&mut self, msg: &str) {
            self.log.push(msg.to_string());
        }
        fn log_exception(&mut self, msg: &str, exc: &PyExc) {
            self.log.push(format!("{msg} / {}", exc.text()));
        }
        fn set_rollover_info(&mut self, _n: &str, _i: Option<&str>) {}
        fn gcode_help(&self) -> PyVal {
            PyVal::Dict(Vec::new())
        }
        fn register_output_handler(&mut self) {}
        fn register_query_timer(&mut self) {}
        fn unregister_query_timer(&mut self) {}
        fn sock_recv(&mut self, _c: ConnId, _m: usize) -> Result<Vec<u8>, i32> {
            Ok(Vec::new())
        }
        fn sock_send(&mut self, _c: ConnId, d: &[u8]) -> Result<usize, i32> {
            self.log.push(format!("sent {}", String::from_utf8_lossy(d)));
            Ok(d.len())
        }
        fn set_fd_wake(&mut self, _c: ConnId, _r: bool, _w: bool) {}
        fn unregister_fd(&mut self, _c: ConnId) {}
        fn sock_close(&mut self, _c: ConnId) {}
    }

    #[test]
    fn framing_and_request_log() {
        let mut h = H::default();
        let mut c = ClientConnection::new(5, &mut h);
        assert!(c.received(&mut h, b"{\"id\":1,\"met", 1.0).is_empty());
        let reqs = c.received(&mut h, b"hod\":\"info\"}\x03[\x03{\"id\":2,\"method\":\"x\"}\x03{\"id\"", 2.0);
        assert_eq!(reqs.len(), 2);
        assert_eq!(reqs[0].id.py_eq(&PyVal::Int(1)), true);
        assert!(h.log.last().unwrap().starts_with("webhooks: Error decoding Server Request b'['"));
        for i in 0..25 {
            c.received(&mut h, format!("{{\"id\":{i}}}\x03").as_bytes(), 3.0 + i as f64 / 8.);
        }
        c.dump_request_log(&mut h);
        let dump = h.log.last().unwrap();
        assert!(dump.starts_with("Dumping 20 requests for client 5\nReceived 3.625000: b'{\"id\":5}'"), "{dump}");
        // partial sends: blocking at the first short write, unblocked when the buffer empties
        assert!(c.queue(b"abc"));
        assert_eq!(c.sent(1), Some((false, true)));
        assert!(!c.queue(b"d"));
        assert_eq!(c.send_buffer(), b"bc\x03d\x03");
        assert_eq!(c.sent(2), None);
        assert_eq!(c.sent(3), Some((true, false)));
        assert!(c.send_buffer().is_empty());
    }

    /// Klipper v0.14's _do_query, against CPython running webhooks.py at
    /// 9ef7a5b01 with the same statuses and requests (NaNs made by
    /// float(), each its own object): the output lines below are its
    #[test]
    fn query_changes_python_ne() {
        let mut h = H::default();
        let js = |s: &str| Rc::new(pyval::json_loads_str(s).unwrap());
        let dumps = |m: &PyVal| pyval::json_dumps_compact(m).unwrap();
        let same = js("{\"l\":[NaN],\"n\":NaN,\"i\":1}");
        h.status.push(("o".into(), same.clone()));
        h.status.push(("p".into(), js("{\"a\":1,\"b\":2}")));
        let mut q = QueryStatusHelper::default();
        let sub = |c: ConnId, objs: &str, tmpl: &str| {
            WebRequest::new(c, format!("{{\"id\":{c},\"method\":\"objects/subscribe\",\"params\":{{\"objects\":{objs}{tmpl}}}}}").as_bytes()).unwrap()
        };
        let mut reqs = vec![
            sub(7, "{\"o\":null}", ""),
            sub(8, "{\"p\":[\"b\",\"zz\"],\"o\":[\"n\",\"new\",\"zz\"]}", ",\"response_template\":{\"id\":8}"),
            sub(9, "{\"p\":null}", ""),
        ];
        let mut tickets = Vec::new();
        for (i, r) in reqs.iter().enumerate() {
            let st = q.handle_query(r, true).unwrap();
            assert_eq!(st.register_timer, i == 0);
            tickets.push(st.ticket);
        }
        // round 1: the three requests' results; then subscribed
        let (out, next) = q.do_query(&mut h, &|_| false, 1.0);
        assert_eq!(next, 1.25);
        let want = [
            "{\"eventtime\":1.0,\"status\":{\"o\":{\"l\":[NaN],\"n\":NaN,\"i\":1}}}",
            "{\"eventtime\":1.0,\"status\":{\"p\":{\"b\":2,\"zz\":null},\"o\":{\"n\":NaN,\"new\":null,\"zz\":null}}}",
            "{\"eventtime\":1.0,\"status\":{\"p\":{\"a\":1,\"b\":2}}}",
        ];
        assert_eq!(out.len(), 3);
        for ((o, w), (r, t)) in out.iter().zip(want).zip(reqs.iter_mut().zip(&tickets)) {
            let QueryOut::Complete(ot, msg) = o else { panic!("{o:?}") };
            assert_eq!((ot, dumps(msg).as_str()), (t, w));
            q.finish_query(r, *t, msg.clone()).unwrap();
        }
        assert_eq!(h.log, ["get_status o", "get_status p"]);
        // round 2: the same object again, its NaN itself: nothing
        h.log.clear();
        h.status[0].1 = same.clone();
        let (out, _) = q.do_query(&mut h, &|_| false, 1.25);
        assert!(out.is_empty(), "{out:?}");
        // round 3: another object with a new field (an all-fields
        // subscription gets it), 1 == 1.0; a query of p first
        h.log.clear();
        h.status[0].1 = js("{\"l\":[NaN],\"n\":1.5,\"i\":1.0,\"new\":1}");
        let r4 = wr("{\"id\":4,\"method\":\"objects/query\",\"params\":{\"objects\":{\"p\":[\"a\",\"x\"]}}}").unwrap();
        let st = q.handle_query(&r4, false).unwrap();
        let (out, next) = q.do_query(&mut h, &|_| false, 1.5);
        assert_eq!(next, 1.75);
        assert_eq!(h.log, ["get_status p", "get_status o"]);
        let got: Vec<String> = out.iter().map(|o| match o {
            QueryOut::Complete(t, m) => format!("complete {} {}", if *t == st.ticket { 4 } else { 0 }, dumps(m)),
            QueryOut::Send(c, m) => format!("send {c} {}", dumps(m)),
        }).collect();
        assert_eq!(got, [
            "complete 4 {\"eventtime\":1.5,\"status\":{\"p\":{\"a\":1,\"x\":null}}}",
            "send 7 {\"params\":{\"eventtime\":1.5,\"status\":{\"o\":{\"l\":[NaN],\"n\":1.5,\"new\":1}}}}",
            "send 8 {\"id\":8,\"params\":{\"eventtime\":1.5,\"status\":{\"o\":{\"n\":1.5,\"new\":1}}}}",
        ]);
        // round 4: fields gone are None; client 9 closed: still queried,
        // then dropped
        h.log.clear();
        h.status[0].1 = js("{\"n\":1.5,\"l\":[2]}");
        h.status[1].1 = js("{\"b\":3,\"a\":1}");
        let (out, next) = q.do_query(&mut h, &|c| c == 9, 1.75);
        assert_eq!(next, 2.0);
        assert_eq!(h.log, ["get_status o", "get_status p"]);
        let got: Vec<String> = out.iter().map(|o| match o {
            QueryOut::Send(c, m) => format!("send {c} {}", dumps(m)),
            o => panic!("{o:?}"),
        }).collect();
        assert_eq!(got, [
            "send 7 {\"params\":{\"eventtime\":1.75,\"status\":{\"o\":{\"l\":[2],\"i\":null,\"new\":null}}}}",
            "send 8 {\"id\":8,\"params\":{\"eventtime\":1.75,\"status\":{\"o\":{\"new\":null},\"p\":{\"b\":3}}}}",
        ]);
        // round 5: the last clients closed: queried once more, dropped;
        // round 6: nothing to query, NEVER
        let (out, next) = q.do_query(&mut h, &|_| true, 2.0);
        assert!(out.is_empty());
        assert_eq!(next, 2.25);
        assert!(q.timer_active);
        let (out, next) = q.do_query(&mut h, &|_| true, 2.25);
        assert!(out.is_empty());
        assert_eq!(next, NEVER);
        assert!(!q.timer_active);
    }
}
