//! Port of klippy/serialhdl.py (Kiln's patched copy): `SerialReader`
//! (connect, identify, response dispatch, notifications, stats, debug
//! dumps) and `SerialRetryCommand`.
//!
//! The waits (identify, `raw_send_wait_ack`, the retries, the 5 s between
//! connect tries) go through the caller's `Wait` (wait.rs): kiln-host's
//! reactor, or the calling thread for kiln-link and batch mode (the
//! methods without `_w`). Response handlers run on this reader's dispatch
//! thread, as in klippy (`_bg_thread`), under the handler lock; a response
//! registered with `register_delivery` instead goes, in order, into a
//! `DeliveryQueue` that the caller's reactor drains (one wake per batch of
//! messages read), after an optional hook that runs on the dispatch thread
//! (the 32-bit clock extension, as klippy's handlers do it there).
//!
//! Kiln patch 0001 (SERIAL_RS485_TDD, the IFS's half duplex): the receive
//! window, `last_rx_time`/`last_tx_time` and `_tdd_poll_event`
//! (`tdd_poll_event`; the caller's reactor runs it as a timer every 20 ms).
//!
//! A scripted session (`set_script`, the live replay of
//! tools/edge-oracle/live-replay; no thread): the connect loads the
//! dictionary from a file, `raw_send` / `raw_send_wait_ack` hand each
//! message to a hook (with the ack to complete), board messages are
//! injected with `script_parse` + `script_deliver` (trdispatch's fast
//! readers first, then the handlers or the delivery queue, as
//! `_bg_thread`), and the serialqueue only writes the step stream to a
//! file at batch mode's clock estimate (what steppersync gives it). The
//! threaded session is unchanged.
//!
//! Not ported: CAN (`connect_canbus`).

use std::collections::HashMap;
use std::os::fd::RawFd;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, RwLock};
use std::thread::JoinHandle;
use std::time::Duration;

use kiln_proto::message::Kind;
use kiln_proto::{MESSAGE_MAX, Message, MessageParser, Value};

use crate::serialqueue::{ClockEstimate, CommandQueue, FastReader, PullMessage, QueueMessage, SerialQueue, Stats, SQT_DEBUGFILE, SQT_UART};
use crate::wait::{NEVER, Signal, ThreadWait, Wait};
use crate::{log, sys};

// Kiln OS: messages without a handler are logged per name: the first
// UNHANDLED_LOG_FIRST in full, then one count line every UNHANDLED_LOG_EVERY s
const UNHANDLED_LOG_FIRST: u32 = 20;
const UNHANDLED_LOG_EVERY: f64 = 60.;

/// serialhdl.py `error`
#[derive(Debug, Clone)]
pub struct Error(pub String);

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}
impl std::error::Error for Error {}

/// A received message as klippy's `params` dict: the decoded message plus
/// `#sent_time` / `#receive_time`.
#[derive(Clone, Debug)]
pub struct Params {
    pub msg: Message,
    pub sent_time: f64,
    pub receive_time: f64,
    /// A delivered response's 32-bit clock extended to 64 bits on the
    /// dispatch thread (`clock32_to_clock64` at receive time, as klippy's
    /// handlers do in `_bg_thread`), by the delivery's hook
    pub ext_clock: Option<u64>,
}

impl Params {
    pub fn name(&self) -> &str {
        &self.msg.name
    }
    pub fn int(&self, name: &str) -> Option<i64> {
        self.msg.int(name)
    }
    pub fn get(&self, name: &str) -> Option<&Value> {
        self.msg.get(name)
    }
    /// Python's repr of the params dict (for log lines), in its order:
    /// msgproto's parse adds the fields, then `#name`; serialhdl then
    /// `#sent_time` and `#receive_time`
    pub fn repr(&self) -> String {
        let mut parts = Vec::new();
        for f in &self.msg.fields {
            match &f.value {
                Value::Int(v) => parts.push(format!("'{}': {}", f.name, v)),
                Value::Enum(s) => parts.push(format!("'{}': '{}'", f.name, s)),
                Value::Bytes(b) => parts.push(format!("'{}': {}", f.name, kiln_proto::pyfmt::bytes_repr(b))),
            }
        }
        parts.push(format!("'#name': '{}'", self.msg.name));
        parts.push(format!("'#sent_time': {}", self.sent_time));
        parts.push(format!("'#receive_time': {}", self.receive_time));
        format!("{{{}}}", parts.join(", "))
    }
}

pub type Handler = Arc<dyn Fn(&Params) + Send + Sync>;

/// A hook a delivered response runs on the dispatch thread before it is
/// queued (e.g. the clock extension into `Params::ext_clock`)
pub type PreHook = Arc<dyn Fn(&mut Params) + Send + Sync>;

/// A registered response: run on the dispatch thread, or delivered to the
/// caller's reactor
#[derive(Clone)]
enum Entry {
    Thread(Handler),
    Deliver(Option<PreHook>),
}

/// The responses one reader delivers to the caller's reactor, in receive
/// order. The dispatch thread appends a batch (every message read before
/// the serialqueue had nothing more) and calls `wake` once while a batch
/// is waiting to be taken; the reactor's callback `take`s them all.
pub struct DeliveryQueue {
    q: Mutex<(Vec<Params>, bool)>,
    wake: Box<dyn Fn() + Send + Sync>,
    /// --stats: wakes asked for, messages delivered
    pub counts: Mutex<(u64, u64)>,
}

impl DeliveryQueue {
    pub fn new(wake: impl Fn() + Send + Sync + 'static) -> Arc<DeliveryQueue> {
        Arc::new(DeliveryQueue { q: Mutex::new((Vec::new(), false)), wake: Box::new(wake), counts: Mutex::new((0, 0)) })
    }

    /// The dispatch thread's batch
    pub fn push_batch(&self, batch: &mut Vec<Params>) {
        if batch.is_empty() {
            return;
        }
        let n = batch.len() as u64;
        let wake = {
            let mut g = self.q.lock().unwrap();
            g.0.append(batch);
            let w = !g.1;
            g.1 = true;
            w
        };
        {
            let mut c = self.counts.lock().unwrap();
            c.1 += n;
            if wake {
                c.0 += 1;
            }
        }
        if wake {
            (self.wake)();
        }
    }

    /// Everything queued (the reactor's callback); the next batch wakes again
    pub fn take(&self) -> Vec<Params> {
        let mut g = self.q.lock().unwrap();
        g.1 = false;
        std::mem::take(&mut g.0)
    }
}

/// `(#sent_time, #receive_time)` of an acked notification, or None when
/// the wait was aborted.
type AckTimes = Option<(f64, f64)>;

/// reactor.pause(monotonic() + secs) on the calling thread
pub fn pause(secs: f64) {
    if secs > 0. {
        std::thread::sleep(Duration::from_secs_f64(secs));
    }
}

/// A wait that may end at a deadline (`_start_session`'s 5 s for the
/// identify): Err(()) when it passed
type Timed<T> = Result<T, Deadline>;

/// The identify's deadline passed (`completion.wait(monotonic() + 5.)`)
#[derive(Debug)]
pub struct Deadline {
    /// it passed while waiting for an ack (klippy's identify greenlet then
    /// gets "No communication with MCU" at the disconnect)
    in_ack: bool,
}

struct Session {
    sq: Arc<SerialQueue>,
    fd: RawFd,
    thread: Option<JoinHandle<()>>,
}

/// A send of a scripted session: what the serialqueue would have got
pub struct ScriptSend<'a> {
    pub cmd: &'a [u8],
    pub minclock: u64,
    pub reqclock: u64,
    /// raw_send_wait_ack: the ack the script completes
    pub ack: Option<ScriptAck>,
    /// sent by a fast reader (trdispatch's)
    pub trdispatch: bool,
}

/// The ack of a scripted raw_send_wait_ack (the dispatch thread's
/// notification)
#[derive(Clone)]
pub struct ScriptAck(Arc<Signal<AckTimes>>);

impl ScriptAck {
    /// The notification with its `#sent_time` and `#receive_time`
    pub fn complete(&self, sent_time: f64, receive_time: f64) {
        self.0.complete(Some((sent_time, receive_time)));
    }
}

/// Where a scripted session's sends go
pub type ScriptHook = Arc<dyn Fn(&SerialReader, ScriptSend<'_>) + Send + Sync>;

/// A board message for `script_deliver`: the framed block and its params
pub struct ScriptMsg {
    pub block: Vec<u8>,
    pub params: Params,
}

struct Script {
    dictionary: Vec<u8>,
    /// the step stream's file (taken by the connect)
    stream: Option<std::fs::File>,
    hook: ScriptHook,
    /// clocksync's last set_clock_est (the serialqueue keeps batch mode's)
    clock_est: ClockEstimate,
    fast_readers: Vec<Arc<FastReader>>,
    /// the next received block's sequence number
    rx_seq: u64,
}

/// serialhdl.py `SerialReader`
pub struct SerialReader {
    pub mcu_name: String,
    pub warn_prefix: String,
    sq_name: String,
    session: Mutex<Option<Session>>,
    serialqueue: RwLock<Option<Arc<SerialQueue>>>,
    msgparser: RwLock<Arc<MessageParser>>,
    default_cmd_queue: CommandQueue,
    handlers: Mutex<HashMap<(String, Option<i64>), Entry>>,
    delivery: Mutex<Option<Arc<DeliveryQueue>>>,
    last_notify_id: Mutex<u64>,
    pending_notifications: Mutex<HashMap<u64, Arc<Signal<AckTimes>>>>,
    can_wait_acks: AtomicBool,
    unhandled: Mutex<HashMap<String, (u32, u32, f64)>>,
    /// a scripted session's reactor time (the live replay sets it as its
    /// clock moves): disconnect's unhandled-count line takes it, as
    /// Python's reactor.monotonic()
    script_now: Mutex<Option<f64>>,
    /// A port opened by connect_uart/connect_pipe whose session has not
    /// started (stk500v2_leave's pauses): disconnect closes it, as Python's
    /// garbage collector closes the serial object of an abandoned connect
    opening: Mutex<Option<RawFd>>,
    /// Kiln patch 0001: debug_nop of a SERIAL_RS485_TDD board
    tdd_nop_cmd: Mutex<Option<Vec<u8>>>,
    /// Kiln patch 0001: last receive (dispatch thread) and send times
    last_rx_time: Mutex<f64>,
    last_tx_time: Mutex<f64>,
    /// set_clock_est's `update_timer(tdd_timer, monotonic() + 0.020)`:
    /// the time it was called, for the poll timer to see
    tdd_kick: Mutex<Option<f64>>,
    /// a scripted session (set_script); `scripted` says so without the lock
    script: Mutex<Option<Script>>,
    scripted: AtomicBool,
}

impl SerialReader {
    pub fn new(mcu_name: &str) -> Arc<SerialReader> {
        let warn_prefix =
            if mcu_name.is_empty() { String::new() } else { format!("mcu '{mcu_name}': ") };
        let sq_name: String = format!("serialq {mcu_name}").chars().take(15).collect();
        let sr = Arc::new(SerialReader {
            mcu_name: mcu_name.to_string(),
            warn_prefix: warn_prefix.clone(),
            sq_name,
            session: Mutex::new(None),
            serialqueue: RwLock::new(None),
            msgparser: RwLock::new(Arc::new(MessageParser::new(&warn_prefix))),
            default_cmd_queue: CommandQueue::alloc(),
            handlers: Mutex::new(HashMap::new()),
            delivery: Mutex::new(None),
            last_notify_id: Mutex::new(0),
            pending_notifications: Mutex::new(HashMap::new()),
            can_wait_acks: AtomicBool::new(true),
            unhandled: Mutex::new(HashMap::new()),
            script_now: Mutex::new(None),
            opening: Mutex::new(None),
            tdd_nop_cmd: Mutex::new(None),
            last_rx_time: Mutex::new(0.),
            last_tx_time: Mutex::new(0.),
            tdd_kick: Mutex::new(None),
            script: Mutex::new(None),
            scripted: AtomicBool::new(false),
        });
        let w = Arc::downgrade(&sr);
        sr.register_response(
            Some(Arc::new(move |p: &Params| {
                if let Some(s) = w.upgrade() {
                    s.handle_unknown_init(p)
                }
            })),
            "#unknown",
            None,
        );
        let w = Arc::downgrade(&sr);
        sr.register_response(
            Some(Arc::new(move |p: &Params| {
                if let Some(s) = w.upgrade() {
                    s.handle_output(p)
                }
            })),
            "#output",
            None,
        );
        sr
    }

    fn error(&self, msg: &str) -> Error {
        Error(format!("{}{}", self.warn_prefix, msg))
    }

    /// `_bg_thread`: pull messages from the serialqueue and dispatch them.
    /// Delivered responses are queued per batch: what was read before the
    /// queue ran empty, then one wake.
    fn bg_thread(self: Arc<Self>, sq: Arc<SerialQueue>) {
        let mut batch: Vec<Params> = Vec::new();
        loop {
            let response = match sq.pull_nowait() {
                Some(r) => r,
                None => {
                    self.flush_delivery(&mut batch);
                    sq.pull()
                }
            };
            if response.len < 0 {
                break;
            }
            self.dispatch(&response, &mut batch);
        }
        self.flush_delivery(&mut batch);
    }

    fn flush_delivery(&self, batch: &mut Vec<Params>) {
        if batch.is_empty() {
            return;
        }
        let q = self.delivery.lock().unwrap().clone();
        match q {
            Some(q) => q.push_batch(batch),
            // (no reactor to deliver to: dropped, as a (lambda p: None))
            None => batch.clear(),
        }
    }

    /// One pulled message: `_bg_thread`'s loop body
    fn dispatch(&self, response: &PullMessage, batch: &mut Vec<Params>) {
        *self.last_rx_time.lock().unwrap() = response.receive_time;
        if response.notify_id != 0 {
            let c = self.pending_notifications.lock().unwrap().remove(&response.notify_id);
            if let Some(c) = c {
                c.complete(Some((response.sent_time, response.receive_time)));
            }
            return;
        }
        let mp = self.msgparser.read().unwrap().clone();
        let msg = match mp.parse(&response.msg[..response.len as usize]) {
            Ok(m) => m,
            Err(e) => {
                // (klippy's thread would die on this exception)
                log::error(&format!("{}Exception in serial callback: {}", self.warn_prefix, e));
                return;
            }
        };
        let params =
            Params { msg, sent_time: response.sent_time, receive_time: response.receive_time, ext_clock: None };
        self.dispatch_params(params, batch);
    }

    /// The handler (or the delivery queue) of a parsed message
    fn dispatch_params(&self, mut params: Params, batch: &mut Vec<Params>) {
        let key = (params.msg.name.clone(), params.int("oid"));
        let handlers = self.handlers.lock().unwrap();
        match handlers.get(&key) {
            Some(Entry::Thread(h)) => h(&params),
            Some(Entry::Deliver(pre)) => {
                if let Some(pre) = pre {
                    pre(&mut params);
                }
                batch.push(params);
            }
            None => self.handle_default(&params),
        }
    }

    /// `_get_identify_data` (with `_start_session`'s deadline)
    fn get_identify_data<W: Wait>(&self, w: &mut W, deadline: f64) -> Timed<Option<Vec<u8>>> {
        // Query the "data dictionary" from the micro-controller
        let mut identify_data: Vec<u8> = Vec::new();
        loop {
            let msg = format!("identify offset={} count={}", identify_data.len(), 40);
            let params = match self.send_with_response_until(w, &msg, "identify_response", deadline)? {
                Ok(p) => p,
                Err(e) => {
                    log::exception(&format!("{}Wait for identify_response", self.warn_prefix), "serialhdl.error", &e.0);
                    return Ok(None);
                }
            };
            if params.int("offset") == Some(identify_data.len() as i64) {
                let msgdata = params.get("data").and_then(Value::as_bytes).unwrap_or(&[]);
                if msgdata.is_empty() {
                    // Done
                    return Ok(Some(identify_data));
                }
                identify_data.extend_from_slice(msgdata);
            }
        }
    }

    /// `_start_session`
    fn start_session<W: Wait>(self: &Arc<Self>, w: &mut W, fd: RawFd, serial_fd_type: u8) -> bool {
        let sq = match SerialQueue::alloc(fd, serial_fd_type, &self.sq_name) {
            Ok(sq) => sq,
            Err(e) => {
                log::error(&format!("init: {e}"));
                sys::close(fd);
                return false;
            }
        };
        *self.serialqueue.write().unwrap() = Some(sq.clone());
        let me = self.clone();
        let sq2 = sq.clone();
        let name: String = format!("serialhdl {}", self.mcu_name).chars().take(15).collect();
        let th = std::thread::Builder::new()
            .name(name)
            .spawn(move || me.bg_thread(sq2))
            .expect("spawn serialhdl thread");
        *self.session.lock().unwrap() = Some(Session { sq: sq.clone(), fd, thread: Some(th) });
        // Obtain and load the data dictionary from the firmware
        // (completion.wait(monotonic() + 5.) on a reactor callback)
        let deadline = w.monotonic() + 5.;
        let identify_data = match self.get_identify_data(w, deadline) {
            Ok(d) => d,
            Err(d) => {
                log::info(&format!("{}Timeout on connect", self.warn_prefix));
                self.disconnect();
                if d.in_ack {
                    // the identify callback's ack wait, aborted by the
                    // disconnect (klippy logs it when that greenlet runs)
                    log::exception(
                        &format!("{}Wait for identify_response", self.warn_prefix),
                        "serialhdl.error",
                        &format!("{}No communication with MCU", self.warn_prefix),
                    );
                }
                return false;
            }
        };
        let Some(identify_data) = identify_data else {
            log::info(&format!("{}Timeout on connect", self.warn_prefix));
            self.disconnect();
            return false;
        };
        let mut msgparser = MessageParser::new(&self.warn_prefix);
        if let Err(e) = msgparser.process_identify(&identify_data, true) {
            log::error(&format!("{}{}", self.warn_prefix, e));
            self.disconnect();
            return false;
        }
        *self.msgparser.write().unwrap() = Arc::new(msgparser);
        let wk = Arc::downgrade(self);
        self.register_response(
            Some(Arc::new(move |p: &Params| {
                if let Some(s) = wk.upgrade() {
                    s.handle_unknown(p)
                }
            })),
            "#unknown",
            None,
        );
        // Setup baud adjust
        let mp = self.get_msgparser();
        if let Ok(wire_freq) = mp.get_constant_float("SERIAL_BAUD") {
            sq.set_wire_frequency(wire_freq);
        }
        if let Ok(receive_window) = mp.get_constant_int("RECEIVE_WINDOW") {
            sq.set_receive_window(receive_window as i32);
        }
        if mp.get_constant_int("SERIAL_RS485_TDD").unwrap_or(0) != 0 {
            // Half duplex: the MCU answers each block it receives, so keep
            // one block in flight (a second one would collide with the answer)
            sq.set_receive_window(MESSAGE_MAX as i32);
            *self.tdd_nop_cmd.lock().unwrap() = mp.create_command("debug_nop").ok();
            // (the caller registers the poll timer: tdd_poll_event)
        }
        true
    }

    /// Tests: a session on `fd` (a socketpair to a fake MCU) with the
    /// dispatch thread running and the default dictionary (no identify)
    #[doc(hidden)]
    pub fn start_test_session(self: &Arc<Self>, fd: RawFd) {
        let sq = SerialQueue::alloc(fd, SQT_UART, &self.sq_name).expect("serialqueue");
        *self.serialqueue.write().unwrap() = Some(sq.clone());
        let me = self.clone();
        let sq2 = sq.clone();
        let th = std::thread::spawn(move || me.bg_thread(sq2));
        *self.session.lock().unwrap() = Some(Session { sq, fd, thread: Some(th) });
    }

    /// `connect_pipe` (on the calling thread)
    pub fn connect_pipe(self: &Arc<Self>, filename: &str) -> Result<(), Error> {
        self.connect_pipe_w(&mut ThreadWait, filename)
    }

    /// `connect_pipe`
    pub fn connect_pipe_w<W: Wait>(self: &Arc<Self>, w: &mut W, filename: &str) -> Result<(), Error> {
        if self.is_scripted() {
            return self.connect_script();
        }
        log::info(&format!("{}Starting connect", self.warn_prefix));
        let start_time = w.monotonic();
        loop {
            if w.monotonic() > start_time + 90. {
                return Err(self.error("Unable to connect"));
            }
            let fd = match sys::open_pipe(filename) {
                Ok(fd) => fd,
                Err(e) => {
                    log::warning(&format!("{}Unable to open port: {}", self.warn_prefix, sys::py_oserror(&e, filename)));
                    let t = w.monotonic() + 5.;
                    w.pause(t);
                    continue;
                }
            };
            if self.start_session(w, fd, SQT_UART) {
                return Ok(());
            }
        }
    }

    /// `connect_uart` (on the calling thread)
    pub fn connect_uart(self: &Arc<Self>, serialport: &str, baud: u32, rts: bool) -> Result<(), Error> {
        self.connect_uart_w(&mut ThreadWait, serialport, baud, rts)
    }

    /// `connect_uart`
    pub fn connect_uart_w<W: Wait>(self: &Arc<Self>, w: &mut W, serialport: &str, baud: u32, rts: bool) -> Result<(), Error> {
        if self.is_scripted() {
            return self.connect_script();
        }
        // Initial connection
        log::info(&format!("{}Starting serial connect", self.warn_prefix));
        let start_time = w.monotonic();
        loop {
            if w.monotonic() > start_time + 90. {
                return Err(self.error("Unable to connect"));
            }
            let fd = match sys::open_serial(serialport, baud, rts) {
                Ok(fd) => fd,
                // pyserial's ValueError: not caught by connect_uart
                Err(e) if sys::value_error(&e).is_some() => return Err(Error(e.to_string())),
                Err(e) => {
                    log::warning(&format!("{}Unable to open serial port: {}", self.warn_prefix, sys::py_serial_error(serialport, &e)));
                    let t = w.monotonic() + 5.;
                    w.pause(t);
                    continue;
                }
            };
            *self.opening.lock().unwrap() = Some(fd);
            let leave = stk500v2_leave(w, fd, baud);
            if self.opening.lock().unwrap().take().is_none() {
                // a disconnect closed it meanwhile
                return Err(self.error("Unable to connect"));
            }
            if let Err(e) = leave {
                sys::close(fd);
                return Err(e);
            }
            if self.start_session(w, fd, SQT_UART) {
                return Ok(());
            }
        }
    }

    /// `connect_file`: batch mode (klippy `-o FILE -d DICT`). The data
    /// dictionary comes from a file (uncompressed JSON), the serialqueue
    /// writes its blocks to `debugoutput` and never reads; no identify, no
    /// dispatch thread (klippy starts none either).
    pub fn connect_file(self: &Arc<Self>, debugoutput: std::fs::File, dictionary: &[u8]) -> Result<(), Error> {
        use std::os::fd::IntoRawFd;
        let mut msgparser = MessageParser::new(&self.warn_prefix);
        msgparser.process_identify(dictionary, false).map_err(|e| Error(e.0))?;
        *self.msgparser.write().unwrap() = Arc::new(msgparser);
        let fd = debugoutput.into_raw_fd();
        let sq = SerialQueue::alloc(fd, SQT_DEBUGFILE, &self.sq_name).map_err(|e| {
            sys::close(fd);
            self.error(&format!("init: {e}"))
        })?;
        *self.serialqueue.write().unwrap() = Some(sq.clone());
        *self.session.lock().unwrap() = Some(Session { sq, fd, thread: None });
        Ok(())
    }

    /// `set_clock_est`
    pub fn set_clock_est(&self, freq: f64, conv_time: f64, conv_clock: u64) {
        if self.is_scripted()
            && let Some(s) = self.script.lock().unwrap().as_mut()
        {
            // for held messages and the fast readers; the serialqueue
            // keeps batch mode's estimate (it only writes the step stream)
            s.clock_est.fill(freq, conv_time, conv_clock);
            return;
        }
        if let Some(sq) = self.get_serialqueue() {
            sq.set_clock_est(freq, conv_time, conv_clock);
        }
        // Kiln patch 0001: update_timer(tdd_timer, monotonic() + 0.020)
        if self.tdd_enabled() {
            *self.tdd_kick.lock().unwrap() = Some(sys::monotonic());
        }
    }

    /// Kiln patch 0001: a SERIAL_RS485_TDD board (the caller registers
    /// `tdd_poll_event` as a timer at NOW)
    pub fn tdd_enabled(&self) -> bool {
        self.tdd_nop_cmd.lock().unwrap().is_some()
    }

    /// Kiln patch 0001 `_tdd_poll_event(eventtime)`: a debug_nop when the
    /// bus was quiet both ways for 20 ms; the next wake time
    pub fn tdd_poll_event(&self, eventtime: f64) -> f64 {
        let Some(sq) = self.get_serialqueue() else {
            return NEVER;
        };
        let kick = self.tdd_kick.lock().unwrap().take();
        let (rx, tx) = (*self.last_rx_time.lock().unwrap(), *self.last_tx_time.lock().unwrap());
        let (send, next) = crate::tdd::poll(eventtime, rx, tx, kick);
        if send {
            *self.last_tx_time.lock().unwrap() = eventtime;
            if let Some(cmd) = self.tdd_nop_cmd.lock().unwrap().clone() {
                sq.send(&self.default_cmd_queue, &cmd, 0, 0, 0);
            }
        }
        next
    }

    /// `abort_wait_acks`
    pub fn abort_wait_acks(&self) {
        self.can_wait_acks.store(false, Ordering::SeqCst);
        // Background thread may be running, so work on copy
        let pending: Vec<_> = self.pending_notifications.lock().unwrap().values().cloned().collect();
        for pn in pending {
            pn.complete(None);
        }
    }

    /// `disconnect`
    pub fn disconnect(&self) {
        *self.tdd_nop_cmd.lock().unwrap() = None;
        if let Some(fd) = self.opening.lock().unwrap().take() {
            sys::close(fd);
        }
        let sess = self.session.lock().unwrap().take();
        if let Some(mut s) = sess {
            if s.sq.is_debugfile() {
                // Batch mode (Rust only): write out what is still queued
                // before the thread stops. klippy exits as soon as its last
                // command is queued and can lose it (wall clock race).
                s.sq.wait_written(5.);
            }
            s.sq.exit();
            if let Some(th) = s.thread.take() {
                let _ = th.join();
            }
            *self.serialqueue.write().unwrap() = None;
            sys::close(s.fd);
        }
        // Kiln OS: the held back count of unhandled messages
        let now = self.script_now.lock().unwrap().unwrap_or_else(sys::monotonic);
        let mut un = self.unhandled.lock().unwrap();
        let mut names: Vec<_> = un.keys().cloned().collect();
        names.sort();
        for name in names {
            let st = un.get_mut(&name).unwrap();
            if st.1 != 0 {
                self.log_unhandled(&name, st, now, None);
            }
        }
        un.clear();
        drop(un);
        // Abort any waiting commands and then restore ability to wait
        self.abort_wait_acks();
        self.pending_notifications.lock().unwrap().clear();
        self.can_wait_acks.store(true, Ordering::SeqCst);
    }

    /// `stats` (the serialqueue text, "" when not connected)
    pub fn stats(&self) -> String {
        if self.is_scripted() {
            return String::new();
        }
        match self.get_serialqueue() {
            Some(sq) => sq.get_stats(),
            None => String::new(),
        }
    }

    pub fn stats_numbers(&self) -> Option<Stats> {
        self.get_serialqueue().map(|sq| sq.stats())
    }

    pub fn get_msgparser(&self) -> Arc<MessageParser> {
        self.msgparser.read().unwrap().clone()
    }

    pub fn get_serialqueue(&self) -> Option<Arc<SerialQueue>> {
        self.serialqueue.read().unwrap().clone()
    }

    pub fn get_default_command_queue(&self) -> &CommandQueue {
        &self.default_cmd_queue
    }

    /// `register_response` (None removes)
    pub fn register_response(&self, callback: Option<Handler>, name: &str, oid: Option<i64>) {
        let mut h = self.handlers.lock().unwrap();
        match callback {
            None => {
                h.remove(&(name.to_string(), oid));
            }
            Some(cb) => {
                h.insert((name.to_string(), oid), Entry::Thread(cb));
            }
        }
    }

    /// `register_response` of a handler that runs on the caller's reactor:
    /// the message goes to the delivery queue (after `pre` on the dispatch
    /// thread)
    pub fn register_delivery(&self, name: &str, oid: Option<i64>, pre: Option<PreHook>) {
        self.handlers.lock().unwrap().insert((name.to_string(), oid), Entry::Deliver(pre));
    }

    /// The queue delivered responses go to (one per reader)
    pub fn set_delivery_queue(&self, q: Option<Arc<DeliveryQueue>>) {
        *self.delivery.lock().unwrap() = q;
    }

    /// Whether (name, oid) has a handler
    pub fn has_response(&self, name: &str, oid: Option<i64>) -> bool {
        self.handlers.lock().unwrap().contains_key(&(name.to_string(), oid))
    }

    /// `raw_send`
    pub fn raw_send(&self, cmd: &[u8], minclock: u64, reqclock: u64, cmd_queue: &CommandQueue) {
        if let Some(hook) = self.script_hook() {
            hook(self, ScriptSend { cmd, minclock, reqclock, ack: None, trdispatch: false });
            *self.last_tx_time.lock().unwrap() = sys::monotonic();
            return;
        }
        if let Some(sq) = self.get_serialqueue() {
            sq.send(cmd_queue, cmd, minclock, reqclock, 0);
        }
        // Every real send counts: a keep-alive must not follow it too soon
        *self.last_tx_time.lock().unwrap() = sys::monotonic();
    }

    /// `raw_send_wait_ack` on the calling thread
    pub fn raw_send_wait_ack(&self, cmd: &[u8], minclock: u64, reqclock: u64, cmd_queue: &CommandQueue)
        -> Result<(f64, f64), Error> {
        self.raw_send_wait_ack_w(&mut ThreadWait, cmd, minclock, reqclock, cmd_queue)
    }

    /// `raw_send_wait_ack`: send and wait until the block carrying it is
    /// acked; returns its (sent_time, receive_time).
    pub fn raw_send_wait_ack_w<W: Wait>(&self, w: &mut W, cmd: &[u8], minclock: u64, reqclock: u64, cmd_queue: &CommandQueue)
        -> Result<(f64, f64), Error> {
        match self.raw_send_wait_ack_until(w, cmd, minclock, reqclock, cmd_queue, NEVER) {
            Ok(r) => r,
            Err(_) => unreachable!("no deadline"),
        }
    }

    fn raw_send_wait_ack_until<W: Wait>(&self, w: &mut W, cmd: &[u8], minclock: u64, reqclock: u64,
        cmd_queue: &CommandQueue, deadline: f64) -> Timed<Result<(f64, f64), Error>> {
        if !self.can_wait_acks.load(Ordering::SeqCst) {
            return Ok(Err(self.error("No communication with MCU")));
        }
        let nid = {
            let mut n = self.last_notify_id.lock().unwrap();
            *n += 1;
            *n
        };
        let completion: Arc<Signal<AckTimes>> = Signal::new();
        self.pending_notifications.lock().unwrap().insert(nid, completion.clone());
        if let Some(hook) = self.script_hook() {
            let ack = Some(ScriptAck(completion.clone()));
            hook(self, ScriptSend { cmd, minclock, reqclock, ack, trdispatch: false });
            *self.last_tx_time.lock().unwrap() = w.monotonic();
            let params = w.wait(&completion, deadline);
            self.pending_notifications.lock().unwrap().remove(&nid);
            let Some(params) = params else {
                return Err(Deadline { in_ack: true });
            };
            return Ok(match params {
                Some(t) => Ok(t),
                None => Err(self.error("No communication with MCU")),
            });
        }
        match self.get_serialqueue() {
            Some(sq) => sq.send(cmd_queue, cmd, minclock, reqclock, nid),
            None => completion.complete(None),
        }
        *self.last_tx_time.lock().unwrap() = sys::monotonic();
        let params = match w.wait(&completion, deadline) {
            Some(p) => p,
            None => return Err(Deadline { in_ack: true }),
        };
        Ok(match params {
            Some(t) => Ok(t),
            None => Err(self.error("No communication with MCU")),
        })
    }

    /// `send`
    pub fn send(&self, msg: &str, minclock: u64, reqclock: u64) -> Result<(), Error> {
        let cmd = self.get_msgparser().create_command(msg).map_err(|e| Error(e.0))?;
        self.raw_send(&cmd, minclock, reqclock, &self.default_cmd_queue);
        Ok(())
    }

    /// `send_with_response` on the calling thread
    pub fn send_with_response(&self, msg: &str, response: &str) -> Result<Params, Error> {
        self.send_with_response_w(&mut ThreadWait, msg, response)
    }

    /// `send_with_response`
    pub fn send_with_response_w<W: Wait>(&self, w: &mut W, msg: &str, response: &str) -> Result<Params, Error> {
        match self.send_with_response_until(w, msg, response, NEVER) {
            Ok(r) => r,
            Err(_) => unreachable!("no deadline"),
        }
    }

    fn send_with_response_until<W: Wait>(&self, w: &mut W, msg: &str, response: &str, deadline: f64) -> Timed<Result<Params, Error>> {
        let cmd = match self.get_msgparser().create_command(msg) {
            Ok(c) => c,
            Err(e) => return Ok(Err(Error(e.0))),
        };
        let src = SerialRetryCommand::new(self, response, None);
        src.get_response_until(w, &[cmd], &self.default_cmd_queue, 0, 0, true, deadline)
    }

    // ---- the scripted session ----

    /// Make the next connect a scripted session: the dictionary (JSON, as
    /// connect_file), the file the step stream goes to, and the hook every
    /// send goes to
    pub fn set_script(&self, dictionary: Vec<u8>, stream: std::fs::File, hook: ScriptHook) {
        *self.script.lock().unwrap() = Some(Script {
            dictionary,
            stream: Some(stream),
            hook,
            clock_est: ClockEstimate::default(),
            fast_readers: Vec::new(),
            rx_seq: 1,
        });
        self.scripted.store(true, Ordering::SeqCst);
    }

    pub fn is_scripted(&self) -> bool {
        self.scripted.load(Ordering::Relaxed)
    }

    fn script_hook(&self) -> Option<ScriptHook> {
        if !self.is_scripted() {
            return None;
        }
        self.script.lock().unwrap().as_ref().map(|s| s.hook.clone())
    }

    /// The scripted connect (live_replay.py ScriptedSerial._connect): the
    /// dictionary from the file, a serialqueue in file mode at batch
    /// mode's clock estimate for the step stream, no thread
    fn connect_script(&self) -> Result<(), Error> {
        use std::os::fd::IntoRawFd;
        let (dictionary, stream) = {
            let mut g = self.script.lock().unwrap();
            let s = g.as_mut().expect("scripted");
            (s.dictionary.clone(), s.stream.take())
        };
        let stream = stream.ok_or_else(|| self.error("scripted session: connected twice"))?;
        let mut msgparser = MessageParser::new(&self.warn_prefix);
        msgparser.process_identify(&dictionary, false).map_err(|e| Error(e.0))?;
        *self.msgparser.write().unwrap() = Arc::new(msgparser);
        let fd = stream.into_raw_fd();
        let sq = SerialQueue::alloc(fd, SQT_DEBUGFILE, &self.sq_name).map_err(|e| {
            sys::close(fd);
            self.error(&format!("init: {e}"))
        })?;
        // every message written as soon as it is queued
        sq.set_clock_est(1000000000000., sys::monotonic() - 1000., 0);
        *self.serialqueue.write().unwrap() = Some(sq.clone());
        *self.session.lock().unwrap() = Some(Session { sq, fd, thread: None });
        log::info(&format!("{}Starting serial connect", self.warn_prefix));
        Ok(())
    }

    /// The reactor time of a scripted session (the live replay's clock)
    pub fn set_script_now(&self, t: f64) {
        *self.script_now.lock().unwrap() = Some(t);
    }

    /// clocksync's last estimate in a scripted session (None: threaded)
    pub fn script_clock_est(&self) -> Option<ClockEstimate> {
        if !self.is_scripted() {
            return None;
        }
        self.script.lock().unwrap().as_ref().map(|s| s.clock_est)
    }

    /// A board message of a scripted session: the encoded message framed
    /// as the board would (the next sequence number) and parsed as
    /// `_bg_thread` gets it
    pub fn script_parse(&self, payload: &[u8], sent_time: f64, receive_time: f64) -> Result<ScriptMsg, Error> {
        let seq = {
            let mut g = self.script.lock().unwrap();
            let s = g.as_mut().ok_or_else(|| self.error("not a scripted session"))?;
            let q = s.rx_seq;
            s.rx_seq += 1;
            q
        };
        let block = kiln_proto::frame::encode_msgblock(seq, payload);
        let msg = self.get_msgparser().parse(&block).map_err(|e| Error(e.0))?;
        Ok(ScriptMsg { block, params: Params { msg, sent_time, receive_time, ext_clock: None } })
    }

    /// Deliver a board message of a scripted session (on the caller's
    /// thread): the first fast reader whose prefix matches, then the
    /// handler or the delivery queue (flushed at once)
    pub fn script_deliver(&self, m: ScriptMsg) {
        let fr = {
            let g = self.script.lock().unwrap();
            let Some(s) = g.as_ref() else { return };
            let len = m.block.len();
            s.fast_readers
                .iter()
                .find(|fr| {
                    len >= fr.prefix.len() + kiln_proto::MESSAGE_MIN
                        && m.block[kiln_proto::MESSAGE_HEADER_SIZE..kiln_proto::MESSAGE_HEADER_SIZE + fr.prefix.len()] == fr.prefix[..]
                })
                .cloned()
        };
        if let Some(fr) = fr {
            (fr.func)(m.params.receive_time, &m.block);
        }
        *self.last_rx_time.lock().unwrap() = m.params.receive_time;
        let mut batch = Vec::new();
        self.dispatch_params(m.params, &mut batch);
        self.flush_delivery(&mut batch);
    }

    /// `serialqueue_add_fastreader` (trdispatch)
    pub fn add_fastreader(&self, fr: Arc<FastReader>) {
        if self.is_scripted()
            && let Some(s) = self.script.lock().unwrap().as_mut()
        {
            s.fast_readers.push(fr);
            return;
        }
        if let Some(sq) = self.get_serialqueue() {
            sq.add_fastreader(fr);
        }
    }

    /// `serialqueue_rm_fastreader`
    pub fn rm_fastreader(&self, fr: &Arc<FastReader>) {
        if self.is_scripted()
            && let Some(s) = self.script.lock().unwrap().as_mut()
        {
            s.fast_readers.retain(|x| !Arc::ptr_eq(x, fr));
            return;
        }
        if let Some(sq) = self.get_serialqueue() {
            sq.rm_fastreader(fr);
        }
    }

    /// `serialqueue_get_clock_est` (trdispatch)
    pub fn fast_clock_est(&self) -> ClockEstimate {
        if let Some(ce) = self.script_clock_est() {
            return ce;
        }
        self.get_serialqueue().map(|sq| sq.get_clock_est()).unwrap_or_default()
    }

    /// `serialqueue_send_one` from a fast reader (trdispatch)
    pub fn fast_send(&self, cq: &CommandQueue, msg: &[u8], min_clock: u64, req_clock: u64) {
        if let Some(hook) = self.script_hook() {
            hook(self, ScriptSend { cmd: msg, minclock: min_clock, reqclock: req_clock, ack: None, trdispatch: true });
            return;
        }
        if let Some(sq) = self.get_serialqueue() {
            let mut qm = QueueMessage::fill(msg);
            qm.min_clock = min_clock;
            qm.req_clock = req_clock;
            sq.send_batch(cq, vec![qm]);
        }
    }

    /// `alloc_command_queue`
    pub fn alloc_command_queue(&self) -> CommandQueue {
        CommandQueue::alloc()
    }

    /// `dump_debug`
    pub fn dump_debug(&self) -> String {
        if self.is_scripted() {
            return String::new();
        }
        let Some(sq) = self.get_serialqueue() else {
            return String::new();
        };
        let mp = self.get_msgparser();
        let mut out = vec![format!("Dumping serial stats: {}", sq.get_stats())];
        let sdata = sq.extract_old(true);
        let rdata = sq.extract_old(false);
        out.push(format!("Dumping send queue {} messages", sdata.len()));
        for (i, msg) in sdata.iter().enumerate() {
            let cmds = mp.dump(&msg.msg).map(|v| v.join(", ")).unwrap_or_else(|e| e.0);
            out.push(format!("Sent {:02} {:.6} {:.6} {:02}: {}", i, msg.receive_time, msg.sent_time, msg.len, cmds));
        }
        out.push(format!("Dumping receive queue {} messages", rdata.len()));
        for (i, msg) in rdata.iter().enumerate() {
            let cmds = mp.dump(&msg.msg).map(|v| v.join(", ")).unwrap_or_else(|e| e.0);
            out.push(format!("Receive: {:02} {:.6} {:.6} {:02}: {}", i, msg.receive_time, msg.sent_time, msg.len, cmds));
        }
        out.join("\n")
    }

    // Default message handlers
    fn handle_unknown_init(&self, params: &Params) {
        let len = params.msg.block.as_ref().map(|b| b.len()).unwrap_or(0);
        log::debug(&format!("{}Unknown message {} (len {}) while identifying", self.warn_prefix, params.msg.id, len));
    }
    fn handle_unknown(&self, params: &Params) {
        let block = params.msg.block.clone().unwrap_or_default();
        log::warning(&format!("{}Unknown message type {}: {}", self.warn_prefix, params.msg.id,
            kiln_proto::pyfmt::bytes_repr(&block)));
    }
    fn handle_output(&self, params: &Params) {
        log::info(&format!("{}{}: {}", self.warn_prefix, params.msg.name,
            params.msg.text.clone().unwrap_or_default()));
    }
    /// `handle_default` (Kiln OS: rate limited)
    fn handle_default(&self, params: &Params) {
        let name = params.msg.name.clone();
        let now = params.receive_time;
        let mut un = self.unhandled.lock().unwrap();
        let st = un.entry(name.clone()).or_insert((0, 0, now));
        if st.0 < UNHANDLED_LOG_FIRST {
            st.0 += 1;
            log::warning(&format!("{}got {}", self.warn_prefix, params.repr()));
            if st.0 >= UNHANDLED_LOG_FIRST {
                st.2 = now;
                log::warning(&format!("{}more unhandled '{}' messages are counted (one line per {:.0} s)",
                    self.warn_prefix, name, UNHANDLED_LOG_EVERY));
            }
            return;
        }
        st.1 += 1;
        if now - st.2 >= UNHANDLED_LOG_EVERY {
            self.log_unhandled(&name, st, now, Some(params));
        }
    }
    fn log_unhandled(&self, name: &str, st: &mut (u32, u32, f64), now: f64, params: Option<&Params>) {
        log::warning(&format!("{}{} more unhandled '{}' messages in {:.0} s{}", self.warn_prefix, st.1, name,
            (now - st.2).max(0.), params.map(|p| format!("; last: {}", p.repr())).unwrap_or_default()));
        st.1 = 0;
        st.2 = now;
    }
}

/// serialhdl.py `SerialRetryCommand`: send a query command and return the
/// received response.
pub struct SerialRetryCommand<'a> {
    serial: &'a SerialReader,
    name: String,
    oid: Option<i64>,
    last_params: Arc<Mutex<Option<Params>>>,
}

impl<'a> SerialRetryCommand<'a> {
    pub fn new(serial: &'a SerialReader, name: &str, oid: Option<i64>) -> Self {
        let last_params = Arc::new(Mutex::new(None));
        let lp = last_params.clone();
        serial.register_response(
            Some(Arc::new(move |p: &Params| *lp.lock().unwrap() = Some(p.clone()))),
            name,
            oid,
        );
        SerialRetryCommand { serial, name: name.to_string(), oid, last_params }
    }

    /// `get_response` on the calling thread
    pub fn get_response(&self, cmds: &[Vec<u8>], cmd_queue: &CommandQueue, minclock: u64, reqclock: u64,
        retry: bool) -> Result<Params, Error> {
        self.get_response_w(&mut ThreadWait, cmds, cmd_queue, minclock, reqclock, retry)
    }

    /// `get_response`
    pub fn get_response_w<W: Wait>(&self, w: &mut W, cmds: &[Vec<u8>], cmd_queue: &CommandQueue, minclock: u64,
        reqclock: u64, retry: bool) -> Result<Params, Error> {
        match self.get_response_until(w, cmds, cmd_queue, minclock, reqclock, retry, NEVER) {
            Ok(r) => r,
            Err(_) => unreachable!("no deadline"),
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn get_response_until<W: Wait>(&self, w: &mut W, cmds: &[Vec<u8>], cmd_queue: &CommandQueue, minclock: u64,
        reqclock: u64, retry: bool, deadline: f64) -> Timed<Result<Params, Error>> {
        let mut retries = if retry { 5 } else { 0 };
        let mut retry_delay = 0.010;
        loop {
            for cmd in &cmds[..cmds.len() - 1] {
                self.serial.raw_send(cmd, minclock, reqclock, cmd_queue);
            }
            let r = match self.serial.raw_send_wait_ack_until(w, &cmds[cmds.len() - 1], minclock, reqclock, cmd_queue, deadline) {
                Ok(r) => r,
                Err(d) => {
                    self.serial.register_response(None, &self.name, self.oid);
                    return Err(d);
                }
            };
            if let Err(e) = r {
                self.serial.register_response(None, &self.name, self.oid);
                return Ok(Err(e));
            }
            let params = self.last_params.lock().unwrap().clone();
            if let Some(params) = params {
                self.serial.register_response(None, &self.name, self.oid);
                return Ok(Ok(params));
            }
            if retries <= 0 {
                self.serial.register_response(None, &self.name, self.oid);
                return Ok(Err(Error(format!("Unable to obtain '{}' response", self.name))));
            }
            let t = w.monotonic() + retry_delay;
            if t >= deadline {
                w.pause(deadline);
                self.serial.register_response(None, &self.name, self.oid);
                return Err(Deadline { in_ack: false });
            }
            w.pause(t);
            retries -= 1;
            retry_delay *= 2.;
        }
    }
}

/// `stk500v2_leave`: try to put an AVR stk500v2 style programmer into normal
/// mode (klippy does this on every UART connect). Err: pyserial's
/// ValueError from setting `origbaud` back (a custom rate).
pub fn stk500v2_leave<W: Wait>(w: &mut W, fd: RawFd, origbaud: u32) -> Result<(), Error> {
    log::debug("Starting stk500v2 leave programmer sequence");
    sys::clear_hupcl(fd);
    let mut buf = [0u8; 4096];
    // Request a dummy speed first as this seems to help reset the port
    let _ = sys::configure_raw(fd, 2400);
    sys::read(fd, &mut buf[..1]);
    // Send stk500v2 leave programmer sequence
    let _ = sys::configure_raw(fd, 115200);
    let t = w.monotonic() + 0.100;
    w.pause(t);
    sys::read(fd, &mut buf);
    sys::write(fd, b"\x1b\x01\x00\x01\x0e\x11\x04");
    let t = w.monotonic() + 0.050;
    w.pause(t);
    let n = sys::read(fd, &mut buf);
    let res = if n > 0 { &buf[..n as usize] } else { &buf[..0] };
    log::debug(&format!("Got {} from stk500v2", kiln_proto::pyfmt::bytes_repr(res)));
    match sys::configure_raw(fd, origbaud) {
        Err(e) if sys::value_error(&e).is_some() => Err(Error(e.to_string())),
        _ => Ok(()),
    }
}

/// A connect error that is pyserial's ValueError (custom baud rate), not
/// serialhdl.error: klippy reports it as "Unhandled exception during
/// connect", not as an MCU error.
pub fn is_value_error(e: &Error) -> bool {
    e.0.starts_with(sys::CUSTOM_BAUD_ERROR)
}

/// Kind of a decoded message (re-exported for handlers).
pub fn is_response(m: &Message) -> bool {
    m.kind == Kind::Response
}

#[cfg(test)]
mod tests {
    use super::*;
    use kiln_proto::message::Field;
    use std::cell::RefCell;
    use std::rc::Rc;

    fn msg(name: &str, oid: Option<i64>, t: f64) -> Params {
        let fields = oid.map(|o| vec![Field { name: "oid".into(), value: Value::Int(o), raw: None }]).unwrap_or_default();
        Params {
            msg: Message { id: 0, name: name.into(), kind: Kind::Response, fields, text: None, block: None },
            sent_time: 0.,
            receive_time: t,
            ext_clock: None,
        }
    }

    fn capture() -> Rc<RefCell<Vec<String>>> {
        let recs = Rc::new(RefCell::new(Vec::new()));
        let r = recs.clone();
        log::set_capture(Some(Box::new(move |_, m| r.borrow_mut().push(m.to_string()))));
        recs
    }

    // tools/test_ad5x_log.py test_flood_is_counted (Klipper patch 0005,
    // serialhdl.py SerialReader.handle_default): 15000 messages at 40 a
    // second, 20 in full, the "counted" note, one count line a minute
    #[test]
    fn unhandled_flood_is_counted() {
        let recs = capture();
        let r = SerialReader::new("ifs");
        for i in 0..15000 {
            r.handle_default(&msg("analog_in_state", Some(10 + i % 8), i as f64 / 40.));
        }
        let got = recs.borrow().clone();
        assert_eq!(got.len(), 20 + 1 + 6);
        assert!(got[0].starts_with("mcu 'ifs': got {"), "{}", got[0]);
        assert_eq!(got[20], "mcu 'ifs': more unhandled 'analog_in_state' messages are counted (one line per 60 s)");
        assert!(got[21].starts_with("mcu 'ifs': 2400 more unhandled 'analog_in_state' messages in 60 s; last: {"), "{}", got[21]);
        // another message name has its own 20
        r.handle_default(&msg("other", None, 400.));
        assert!(recs.borrow().last().unwrap().starts_with("mcu 'ifs': got {"));
        log::set_capture(None);
    }

    // tools/test_ad5x_log.py test_disconnect_logs_the_rest: the count held
    // back is logged at disconnect, the table emptied
    #[test]
    fn unhandled_rest_logged_at_disconnect() {
        let recs = capture();
        let r = SerialReader::new("ifs");
        for i in 0..25 {
            r.handle_default(&msg("analog_in_state", None, i as f64));
        }
        let n = recs.borrow().len();
        r.set_script_now(30.);
        r.disconnect();
        assert_eq!(recs.borrow()[n..].to_vec(), vec!["mcu 'ifs': 5 more unhandled 'analog_in_state' messages in 11 s".to_string()]);
        assert!(r.unhandled.lock().unwrap().is_empty());
        log::set_capture(None);
    }
}
