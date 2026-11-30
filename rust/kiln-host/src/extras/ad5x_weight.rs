//! Kiln's klipper/extras/ad5x_weight.py (v1.0.1-next c783e3df, v1.1.0's
//! 5710f99f since stage 8 S0): the bed weighing board on its own host UART
//! (/dev/ttyS7, 9600 baud, a text protocol: H1 tares, H7 reads), the
//! background reading (WEIGHT_MONITOR, its baseline) and the
//! `ad5x_weight:sample` event (events.rs); after a hang-up the fd is
//! closed and opened again every RECONNECT_TIME. Stage 7 package W1.
//!
//! The port is dev::tty's `Tty` (a real fd, or the live replay's script)
//! registered with the reactor as `_handle_read`; a request waits on a
//! reactor completion as the Python does, under the module's reactor
//! mutex. The config values are kiln-config's (modules/kiln.rs).

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::kiln::Plain;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_reactor::{Completion, FdHandle, Mutex, Timer, NEVER, NOW};
use kiln_serial::log;

use crate::dev::tty::{Flush, Tty};
use crate::events;
use crate::gcode::{cerr, internal, CResult};
use crate::load;
use crate::printer::Host;
use crate::pyval::PyVal;

/// After the link hangs up (EIO, end of file), try to open it again this
/// often
const RECONNECT_TIME: f64 = 10.;

const COMMANDS: [&str; 4] = ["WEIGHT_TARE", "WEIGHT_READ", "WEIGHT_SEND", "WEIGHT_MONITOR"];

/// AD5XWeight's state (Host.pkg_w1.weight)
pub struct Weight {
    serial_port: String,
    baud: u32,
    reply_timeout: f64,
    send_attempts: i64,
    tare_attempts: i64,
    tare_tolerance: i64,
    counts_per_gram: f64,
    monitor_rate: f64,
    monitor_timeout: f64,
    baseline_tc: f64,
    baseline_band: f64,
    mon_timer: Option<Timer<Host>>,
    mon_rate: f64,
    mon_raw: Option<i128>,
    mon_baseline: Option<f64>,
    mon_force: Option<f64>,
    mon_peak: f64,
    mon_errors: i64,
    mon_samples: i64,
    mon_last_time: Option<f64>,
    fd: Option<Tty>,
    fd_handle: Option<FdHandle<Host>>,
    reconnect_timer: Option<Timer<Host>>,
    reconnect_time: f64,
    rx_buf: Vec<u8>,
    rx_event: Option<Completion<bool>>,
    /// reactor.mutex(), made at first use (it has no other effect)
    mutex: Option<Mutex>,
    last_weight: Option<i128>,
}

/// What `_request` and the functions under `_run` raise: WeightError,
/// or another Python exception (UnicodeEncodeError of a non-ASCII
/// WEIGHT_SEND: gcode's "Internal error on command")
enum Fail {
    Weight(String),
    Other(String),
}

type R<T> = Result<T, Fail>;

#[optimize(size)]
fn werr<T>(msg: String) -> R<T> {
    Err(Fail::Weight(msg))
}

#[optimize(size)]
fn value<'a>(o: &'a Plain, key: &str) -> &'a kiln_config::PyVal {
    &o.values.iter().find(|(k, _)| k == key).expect("ad5x_weight: kiln-config's value").1
}

#[optimize(size)]
fn f(o: &Plain, key: &str) -> f64 {
    match value(o, key) {
        kiln_config::PyVal::Float(v) => *v,
        kiln_config::PyVal::Int(v) => *v as f64,
        v => panic!("ad5x_weight: {key} is {v:?}"),
    }
}

#[optimize(size)]
fn i(o: &Plain, key: &str) -> i64 {
    match value(o, key) {
        kiln_config::PyVal::Int(v) => *v,
        v => panic!("ad5x_weight: {key} is {v:?}"),
    }
}

// ad5x_weight.load_config (AD5XWeight.__init__)
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("ad5x_weight").load_config.unwrap())(p, config)?;
    let w = {
        let pl = o.downcast_ref::<Plain>().expect("ad5x_weight: kiln-config's Plain");
        let monitor_rate = f(pl, "monitor_rate");
        Weight {
            serial_port: value(pl, "serial").py_str(),
            baud: i(pl, "baud") as u32,
            reply_timeout: f(pl, "reply_timeout"),
            send_attempts: i(pl, "send_attempts"),
            tare_attempts: i(pl, "tare_attempts"),
            tare_tolerance: i(pl, "tare_tolerance"),
            counts_per_gram: f(pl, "counts_per_gram"),
            monitor_rate,
            monitor_timeout: f(pl, "monitor_timeout"),
            baseline_tc: f(pl, "baseline_tc"),
            baseline_band: f(pl, "baseline_band"),
            mon_timer: None,
            mon_rate: monitor_rate,
            mon_raw: None,
            mon_baseline: None,
            mon_force: None,
            mon_peak: 0.,
            mon_errors: 0,
            mon_samples: 0,
            mon_last_time: None,
            fd: None,
            fd_handle: None,
            reconnect_timer: None,
            reconnect_time: RECONNECT_TIME,
            rx_buf: Vec::new(),
            rx_event: None,
            mutex: None,
            last_weight: None,
        }
    };
    super::modules(p).borrow_mut().x.pkg_w1.weight = Some(w);
    load::on(p, "klippy:connect", |h, _| {
        handle_connect(h);
        Ok(())
    });
    load::on(p, "klippy:disconnect", |h, _| {
        close(h);
        Ok(())
    });
    load::on(p, "klippy:shutdown", |h, _| {
        monitor_stop(h);
        Ok(())
    });
    load::ported(p, &COMMANDS)?;
    Ok(o)
}

#[optimize(size)]
fn wt(h: &mut Host) -> &mut Weight {
    h.pkg_w1.weight.as_mut().expect("[ad5x_weight]")
}

#[optimize(size)]
fn mutex(h: &mut Host) -> Mutex {
    if h.pkg_w1.weight.as_ref().unwrap().mutex.is_none() {
        let m = h.reactor.mutex(false);
        wt(h).mutex = Some(m);
    }
    wt(h).mutex.clone().unwrap()
}

// ---- Serial link ----

// AD5XWeight._handle_connect
#[optimize(size)]
fn handle_connect(h: &mut Host) {
    let t = h.reactor.register_timer("_weight_reconnect", Rc::new(reconnect), NEVER);
    wt(h).reconnect_timer = Some(t);
    if let Err(e) = open(h) {
        let port = wt(h).serial_port.clone();
        log::warning(&format!("ad5x_weight: not available on {port}: {e}"));
        close(h);
    }
}

// AD5XWeight._open (dev::tty: os.open, the termios settings, no flush)
#[optimize(size)]
fn open(h: &mut Host) -> Result<(), String> {
    let (port, baud) = {
        let w = wt(h);
        (w.serial_port.clone(), w.baud)
    };
    let tty = Tty::open(&port, baud, None).map_err(|e| e.py_str(&port))?;
    let pfd = tty.poll_fd();
    wt(h).fd = Some(tty);
    if let Some(fd) = pfd {
        let fh = h.reactor.register_fd("_handle_read", fd, Rc::new(handle_read), None);
        wt(h).fd_handle = Some(fh);
    }
    Ok(())
}

// AD5XWeight._close
#[optimize(size)]
fn close(h: &mut Host) {
    monitor_stop(h);
    if let Some(t) = wt(h).reconnect_timer.clone() {
        h.reactor.update_timer(&t, NEVER);
    }
    close_fd(h);
}

// AD5XWeight._close_fd
#[optimize(size)]
fn close_fd(h: &mut Host) {
    if let Some(fh) = wt(h).fd_handle.take() {
        h.reactor.unregister_fd(&fh);
    }
    // os.close (an OSError ignored): the Tty's drop
    wt(h).fd = None;
}

// AD5XWeight._hangup: the fd stays readable after a hang-up; closed, and
// opened again every reconnect_time
#[optimize(size)]
fn hangup(h: &mut Host, why: &str) {
    let (port, every) = {
        let w = wt(h);
        (w.serial_port.clone(), w.reconnect_time)
    };
    log::warning(&format!("ad5x_weight: lost {port} ({why}); trying again every {} s", kiln_template::pyfmt::fmt_g(every, 6, false, false)));
    close_fd(h);
    if let Some(t) = wt(h).reconnect_timer.clone() {
        let when = h.monotonic() + every;
        h.reactor.update_timer(&t, when);
    }
    if let Some(ev) = wt(h).rx_event.take() {
        ev.complete(true);
    }
}

// AD5XWeight._reconnect
#[optimize(size)]
fn reconnect(h: &mut Host, eventtime: f64) -> f64 {
    if wt(h).fd.is_some() {
        return NEVER;
    }
    if let Err(e) = open(h) {
        if log::enabled(log::DEBUG) {
            log::debug(&format!("ad5x_weight: {}: {e}", wt(h).serial_port));
        }
        return eventtime + wt(h).reconnect_time;
    }
    log::info(&format!("ad5x_weight: {} open again", wt(h).serial_port));
    NEVER
}

// AD5XWeight._handle_read
#[optimize(size)]
fn handle_read(h: &mut Host, _eventtime: f64) {
    let w = wt(h);
    let Some(tty) = w.fd.as_mut() else { return };
    let mut buf = [0u8; 4096];
    match tty.read(&mut buf) {
        // end of file: a hang-up
        Ok(0) => return hangup(h, "end of file"),
        Ok(n) => w.rx_buf.extend_from_slice(&buf[..n]),
        Err(e) if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::Interrupted) => return,
        Err(e) => return hangup(h, &os_error_str(&e)),
    }
    if let Some(ev) = w.rx_event.take() {
        ev.complete(true);
    }
}

impl Weight {
    // AD5XWeight._answered
    #[optimize(size)]
    fn answered(&self) -> bool {
        self.rx_buf.len() > 12 && find(&self.rx_buf, b"ok").is_some()
    }

    // AD5XWeight._complete
    #[optimize(size)]
    fn complete(&self) -> bool {
        if !self.answered() {
            return false;
        }
        let i = find(&self.rx_buf, b"ok").unwrap();
        let rest = &self.rx_buf[i..];
        rest.contains(&b'\n') || rest.contains(&b'\r')
    }
}

#[optimize(size)]
fn find(hay: &[u8], needle: &[u8]) -> Option<usize> {
    hay.windows(needle.len()).position(|w| w == needle)
}

// AD5XWeight._request (the caller holds the mutex); attempts and timeout
// None: the config's
#[optimize(size)]
fn request(h: &mut Host, cmd: &str, attempts: Option<i64>, timeout: Option<f64>) -> R<String> {
    if wt(h).fd.is_none() {
        return werr("weighing board not connected".into());
    }
    let attempts = attempts.unwrap_or(wt(h).send_attempts);
    let timeout = timeout.unwrap_or(wt(h).reply_timeout);
    for attempt in 0..attempts {
        if wt(h).fd.is_none() {
            // hung up while waiting for the last reply
            return werr("weighing board not connected".into());
        }
        {
            let w = wt(h);
            w.fd.as_mut().unwrap().flush(Flush::Input);
            w.rx_buf.clear();
        }
        if log::enabled(log::DEBUG) {
            log::debug(&format!("ad5x_weight: -> {cmd}"));
        }
        // (cmd + "\n").encode("ascii")
        if let Some((pos, c)) = cmd.chars().enumerate().find(|(_, c)| !c.is_ascii()) {
            return Err(Fail::Other(format!(
                "UnicodeEncodeError: 'ascii' codec can't encode character '{}' in position {pos}: ordinal not in range(128)",
                escape(c)
            )));
        }
        let data = format!("{cmd}\n");
        let wr = wt(h).fd.as_mut().unwrap().write(data.as_bytes());
        if let Err(e) = wr {
            // A G-code error, not a Klipper shutdown
            let port = wt(h).serial_port.clone();
            return werr(format!("can't write to {port}: {}", os_error_str(&e)));
        }
        // Wait while bytes keep arriving, at most reply_timeout between
        // reads, until the reply is complete.
        while !wt(h).complete() {
            let n = wt(h).rx_buf.len();
            let end = h.monotonic() + timeout;
            while wt(h).rx_buf.len() == n && wt(h).fd.is_some() {
                if h.monotonic() >= end {
                    break;
                }
                let ev = h.reactor.completion::<bool>();
                wt(h).rx_event = Some(ev.clone());
                if let Err(e) = ev.wait(h, end) {
                    crate::printer::not_ported_pause_pub(&e);
                }
                wt(h).rx_event = None;
            }
            if wt(h).rx_buf.len() == n {
                break;
            }
        }
        if wt(h).answered() {
            let reply = kiln_py::strip(&kiln_py::decode_ascii_replace(&wt(h).rx_buf)).to_string();
            if log::enabled(log::DEBUG) {
                log::debug(&format!("ad5x_weight: <- {reply}"));
            }
            return Ok(reply);
        }
        log::info(&format!("ad5x_weight: no reply to {cmd} (attempt {})", attempt + 1));
    }
    werr(format!("no reply to {cmd}"))
}

/// A character as UnicodeEncodeError's message writes it (\\xhh,
/// \\uhhhh, \\Uhhhhhhhh)
#[optimize(size)]
pub(crate) fn escape(c: char) -> String {
    let u = c as u32;
    if u <= 0xff {
        format!("\\x{u:02x}")
    } else if u <= 0xffff {
        format!("\\u{u:04x}")
    } else {
        format!("\\U{u:08x}")
    }
}

/// str(e) of the OSError os.write raises (no file name)
#[optimize(size)]
pub(crate) fn os_error_str(e: &std::io::Error) -> String {
    match e.raw_os_error() {
        Some(n) => format!("[Errno {n}] {}", kiln_serial::sys::py_strerror(n)),
        None => e.to_string(),
    }
}

/// int(s) of a reply field (Python's int: underscores, signs)
#[optimize(size)]
fn py_int(s: &str) -> Option<i128> {
    kiln_py::parse_int(s).ok()
}

// AD5XWeight._read_weight
#[optimize(size)]
fn read_weight(h: &mut Host) -> R<i128> {
    let reply = request(h, "H7", None, None)?;
    // The reading is the fifth space-separated field, as stock reads it.
    let fields = kiln_py::split(&reply);
    match fields.get(4).and_then(|s| py_int(s)) {
        Some(v) => {
            wt(h).last_weight = Some(v);
            Ok(v)
        }
        None => werr(format!("bad H7 reply: {}", kiln_py::repr_str(&reply))),
    }
}

// AD5XWeight._tare
#[optimize(size)]
fn tare(h: &mut Host) -> R<i128> {
    let n = wt(h).tare_attempts;
    for attempt in 0..n {
        request(h, "H1", None, None)?;
        let w = read_weight(h)?;
        if w.abs() < wt(h).tare_tolerance as i128 {
            log::info(&format!("ad5x_weight: tared, reading {w}"));
            return Ok(w);
        }
        log::info(&format!("ad5x_weight: tare attempt {}, reading {w}", attempt + 1));
    }
    let last = match wt(h).last_weight {
        Some(v) => v.to_string(),
        None => "None".into(),
    };
    werr(format!("Leveling sensor cannot be cleared (reading {last}). Check the bed is clear and the sensor."))
}

// AD5XWeight._run: with self.mutex, a WeightError as a G-code error
#[optimize(size)]
fn run<T>(h: &mut Host, func: impl FnOnce(&mut Host) -> R<T>) -> Result<T, kiln_motion::CommandError> {
    let m = mutex(h);
    if let Err(e) = m.lock(h) {
        crate::printer::not_ported_pause_pub(&e);
    }
    let r = func(h);
    m.unlock();
    match r {
        Ok(v) => Ok(v),
        Err(Fail::Weight(e)) => Err(cerr(format!("ad5x_weight: {e}"))),
        Err(Fail::Other(e)) => Err(internal(e)),
    }
}

// ---- For other modules (W2's ad5x_zestimate) ----

/// weight._run(weight._request, cmd): the reply text
#[optimize(size)]
pub fn run_request(h: &mut Host, cmd: &str) -> Result<String, kiln_motion::CommandError> {
    run(h, |h| request(h, cmd, None, None))
}

/// weight._run(weight._tare): the reading after the tare
#[optimize(size)]
pub fn run_tare(h: &mut Host) -> Result<i128, kiln_motion::CommandError> {
    run(h, tare)
}

/// weight.counts_per_gram
#[optimize(size)]
pub fn counts_per_gram(h: &Host) -> f64 {
    h.pkg_w1.weight.as_ref().expect("[ad5x_weight]").counts_per_gram
}

// ---- Background reading ----

// AD5XWeight.monitor_start (public since plugin API 1.10)
#[optimize(size)]
pub fn monitor_start(h: &mut Host, rate: Option<f64>) {
    let w = wt(h);
    // rate or self.monitor_rate
    w.mon_rate = match rate {
        Some(r) if r != 0. => r,
        _ => w.monitor_rate,
    };
    if w.mon_timer.is_none() {
        w.mon_raw = None;
        w.mon_baseline = None;
        w.mon_force = None;
        w.mon_last_time = None;
        w.mon_peak = 0.;
        let t = h.reactor.register_timer("_monitor_event", Rc::new(monitor_event), NOW);
        wt(h).mon_timer = Some(t);
    }
}

// AD5XWeight.monitor_stop
#[optimize(size)]
pub fn monitor_stop(h: &mut Host) {
    let Some(w) = h.pkg_w1.weight.as_mut() else { return };
    if let Some(t) = w.mon_timer.take() {
        h.reactor.unregister_timer(&t);
    }
}

// AD5XWeight.monitor_reset_peak
#[optimize(size)]
pub fn monitor_reset_peak(h: &mut Host) {
    wt(h).mon_peak = 0.;
}

// AD5XWeight.monitor_rebase: start the baseline again from the next
// reading (after the bed was touched, a pause, a tool change)
#[optimize(size)]
pub fn monitor_rebase(h: &mut Host) {
    let w = wt(h);
    w.mon_baseline = None;
    w.mon_last_time = None;
}

// AD5XWeight._monitor_read
#[optimize(size)]
fn monitor_read(h: &mut Host) -> R<(i128, i128)> {
    let timeout = wt(h).monitor_timeout;
    let reply = request(h, "H7", Some(1), Some(timeout))?;
    let fields = kiln_py::split(&reply);
    let v = fields.iter().position(|s| *s == "ok.").and_then(|i| {
        let raw = py_int(fields.get(i + 1)?)?;
        let grams = py_int(fields.get(i + 2)?)?;
        Some((raw, grams))
    });
    match v {
        Some(v) => Ok(v),
        None => werr(format!("bad H7 reply: {}", kiln_py::repr_str(&reply))),
    }
}

// AD5XWeight._monitor_event
#[optimize(size)]
fn monitor_event(h: &mut Host, _eventtime: f64) -> f64 {
    let start = h.monotonic();
    let m = mutex(h);
    if wt(h).fd.is_some() && !m.test() {
        if let Err(e) = m.lock(h) {
            crate::printer::not_ported_pause_pub(&e);
        }
        let r = monitor_read(h);
        m.unlock();
        match r {
            Err(Fail::Weight(e)) => {
                wt(h).mon_errors += 1;
                if log::enabled(log::DEBUG) {
                    log::debug(&format!("ad5x_weight: monitor: {e}"));
                }
            }
            Err(Fail::Other(e)) => panic!("kiln-host: ad5x_weight's monitor: {e}"),
            Ok((raw, grams)) => {
                if wt(h).mon_timer.is_none() {
                    // stopped while reading
                    return NEVER;
                }
                let now = h.monotonic();
                monitor_sample(h, now, raw, grams);
            }
        }
    }
    if wt(h).mon_timer.is_none() {
        return NEVER;
    }
    let rate = wt(h).mon_rate;
    kiln_motion::py::max2(start + 1. / rate, h.monotonic() + 0.02)
}

// AD5XWeight._monitor_sample
#[optimize(size)]
fn monitor_sample(h: &mut Host, now: f64, raw: i128, grams: i128) {
    let force = wt(h).sample(now, raw, grams);
    if let Err(e) = events::send_weight_sample(h, now, kiln_py::int_to_i64(raw), force) {
        panic!("kiln-host: ad5x_weight:sample handler: {}", e.msg);
    }
}

impl Weight {
    /// _monitor_sample up to the event: the force sent
    #[optimize(size)]
    fn sample(&mut self, now: f64, raw: i128, grams: i128) -> f64 {
        self.mon_samples += 1;
        self.last_weight = Some(grams);
        // raw - self.mon_baseline: int - float, the int as a float
        let rawf = raw as f64;
        if self.mon_baseline.is_none() {
            self.mon_baseline = Some(rawf);
        }
        let force = (rawf - self.mon_baseline.unwrap()) / self.counts_per_gram;
        if force.abs() < self.baseline_band
            && let Some(last) = self.mon_last_time
        {
            // Follow slow drift only: a push past the band leaves the
            // baseline where it was
            let a = kiln_motion::py::min2(1., (now - last) / self.baseline_tc);
            let b = self.mon_baseline.unwrap();
            self.mon_baseline = Some(b + a * (rawf - b));
        }
        self.mon_last_time = Some(now);
        self.mon_raw = Some(raw);
        self.mon_force = Some(force);
        self.mon_peak = kiln_motion::py::max2(self.mon_peak, force.abs());
        force
    }
}

/// get_status's values (AD5XWeight.get_status)
struct Status {
    connected: bool,
    weight: Option<i128>,
    monitor: bool,
    rate: f64,
    raw: Option<i128>,
    baseline: Option<f64>,
    force: Option<f64>,
    peak: f64,
    samples: i64,
    errors: i64,
    counts_per_gram: f64,
}

#[optimize(size)]
fn rnd(v: Option<f64>) -> Option<f64> {
    v.map(|x| kiln_py::round_ndigits(x, 1))
}

#[optimize(size)]
fn status_of(w: &Weight) -> Status {
    let monitor = w.mon_timer.is_some();
    Status {
        connected: w.fd.is_some(),
        weight: w.last_weight,
        monitor,
        rate: if monitor { w.mon_rate } else { 0. },
        raw: w.mon_raw,
        baseline: rnd(w.mon_baseline),
        force: rnd(w.mon_force),
        peak: kiln_py::round_ndigits(w.mon_peak, 1),
        samples: w.mon_samples,
        errors: w.mon_errors,
        counts_per_gram: w.counts_per_gram,
    }
}

// AD5XWeight.get_status
#[optimize(size)]
pub fn get_status(h: &Host, _eventtime: f64) -> Option<PyVal> {
    let w = h.pkg_w1.weight.as_ref()?;
    let s = status_of(w);
    let oi = |v: Option<i128>| v.map(PyVal::Int).unwrap_or(PyVal::None);
    let of = |v: Option<f64>| v.map(PyVal::Float).unwrap_or(PyVal::None);
    let items = vec![
        ("connected", PyVal::Bool(s.connected)),
        ("weight", oi(s.weight)),
        ("monitor", PyVal::Bool(s.monitor)),
        ("rate", PyVal::Float(s.rate)),
        ("raw", oi(s.raw)),
        ("baseline", of(s.baseline)),
        ("force", of(s.force)),
        ("peak", PyVal::Float(s.peak)),
        ("samples", PyVal::Int(s.samples as i128)),
        ("errors", PyVal::Int(s.errors as i128)),
        ("counts_per_gram", PyVal::Float(s.counts_per_gram)),
    ];
    Some(PyVal::Dict(items.into_iter().map(|(k, v)| (PyVal::str(k), v)).collect()))
}

// ---- G-code commands ----

#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    h.pkg_w1.weight.as_ref()?;
    Some(match name {
        "WEIGHT_TARE" => cmd_weight_tare(h, gcmd),
        "WEIGHT_READ" => cmd_weight_read(h, gcmd),
        "WEIGHT_MONITOR" => cmd_weight_monitor(h, gcmd),
        "WEIGHT_SEND" => cmd_weight_send(h, gcmd),
        _ => return None,
    })
}

// AD5XWeight.cmd_WEIGHT_TARE
#[optimize(size)]
fn cmd_weight_tare(h: &mut Host, _gcmd: &GCodeCommand) -> CResult {
    kiln_motion::toolhead::wait_moves(h);
    let w = run(h, tare)?;
    h.respond_info(&format!("Bed weight tared, reading {w}"), true);
    Ok(())
}

// AD5XWeight.cmd_WEIGHT_READ
#[optimize(size)]
fn cmd_weight_read(h: &mut Host, _gcmd: &GCodeCommand) -> CResult {
    let w = run(h, read_weight)?;
    h.respond_info(&format!("Bed weight reading {w}"), true);
    Ok(())
}

// AD5XWeight.cmd_WEIGHT_MONITOR
#[optimize(size)]
fn cmd_weight_monitor(h: &mut Host, gcmd: &GCodeCommand) -> CResult {
    let start = gcmd.get_int("START", Some(None), Check::NONE)?;
    match start {
        Some(s) if s != 0 => {
            let dflt = wt(h).monitor_rate;
            let c = Check { minval: Some(Num::F(0.5)), maxval: Some(Num::F(10.)), ..Check::NONE };
            let rate = gcmd.get_float("RATE", Some(Some(dflt)), c)?;
            monitor_start(h, rate);
        }
        Some(_) => monitor_stop(h),
        None => {}
    }
    if gcmd.get_int("RESET_PEAK", Some(Some(0)), Check::NONE)? != Some(0) {
        monitor_reset_peak(h);
    }
    if gcmd.get_int("REBASE", Some(Some(0)), Check::NONE)? != Some(0) {
        monitor_rebase(h);
    }
    let st = status_of(wt(h));
    let on = if st.monitor { format!("on ({}/s)", kiln_py::fmt_f(st.rate, 1)) } else { "off".into() };
    let s = |v: Option<f64>| v.map(kiln_py::repr).unwrap_or_else(|| "None".into());
    let msg = format!(
        "Bed force monitor {on}: force {} g, peak {} g, {} readings, {} errors",
        s(st.force),
        kiln_py::repr(st.peak),
        st.samples,
        st.errors
    );
    h.respond_info(&msg, true);
    Ok(())
}

// AD5XWeight.cmd_WEIGHT_SEND
#[optimize(size)]
fn cmd_weight_send(h: &mut Host, gcmd: &GCodeCommand) -> CResult {
    let cmd = gcmd.get("CMD", None)?.unwrap();
    let cmd = kiln_py::strip(&cmd).to_string();
    if !cmd.starts_with('H') {
        return Err(gcmd.error("WEIGHT_SEND: CMD must start with H".into()));
    }
    let reply = run(h, |h| request(h, &cmd, None, None))?;
    h.respond_info(&reply, true);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[optimize(size)]
    fn w() -> Weight {
        Weight {
            serial_port: "/dev/ttyS7".into(),
            baud: 9600,
            reply_timeout: 1.,
            send_attempts: 5,
            tare_attempts: 10,
            tare_tolerance: 31,
            counts_per_gram: 56.,
            monitor_rate: 5.,
            monitor_timeout: 0.3,
            baseline_tc: 30.,
            baseline_band: 100.,
            mon_timer: None,
            mon_rate: 5.,
            mon_raw: None,
            mon_baseline: None,
            mon_force: None,
            mon_peak: 0.,
            mon_errors: 0,
            mon_samples: 0,
            mon_last_time: None,
            fd: None,
            fd_handle: None,
            reconnect_timer: None,
            reconnect_time: RECONNECT_TIME,
            rx_buf: Vec::new(),
            rx_event: None,
            mutex: None,
            last_weight: None,
        }
    }

    // _answered and _complete on the replies of issue #69 (values from
    // CPython 3.14 running the two methods)
    #[test]
    #[optimize(size)]
    fn reply_complete() {
        let mut x = w();
        let cases: [(&[u8], bool, bool); 8] = [
            (b"command H7 ok. 8", true, false),
            (b"command H7 ok. 8596371 60 g \r\n", true, true),
            (b"command H1 ok. \r\n", true, true),
            (b"ok\n", false, false),
            (b"\r\ncommand H7 o", false, false),
            (b"command H7 no 12\r\n", false, false),
            (b"xxxxxxxxxxxok", true, false),
            (b"xxxxxxxxxxxxok\r", true, true),
        ];
        assert_eq!(escape('\u{e9}'), "\\xe9");
        assert_eq!(escape('\u{1f600}'), "\\U0001f600");
        for (b, ans, comp) in cases {
            x.rx_buf = b.to_vec();
            assert_eq!((x.answered(), x.complete()), (ans, comp), "{:?}", String::from_utf8_lossy(b));
        }
    }

    // test_ad5x_weight.py's baseline checks: 20 s of slow drift, a 400 g
    // push, the same again, a 300 g pull (counts_per_gram 56, baseline_tc
    // 10); every value as CPython's _monitor_sample gives it
    #[test]
    #[optimize(size)]
    fn monitor_baseline() {
        let mut x = w();
        x.baseline_tc = 10.;
        let r = kiln_py::repr;
        let mut t = 0.;
        for i in 0..100 {
            t += 0.2;
            x.sample(t, 8600000 + i * 10, 0);
        }
        assert_eq!(r(t), "19.99999999999996");
        assert_eq!((r(x.mon_force.unwrap()), r(x.mon_baseline.unwrap()), r(x.mon_peak)), ("7.72030287994338".into(), "8600566.309777949".into(), "7.72030287994338".into()));
        let push = 8600000 + 1000 + 56 * 400;
        assert_eq!(r(x.sample(t + 0.2, push, 0)), "407.74446825091064");
        assert_eq!(r(x.mon_baseline.unwrap()), "8600566.309777949");
        assert_eq!(r(x.sample(t + 0.4, push, 0)), "407.74446825091064");
        assert_eq!(r(x.sample(t + 0.6, 8600000 + 1000 - 56 * 300, 0)), "-292.25553174908936");
        assert_eq!((r(x.mon_baseline.unwrap()), r(x.mon_peak), x.mon_samples), ("8600566.309777949".into(), "407.74446825091064".into(), 103));
    }

    // the defaults (baseline_tc 30) on noisy counts every 0.21 s: the
    // baseline's `+= a * (raw - baseline)` as Python orders it (CPython's
    // values; `baseline * (1 - a) + a * raw` ends 8 ulp away)
    #[test]
    #[optimize(size)]
    fn monitor_baseline_noise() {
        let mut x = w();
        let r = kiln_py::repr;
        let mut t = 1000.;
        for i in 0..50i128 {
            t += 0.21;
            x.sample(t, 8596371 + (i * 7919) % 301 - 150, 0);
        }
        assert_eq!(r(t), "1010.5000000000018");
        assert_eq!(r(x.mon_baseline.unwrap()), "8596264.872213615");
        assert_eq!(r(x.mon_force.unwrap()), "-0.03366806241683662");
        assert_eq!(r(x.mon_peak), "4.947349232122568");
    }

    // get_status' round(v, 1) (CPython: round(-0.04, 1) == -0.0,
    // round(8596315.45, 1) == 8596315.4, round(0.25, 1) == 0.2)
    #[test]
    #[optimize(size)]
    fn status_rounding() {
        let mut x = w();
        x.mon_force = Some(-0.04);
        x.mon_baseline = Some(8596315.45);
        x.mon_peak = 0.25;
        let s = status_of(&x);
        assert_eq!(kiln_py::repr(s.force.unwrap()), "-0.0");
        assert_eq!(kiln_py::repr(s.baseline.unwrap()), "8596315.4");
        assert_eq!(kiln_py::repr(s.peak), "0.2");
        assert_eq!(s.rate, 0.);
    }
}
