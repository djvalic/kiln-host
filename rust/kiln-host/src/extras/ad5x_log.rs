//! Kiln's klipper/extras/ad5x_log.py (ported from Kiln v1.0.1-next
//! c783e3df): LOG_MODE, the Stats timer taken over from statistics
//! (statistics::take_over_timer at klippy:connect; the Stats line once a
//! minute while active in short mode, every line in extended mode), the
//! RAM ring of the last 120 Stats lines (kept across RESTART: one per
//! process) written ahead of a shutdown (the invoke_shutdown chain:
//! pkg_km1::shutdown_first), after an MCU error while connecting and the
//! latest one at klippy:disconnect, the comms/log-mode file, the saved
//! mode (save_variables ad5x_log_mode, ad5x_log_until) and its expiry.
//! printer.ad5x_log: mode, until. The config reads are kiln-config's shape
//! (modules/kiln.rs), which loads ad5x_mlock first.
//!
//! The mode file is written as klippy does, on the reactor with no pause;
//! in a live run the write goes to the module's thread without a wait
//! (aio_executor::Executor::spawn), the writes in their order, the last
//! one made by klippy:disconnect.
//!
//! In batch mode statistics never starts its timer, so the ring stays
//! empty there: the batch oracle shows the commands, the status, the file
//! and the saved variables; the ring and the dump are this file's tests.

use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::kiln::{self as shape, Plain};
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_reactor::NEVER;
use kiln_serial::log;

use crate::gcode::{cerr, CResult};
use crate::load;
use crate::printer::Host;
use crate::pyval::PyVal;

pub const MODES: [&str; 2] = ["short", "extended"];
const VAR_MODE: &str = "ad5x_log_mode";
const VAR_UNTIL: &str = "ad5x_log_until";
const MAX_HOURS: f64 = 24. * 31.;
// the clock may jump (no RTC; NTP sets it after boot)
const RECHECK: f64 = 600.;
const RING_LEN: usize = 120;

/// One Stats line of the ring: [eventtime, text, written]
#[derive(Clone, Debug)]
pub struct Entry {
    pub t: f64,
    pub text: String,
    pub written: bool,
}

thread_local! {
    // Module level: kept across RESTART and FIRMWARE_RESTART (the module
    // stays imported), deque(maxlen=120); the reactor thread only
    static RING: RefCell<VecDeque<Entry>> = const { RefCell::new(VecDeque::new()) };
}

#[optimize(size)]
fn ring_push(e: Entry) {
    RING.with(|r| {
        let mut r = r.borrow_mut();
        if r.len() == RING_LEN {
            r.pop_front();
        }
        r.push_back(e);
    });
}

/// The ring emptied (tests)
#[optimize(size)]
pub fn ring_clear() {
    RING.with(|r| r.borrow_mut().clear());
}

/// dump_ring's record: the lines not in the log yet (from `since` on),
/// marked written; None when there are none
#[optimize(size)]
pub fn dump_ring_text(reason: &str, since: Option<f64>) -> Option<(usize, String)> {
    RING.with(|r| {
        let mut r = r.borrow_mut();
        // max([e[0] for e in RING if e[2]] or [-1e99])
        let mut last = None;
        for e in r.iter().filter(|e| e.written) {
            if last.is_none_or(|l| e.t > l) {
                last = Some(e.t);
            }
        }
        let last = last.unwrap_or(-1e99);
        let mut lines = Vec::new();
        for e in r.iter_mut() {
            if e.written || since.is_some_and(|s| e.t < s) {
                continue;
            }
            e.written = true;
            let held = if e.t > last { "" } else { "held " };
            lines.push(format!("{held}Stats {}: {}", kiln_py::fmt_f(e.t, 1), e.text));
        }
        if lines.is_empty() {
            return None;
        }
        Some((lines.len(), format!("ad5x_log: {} Stats lines held back ({reason}):\n{}", lines.len(), lines.join("\n"))))
    })
}

// ad5x_log.dump_ring
#[optimize(size)]
pub fn dump_ring(reason: &str, since: Option<f64>) -> usize {
    match dump_ring_text(reason, since) {
        Some((n, text)) => {
            log::info(&text);
            n
        }
        None => 0,
    }
}

/// LogMode.until: a Unix time as LOG_MODE saved it (an int) or as a
/// variables file may have it (a float)
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Until {
    Int(i128),
    Float(f64),
}

impl Until {
    #[optimize(size)]
    fn f(self) -> f64 {
        match self {
            Until::Int(i) => i as f64,
            Until::Float(x) => x,
        }
    }
    #[optimize(size)]
    fn py(self) -> PyVal {
        match self {
            Until::Int(i) => PyVal::Int(i),
            Until::Float(x) => PyVal::Float(x),
        }
    }
    /// "%d" % until
    #[optimize(size)]
    fn pct_d(self) -> String {
        match self {
            Until::Int(i) => i.to_string(),
            Until::Float(x) => kiln_py::fmt_d_float(x).unwrap_or_default(),
        }
    }
}

/// ad5x_log.LogMode (Host.pkg_km1.log)
pub struct LogMode {
    pub mode_file: String,
    pub every: f64,
    pub mode: &'static str,
    pub until: Option<Until>,
    /// the Stats timer was taken over (self.statistics)
    pub statistics: bool,
    pub last_written: f64,
    pub was_active: bool,
    pub session_start: f64,
    pub expire_timer: Option<kiln_reactor::Timer<Host>>,
    /// the mode file's writes in a live run
    pub executor: super::aio_executor::Executor,
}

impl LogMode {
    #[optimize(size)]
    pub fn new(mode_file: String, every: f64, session_start: f64) -> LogMode {
        LogMode {
            mode_file,
            every,
            mode: "short",
            until: None,
            statistics: false,
            last_written: -1e9,
            was_active: false,
            session_start,
            expire_timer: None,
            executor: super::aio_executor::Executor::new("ad5x_log"),
        }
    }

    /// _generate_stats after the collection: the ring entry and the line
    /// to log (the once-a-minute rule)
    #[optimize(size)]
    pub fn stats_line(&mut self, eventtime: f64, stats: &[(bool, String)]) -> Option<String> {
        let active = stats.iter().any(|s| s.0);
        let parts: Vec<&str> = stats.iter().filter(|s| !s.1.is_empty()).map(|s| s.1.as_str()).collect();
        let text = parts.join(" ");
        let mut entry = Entry { t: eventtime, text, written: false };
        let mut line = None;
        if active && (self.mode == "extended" || !self.was_active || eventtime >= self.last_written + self.every) {
            entry.written = true;
            self.last_written = eventtime;
            line = Some(format!("Stats {}: {}", kiln_py::fmt_f(eventtime, 1), entry.text));
        }
        ring_push(entry);
        self.was_active = active;
        line
    }
}

/// _handle_disconnect's line: the latest one, if not written yet
#[optimize(size)]
pub fn disconnect_line() -> Option<String> {
    RING.with(|r| {
        let mut r = r.borrow_mut();
        let e = r.back_mut()?;
        if e.written {
            return None;
        }
        e.written = true;
        Some(format!("Stats {}: {}", kiln_py::fmt_f(e.t, 1), e.text))
    })
}

// ad5x_log.load_config: ad5x_mlock first (the shape), then LogMode.__init__
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = shape::ad5x_log_load_config(p, config)?;
    let c = o.clone().downcast::<Plain>().map_err(|_| load::not_ported("ad5x_log object"))?;
    let val = |k: &str| c.values.iter().find(|(n, _)| n == k).map(|(_, v)| v.clone());
    let mode_file = val("mode_file").map(|v| v.py_str()).unwrap_or_default();
    let every = match val("short_interval") {
        Some(kiln_config::PyVal::Float(f)) => f,
        _ => 60.,
    };
    {
        let b = load::build(p);
        let b = b.borrow();
        let session_start = b.reactor.monotonic();
        let mut lm = LogMode::new(mode_file, every, session_start);
        // self.expire_timer = reactor.register_timer(self._expire)
        lm.expire_timer = Some(b.reactor.register_timer("_expire", Rc::new(expire), NEVER));
        drop(b);
        super::modules(p).borrow_mut().x.pkg_km1.log = Some(lm);
    }
    load::on(p, "klippy:connect", |h, _| {
        handle_connect(h);
        Ok(())
    });
    load::on(p, "klippy:notify_mcu_error", |h, args| {
        if h.pkg_km1.log.is_some() {
            let msg = crate::events::mcu_error_msg(args).unwrap_or("").to_string();
            dump_ring(&msg, None);
        }
        Ok(())
    });
    load::on(p, "klippy:disconnect", |h, _| {
        // A restart or exit: the latest line only (a shutdown wrote the
        // ring already)
        if h.pkg_km1.log.is_some()
            && let Some(l) = disconnect_line()
        {
            log::info(&l);
        }
        // the mode file's writes still queued
        if let Some(l) = h.pkg_km1.log.as_mut() {
            l.executor.join();
        }
        Ok(())
    });
    // printer.invoke_shutdown = self._shutdown_first: pkg_km1::shutdown_first
    load::ported(p, &["LOG_MODE"])?;
    Ok(o)
}

#[optimize(size)]
fn lm(h: &mut Host) -> &mut LogMode {
    h.pkg_km1.log.as_mut().expect("[ad5x_log]")
}

// LogMode._handle_connect: the mode, then the Stats timer taken over
#[optimize(size)]
fn handle_connect(h: &mut Host) {
    load_mode(h);
    let t = super::statistics::take_over_timer(h, "_generate_stats", Rc::new(generate_stats));
    if t.is_none() {
        log::warning("ad5x_log: Klipper's statistics module changed; Stats are logged as upstream does");
        return;
    }
    lm(h).statistics = true;
}

// LogMode._generate_stats
#[optimize(size)]
fn generate_stats(h: &mut Host, eventtime: f64) -> f64 {
    let stats = super::statistics::collect(h, eventtime);
    if let Some(line) = lm(h).stats_line(eventtime, &stats) {
        log::info(&line);
        h.pkg_l.stats.lines += 1;
    }
    eventtime + 1.
}

/// LogMode._shutdown_first (before "Transition to shutdown state")
#[optimize(size)]
pub fn shutdown_first(h: &mut Host) {
    let Some(l) = h.pkg_km1.log.as_ref() else { return };
    if !h.printer.in_shutdown_state {
        dump_ring("shutdown", Some(l.session_start));
    }
}

/// The saved values as _load_mode reads them: (mode, until)
#[optimize(size)]
pub fn saved_mode(mode: Option<&PyVal>, until: Option<&PyVal>, now: f64, now2: f64) -> (&'static str, Option<Until>) {
    let mut m = match mode {
        Some(PyVal::Str(s)) if s == "extended" => "extended",
        _ => "short",
    };
    // isinstance(until, bool) or not isinstance(until, (int, float))
    let u = match until {
        Some(PyVal::Int(i)) => Some(Until::Int(*i)),
        Some(PyVal::Float(x)) => Some(Until::Float(*x)),
        _ => None,
    };
    let mut u = if m != "extended" { None } else { u };
    if let Some(v) = u {
        // not time.time() < until <= time.time() + MAX_HOURS * 3600.
        let x = v.f();
        if !(now < x && x <= now2 + MAX_HOURS * 3600.) {
            // Over, or not a time LOG_MODE could have saved (NaN, 1e300)
            m = "short";
            u = None;
        }
    }
    (m, u)
}

// LogMode._load_mode
#[optimize(size)]
fn load_mode(h: &mut Host) {
    let (mode, until) = {
        let vars = h.savevars.as_ref().map(|s| s.all.as_slice()).unwrap_or(&[]);
        let get = |k: &str| vars.iter().find(|(n, _)| n == k).map(|(_, v)| v);
        let now = crate::live::log::time_time();
        saved_mode(get(VAR_MODE), get(VAR_UNTIL), now, now)
    };
    set(h, mode, until);
}

// LogMode._set
#[optimize(size)]
fn set(h: &mut Host, mode: &'static str, until: Option<Until>) {
    let thread = h.io_in_thread();
    {
        let l = lm(h);
        l.mode = mode;
        l.until = until;
        let (path, text) = (l.mode_file.clone(), mode_text(mode, until));
        if thread {
            l.executor.spawn(Box::new(move || write_mode_file(&path, &text)));
        } else {
            write_mode_file(&path, &text);
        }
    }
    let mut waketime = NEVER;
    if let Some(u) = until {
        let left = u.f() - crate::live::log::time_time();
        waketime = h.monotonic() + kiln_motion::py::max2(0., kiln_motion::py::min2(left, RECHECK));
    }
    if let Some(t) = lm(h).expire_timer.clone() {
        h.reactor.update_timer(&t, waketime);
    }
}

// LogMode._expire
#[optimize(size)]
fn expire(h: &mut Host, eventtime: f64) -> f64 {
    let Some(until) = lm(h).until else { return NEVER };
    let left = until.f() - crate::live::log::time_time();
    if left > 0. {
        return eventtime + kiln_motion::py::min2(left, RECHECK);
    }
    // Not saved: the saved until is past, the next start reads short
    log::info("ad5x_log: extended logging time is over; short again");
    set(h, "short", None);
    NEVER
}

/// The comms/log-mode text ("short" or "extended [until]")
#[optimize(size)]
pub fn mode_text(mode: &str, until: Option<Until>) -> String {
    let mut text = mode.to_string();
    if let Some(u) = until {
        text.push(' ');
        text.push_str(&u.pct_d());
    }
    text.push('\n');
    text
}

/// open(path).read() in text mode: UTF-8, universal newlines; None on
/// any error
#[optimize(size)]
fn read_text(path: &str) -> Option<String> {
    let b = std::fs::read(path).ok()?;
    let s = String::from_utf8(b).ok()?;
    Some(s.replace("\r\n", "\n").replace('\r', "\n"))
}

// LogMode._write_mode_file (its text: mode_text)
#[optimize(size)]
pub(crate) fn write_mode_file(path: &str, text: &str) {
    let dir = std::path::Path::new(path).parent().map(|p| p.to_path_buf()).unwrap_or_default();
    if dir.as_os_str().is_empty() || !dir.is_dir() {
        return;
    }
    if read_text(path).as_deref() == Some(text) {
        return;
    }
    let tmp = format!("{path}.tmp");
    if std::fs::write(&tmp, text).and_then(|_| std::fs::rename(&tmp, path)).is_err() {
        log::warning(&format!("ad5x_log: unable to write {path}"));
    }
}

/// repr() of a saved value (str, None or int)
#[optimize(size)]
fn repr_saved(v: &PyVal) -> String {
    crate::pyval::repr(v)
}

// LogMode._save
#[optimize(size)]
fn save(h: &mut Host, name: &str, value: &PyVal) -> CResult {
    if h.savevars.is_some() {
        h.run_script_from_command(&format!("SAVE_VARIABLE VARIABLE={name} VALUE=\"{}\"", repr_saved(value)))?;
    }
    Ok(())
}

// LogMode._describe
#[optimize(size)]
fn describe(l: &LogMode) -> String {
    match l.until {
        None => format!("Log mode: {}", l.mode),
        Some(u) => {
            // time.localtime(until): the floor of a float
            let tm = crate::live::log::localtime(u.f().floor() as i64);
            format!("Log mode: {} until {:04}-{:02}-{:02} {:02}:{:02}", l.mode, tm.year, tm.mon, tm.mday, tm.hour, tm.min)
        }
    }
}

// LogMode.cmd_LOG_MODE
#[optimize(size)]
pub fn cmd_log_mode(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let Some(mode) = gcmd.get_command_parameters().get("MODE").cloned() else {
        let d = describe(lm(h));
        h.respond_info(&d, true);
        return Ok(());
    };
    let mode = mode.to_lowercase();
    let Some(mode) = MODES.iter().find(|m| **m == mode).copied() else {
        return Err(cerr("LOG_MODE: MODE is short or extended"));
    };
    let c = Check { minval: Some(Num::F(0.)), maxval: Some(Num::F(MAX_HOURS)), ..Check::NONE };
    let hours = gcmd.get_float("HOURS", Some(Some(0.)), c)?.unwrap();
    let mut until = None;
    if mode == "extended" && hours != 0. {
        // round(time.time() + hours * 3600.)
        until = Some(Until::Int((crate::live::log::time_time() + hours * 3600.).round_ties_even() as i128));
    }
    // Saved first: from a G-code command, which may wait for the write
    save(h, VAR_MODE, &PyVal::str(mode))?;
    save(h, VAR_UNTIL, &until.map_or(PyVal::None, |u| u.py()))?;
    set(h, mode, until);
    if mode == "extended" {
        lm(h).last_written = -1e9;
    }
    let d = describe(lm(h));
    h.respond_info(&d, true);
    Ok(())
}

// LogMode.get_status
#[optimize(size)]
pub fn get_status(l: &LogMode) -> PyVal {
    PyVal::dict(vec![("mode", PyVal::str(l.mode)), ("until", l.until.map_or(PyVal::None, |u| u.py()))])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[optimize(size)]
    fn feed(l: &mut LogMode, from: usize, to: usize, idle: std::ops::Range<usize>) -> Vec<String> {
        let mut out = Vec::new();
        for i in from..to {
            let t = 1000. + i as f64;
            let st = vec![(!idle.contains(&i), format!("a={}", kiln_py::fmt_f(t, 1))), (false, String::new()), (false, "sysload=0".into())];
            out.extend(l.stats_line(t, &st));
        }
        out
    }

    // test_ad5x_log.py test_short_once_a_minute_callbacks_every_second,
    // test_idle_logs_nothing_and_first_active_line_is_logged; the dumps
    // and texts against ad5x_log.py's (CPython 3.14: dump_ring after 130
    // lines with an idle spell, the sha1 of each record)
    #[test]
    #[optimize(size)]
    fn stats_ring_short_mode_and_dumps() {
        ring_clear();
        let mut l = LogMode::new("/nonexistent/log-mode".into(), 60., 0.);
        let lines = feed(&mut l, 0, 130, 20..30);
        assert_eq!(lines, vec!["Stats 1000.0: a=1000.0 sysload=0", "Stats 1030.0: a=1030.0 sysload=0", "Stats 1090.0: a=1090.0 sysload=0"]);
        let (n, text) = dump_ring_text("shutdown", Some(1100.)).unwrap();
        assert_eq!(n, 30);
        assert!(text.starts_with("ad5x_log: 30 Stats lines held back (shutdown):\nStats 1100.0: a=1100.0 sysload=0\n"));
        assert_eq!(crate::live::sha1_hex(text.as_bytes()), "2967b0ca18660cf26a61f3bf3f67d51879d1417b");
        // the rest, older than the last line written: "held Stats"
        let (n, text) = dump_ring_text("x", None).unwrap();
        assert_eq!(n, 88);
        assert!(text.starts_with("ad5x_log: 88 Stats lines held back (x):\nheld Stats 1010.0: a=1010.0 sysload=0\n"));
        assert_eq!((text.len(), crate::live::sha1_hex(text.as_bytes())), (3383, "f47b17530f16ca05d916cda8d8190844922e3916".to_string()));
        assert_eq!(dump_ring_text("again", None), None);
        // extended: every active line; the disconnect writes the latest
        // line once
        l.mode = "extended";
        assert_eq!(l.stats_line(2000.5, &[(true, "a=2000.5".into()), (false, "sysload=0".into())]).as_deref(), Some("Stats 2000.5: a=2000.5 sysload=0"));
        assert_eq!(disconnect_line(), None);
        l.mode = "short";
        assert_eq!(l.stats_line(2001.5, &[(true, "b".into())]), None);
        assert_eq!(disconnect_line().as_deref(), Some("Stats 2001.5: b"));
        assert_eq!(disconnect_line(), None);
        ring_clear();
    }

    // test_shutdown_after_restart_leaves_out_the_old_session,
    // test_shutdown_lines_after_the_last_written_are_plain_stats: the
    // ring holds 120 lines, `since` leaves out the ones before
    #[test]
    #[optimize(size)]
    fn stats_ring_session_and_length() {
        ring_clear();
        let mut l = LogMode::new(String::new(), 60., 0.);
        feed(&mut l, 0, 200, 0..0);
        RING.with(|r| assert_eq!(r.borrow().len(), 120));
        let (n, text) = dump_ring_text("shutdown", Some(1190.)).unwrap();
        assert_eq!(n, 10);
        // 1180.0 was written (once a minute): the ten after it are plain
        assert!(text.contains("\nStats 1190.0: ") && !text.contains("held Stats"), "{text}");
        // a line at the same eventtime as the last one written is "held"
        // (CPython: e[0] > last)
        ring_clear();
        for (t, text, written) in [(5., "a", true), (5., "b", false), (6., "c", false)] {
            ring_push(Entry { t, text: text.into(), written });
        }
        assert_eq!(dump_ring_text("dup", None).unwrap().1, "ad5x_log: 2 Stats lines held back (dup):\nheld Stats 5.0: b\nStats 6.0: c");
        ring_clear();
    }

    // test_saved_mode_read_at_start, test_saved_extended_past_until_is_short,
    // test_saved_until_too_far_or_nan_is_short, test_bad_saved_values_are_short
    #[test]
    #[optimize(size)]
    fn saved_mode_rules() {
        let s = |m: &str| PyVal::str(m);
        let now = 1.8e9;
        assert_eq!(saved_mode(Some(&s("extended")), Some(&PyVal::Int(1_800_000_100)), now, now), ("extended", Some(Until::Int(1_800_000_100))));
        assert_eq!(saved_mode(Some(&s("extended")), Some(&PyVal::None), now, now), ("extended", None));
        assert_eq!(saved_mode(Some(&s("extended")), Some(&PyVal::Bool(true)), now, now), ("extended", None));
        assert_eq!(saved_mode(Some(&s("extended")), Some(&PyVal::Int(1_000_000_000)), now, now), ("short", None));
        assert_eq!(saved_mode(Some(&s("extended")), Some(&PyVal::Float(1e300)), now, now), ("short", None));
        assert_eq!(saved_mode(Some(&s("extended")), Some(&PyVal::Float(f64::NAN)), now, now), ("short", None));
        assert_eq!(saved_mode(Some(&s("loud")), Some(&PyVal::Int(1_800_000_100)), now, now), ("short", None));
        assert_eq!(saved_mode(Some(&PyVal::Int(1)), None, now, now), ("short", None));
        assert_eq!(saved_mode(None, None, now, now), ("short", None));
        // 31 days is the limit
        let lim = now + MAX_HOURS * 3600.;
        assert_eq!(saved_mode(Some(&s("extended")), Some(&PyVal::Float(lim)), now, now).0, "extended");
        assert_eq!(saved_mode(Some(&s("extended")), Some(&PyVal::Float(lim + 1.)), now, now).0, "short");
    }

    // test_garbled_mode_file_is_rewritten, test_extended_with_hours_saved_and_expires
    // (the file's text)
    #[test]
    #[optimize(size)]
    fn mode_file_text_and_write() {
        assert_eq!(mode_text("short", None), "short\n");
        assert_eq!(mode_text("extended", Some(Until::Int(1800000000))), "extended 1800000000\n");
        assert_eq!(mode_text("extended", Some(Until::Float(1800000000.9))), "extended 1800000000\n");
        let d = std::env::temp_dir().join(format!("kiln-ad5x-log-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        let path = d.join("log-mode").to_string_lossy().into_owned();
        std::fs::write(&path, b"\xff garbled").unwrap();
        write_mode_file(&path, &mode_text("short", None));
        assert_eq!(std::fs::read_to_string(&path).unwrap(), "short\n");
        write_mode_file(&path, &mode_text("extended", Some(Until::Int(5))));
        assert_eq!(std::fs::read_to_string(&path).unwrap(), "extended 5\n");
        assert!(!d.join("log-mode.tmp").exists());
        // no directory: nothing written
        write_mode_file(&d.join("no/log-mode").to_string_lossy(), "short\n");
        assert!(!d.join("no").exists());
        // A live run's writes (set() spawns them): in the thread, in their
        // order, the last one on the disk after join()
        let mut l = LogMode::new(path.clone(), 60., 0.);
        for t in [mode_text("short", None), mode_text("extended", Some(Until::Int(1))), mode_text("extended", Some(Until::Int(2)))] {
            let p = path.clone();
            l.executor.spawn(Box::new(move || {
                std::thread::sleep(std::time::Duration::from_millis(20));
                write_mode_file(&p, &t);
            }));
        }
        assert_eq!(std::fs::read_to_string(&path).unwrap(), "extended 5\n");
        l.executor.join();
        assert_eq!(std::fs::read_to_string(&path).unwrap(), "extended 2\n");
        let _ = std::fs::remove_dir_all(&d);
    }
}
