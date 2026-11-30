//! Minimal logging in klippy's form: one message per line, no prefix
//! (klippy.log has none either). Level as Python's logging: debug lines only
//! with `-v`. Errors from the C side (pyhelper.c `errorf`/`report_errno`)
//! land here too, as in klippy.

use std::io::Write;
use std::sync::Mutex;
use std::sync::atomic::{AtomicU8, Ordering};

pub const DEBUG: u8 = 10;
pub const INFO: u8 = 20;
pub const WARNING: u8 = 30;
pub const ERROR: u8 = 40;

static LEVEL: AtomicU8 = AtomicU8::new(INFO);
static SINK: Mutex<Option<Box<dyn Write + Send>>> = Mutex::new(None);

/// A capture of this thread's records (level, message) instead of the
/// sink: kiln-host --live-replay's trace
pub type Capture = Box<dyn Fn(u8, &str)>;

thread_local! {
    static CAPTURE: std::cell::RefCell<Option<Capture>> = const { std::cell::RefCell::new(None) };
}

/// Capture this thread's records (None: back to the sink)
pub fn set_capture(f: Option<Capture>) {
    CAPTURE.with(|c| *c.borrow_mut() = f);
}

pub fn set_level(level: u8) {
    LEVEL.store(level, Ordering::Relaxed);
}

/// Log to this writer instead of stderr.
pub fn set_sink(w: Box<dyn Write + Send>) {
    *SINK.lock().unwrap() = Some(w);
}

pub fn enabled(level: u8) -> bool {
    level >= LEVEL.load(Ordering::Relaxed)
}

pub fn log(level: u8, msg: &str) {
    if !enabled(level) {
        return;
    }
    let captured = CAPTURE.with(|c| match c.try_borrow() {
        Ok(g) => match g.as_ref() {
            Some(f) => {
                f(level, msg);
                true
            }
            None => false,
        },
        Err(_) => false,
    });
    if captured {
        return;
    }
    let mut g = SINK.lock().unwrap();
    match g.as_mut() {
        Some(w) => {
            let _ = writeln!(w, "{msg}");
            let _ = w.flush();
        }
        None => {
            let _ = writeln!(std::io::stderr(), "{msg}");
        }
    }
}

pub fn debug(msg: &str) {
    log(DEBUG, msg)
}
pub fn info(msg: &str) {
    log(INFO, msg)
}
pub fn warning(msg: &str) {
    log(WARNING, msg)
}
pub fn error(msg: &str) {
    log(ERROR, msg)
}

/// `logging.exception(header)`: the header, Python's traceback (not
/// reproduced) and the exception line `PYTYPE: MSG`
pub fn exception(header: &str, pytype: &str, msg: &str) {
    error(&format!("{header}\nTraceback (most recent call last):\n  (kiln-host: no Python traceback)\n{pytype}: {msg}"));
}

/// logging.exception(header) where header ends in a newline (logging adds
/// none before the traceback; the live replay's trace keeps it)
pub fn exception_nl(header: &str, pytype: &str, msg: &str) {
    error(&format!("{header}Traceback (most recent call last):\n  (kiln-host: no Python traceback; the message ends in a newline)\n{pytype}: {msg}"));
}
