//! queuelogger.py: the log written by a background thread
//! (`QueueHandler` puts each formatted record in a queue, `QueueListener`
//! writes it), through Python's `TimedRotatingFileHandler(filename,
//! when='midnight', backupCount=5)` (Python 3.14's logging/handlers.py:
//! computeRollover, shouldRollover, doRollover, getFilesToDelete), and
//! the rollover header (`set_rollover_info`, written at the top of each
//! day's file).
//!
//! kiln-serial's log (every log line of kiln-host) goes into the queue: a
//! record is what one `log::log` call writes (a multi-line message is one
//! record, as a Python LogRecord). Times are local (time.localtime, TZ).

use std::collections::BTreeMap;
use std::io::Write;
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex};

/// _MIDNIGHT, interval for when='midnight'
const DAY: i64 = 24 * 60 * 60;
const BACKUP_COUNT: usize = 5;

/// struct tm fields Python's time tuple has
#[derive(Clone, Copy, Debug)]
pub struct Tm {
    pub year: i32,
    pub mon: i32,
    pub mday: i32,
    pub hour: i32,
    pub min: i32,
    pub sec: i32,
    /// tm_wday (0 Sunday) and Python's tm_wday (0 Monday)
    pub wday: i32,
    pub isdst: bool,
}

/// time.localtime(t)
pub fn localtime(t: i64) -> Tm {
    let tt = t as libc::time_t;
    // SAFETY: localtime_r into a zeroed struct tm
    let mut tm: libc::tm = unsafe { std::mem::zeroed() };
    if super::replay::active() {
        // the live replay's FixedTime.localtime: gmtime
        unsafe { libc::gmtime_r(&tt, &mut tm) };
    } else {
        unsafe { libc::localtime_r(&tt, &mut tm) };
    }
    Tm {
        year: tm.tm_year + 1900,
        mon: tm.tm_mon + 1,
        mday: tm.tm_mday,
        hour: tm.tm_hour,
        min: tm.tm_min,
        sec: tm.tm_sec,
        wday: tm.tm_wday,
        isdst: tm.tm_isdst > 0,
    }
}

/// time.time()
pub fn time_time() -> f64 {
    // the live replay's fixed wall clock (time.time() 0)
    if super::replay::active() {
        return 0.;
    }
    let d = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default();
    d.as_secs_f64()
}

const DAYS: [&str; 7] = ["Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"];
const MONTHS: [&str; 12] = ["Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"];

/// time.asctime(tm): "%.3s %.3s%3d %.2d:%.2d:%.2d %d"
pub fn asctime(tm: &Tm) -> String {
    format!(
        "{} {}{:3} {:02}:{:02}:{:02} {}",
        DAYS[tm.wday.rem_euclid(7) as usize],
        MONTHS[(tm.mon - 1).clamp(0, 11) as usize],
        tm.mday,
        tm.hour,
        tm.min,
        tm.sec,
        tm.year
    )
}

/// time.strftime("%Y-%m-%d", tm)
fn ymd(tm: &Tm) -> String {
    format!("{:04}-{:02}-{:02}", tm.year, tm.mon, tm.mday)
}

/// TimedRotatingFileHandler.computeRollover(currentTime), when='midnight'
pub fn compute_rollover(current_time: i64) -> i64 {
    let t = localtime(current_time);
    let mut r = DAY - ((t.hour as i64 * 60 + t.min as i64) * 60 + t.sec as i64);
    if r <= 0 {
        r += DAY;
    }
    // (result += self.interval - _MIDNIGHT: 0 for 'midnight')
    let mut result = current_time + r;
    let dst_now = t.isdst;
    let dst_at_rollover = localtime(result).isdst;
    if dst_now != dst_at_rollover {
        let addend = if !dst_now {
            // DST kicks in before next rollover: deduct an hour
            if !localtime(result - 3600).isdst { 0 } else { -3600 }
        } else {
            3600
        };
        result += addend;
    }
    result
}

/// The `^\d{4}-\d{2}-\d{2}$` suffix (extMatch, fullmatch)
fn is_date_suffix(s: &str) -> bool {
    let b = s.as_bytes();
    b.len() == 10
        && b.iter().enumerate().all(|(i, c)| if i == 4 || i == 7 { *c == b'-' } else { c.is_ascii_digit() })
}

/// The handler's state (the writer thread's; the rollover info and time
/// are shared with the main thread)
struct Handler {
    base_filename: String,
    stream: Option<std::fs::File>,
}

struct Shared {
    rollover_at: i64,
    rollover_info: BTreeMap<String, String>,
}

/// queuelogger.QueueListener (with the QueueHandler that feeds it)
pub struct BgLogger {
    tx: Mutex<Option<Sender<Option<String>>>>,
    thread: Mutex<Option<std::thread::JoinHandle<()>>>,
    shared: Arc<Mutex<Shared>>,
    pub base_filename: String,
}

fn open_append(path: &str) -> std::io::Result<std::fs::File> {
    std::fs::OpenOptions::new().create(true).append(true).open(path)
}

/// os.path.abspath (FileHandler's baseFilename)
fn abspath(p: &str) -> String {
    let path = std::path::Path::new(p);
    let full = if path.is_absolute() {
        path.to_path_buf()
    } else {
        std::env::current_dir().unwrap_or_default().join(path)
    };
    // normpath: "." and ".." components
    let mut out: Vec<std::ffi::OsString> = Vec::new();
    for c in full.components() {
        use std::path::Component::*;
        match c {
            RootDir => out.clear(),
            CurDir => {}
            ParentDir => {
                out.pop();
            }
            Normal(s) => out.push(s.to_os_string()),
            Prefix(_) => {}
        }
    }
    let mut s = String::from("/");
    s.push_str(&out.iter().map(|o| o.to_string_lossy().into_owned()).collect::<Vec<_>>().join("/"));
    s
}

impl Handler {
    /// shouldRollover
    fn should_rollover(&self, sh: &mut Shared) -> bool {
        let t = time_time() as i64;
        if t >= sh.rollover_at {
            // Never rollover anything other than regular files
            if let Ok(m) = std::fs::metadata(&self.base_filename)
                && !m.is_file()
            {
                sh.rollover_at = compute_rollover(t);
                return false;
            }
            return true;
        }
        false
    }

    /// getFilesToDelete
    fn files_to_delete(&self) -> Vec<String> {
        let p = std::path::Path::new(&self.base_filename);
        let dir = p.parent().map(|d| d.to_path_buf()).unwrap_or_default();
        let base = p.file_name().map(|b| b.to_string_lossy().into_owned()).unwrap_or_default();
        let prefix = format!("{base}.");
        let mut result: Vec<String> = Vec::new();
        if let Ok(rd) = std::fs::read_dir(&dir) {
            for e in rd.flatten() {
                let name = e.file_name().to_string_lossy().into_owned();
                if let Some(suffix) = name.strip_prefix(&prefix)
                    && is_date_suffix(suffix)
                {
                    result.push(dir.join(&name).to_string_lossy().into_owned());
                }
            }
        }
        if result.len() < BACKUP_COUNT {
            return Vec::new();
        }
        kiln_py::sort(&mut result);
        result.truncate(result.len() - BACKUP_COUNT);
        result
    }

    /// doRollover (Python 3.14's: rolloverAt moves on before the
    /// "already rolled over" check)
    fn do_rollover(&mut self, sh: &mut Shared) {
        let current_time = time_time() as i64;
        let t = sh.rollover_at - DAY;
        let mut tt = localtime(t);
        let dst_now = localtime(current_time).isdst;
        if dst_now != tt.isdst {
            let addend = if dst_now { 3600 } else { -3600 };
            tt = localtime(t + addend);
        }
        let dfn = format!("{}.{}", self.base_filename, ymd(&tt));
        sh.rollover_at = compute_rollover(current_time);
        if std::path::Path::new(&dfn).exists() {
            // Already rolled over.
            return;
        }
        self.stream = None;
        if std::path::Path::new(&self.base_filename).exists() {
            let _ = std::fs::rename(&self.base_filename, &dfn);
        }
        for s in self.files_to_delete() {
            let _ = std::fs::remove_file(s);
        }
        self.stream = open_append(&self.base_filename).ok();
    }

    /// FileHandler.emit (the record and the terminator, then flush)
    fn write(&mut self, msg: &str) {
        if self.stream.is_none() {
            self.stream = open_append(&self.base_filename).ok();
        }
        if let Some(f) = self.stream.as_mut() {
            let _ = f.write_all(msg.as_bytes());
            let _ = f.flush();
        }
    }

    /// QueueListener.handle(record): BaseRotatingHandler.emit, with the
    /// header after a rollover (QueueListener.doRollover)
    fn emit(&mut self, shared: &Mutex<Shared>, msg: &str) {
        let header = {
            let mut sh = shared.lock().unwrap();
            if self.should_rollover(&mut sh) {
                let before = sh.rollover_at;
                self.do_rollover(&mut sh);
                if sh.rollover_at <= before {
                    None
                } else {
                    let mut lines: Vec<String> = sh.rollover_info.values().cloned().collect();
                    lines.push(format!("=============== Log rollover at {} ===============", asctime(&localtime(time_time() as i64))));
                    Some(lines.join("\n"))
                }
            } else {
                None
            }
        };
        if let Some(h) = header {
            self.write(&format!("{h}\n"));
        }
        self.write(msg);
    }
}

fn bg_thread(mut h: Handler, shared: Arc<Mutex<Shared>>, rx: Receiver<Option<String>>) {
    while let Ok(Some(msg)) = rx.recv() {
        h.emit(&shared, &msg);
    }
}

/// QueueHandler: a record per `log::log` call (writeln then flush)
struct QueueWriter {
    tx: Sender<Option<String>>,
    buf: Vec<u8>,
}

impl Write for QueueWriter {
    fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
        self.buf.extend_from_slice(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        if !self.buf.is_empty() {
            let msg = String::from_utf8_lossy(&self.buf).into_owned();
            self.buf.clear();
            let _ = self.tx.send(Some(msg));
        }
        Ok(())
    }
}

static MAIN: Mutex<Option<Arc<BgLogger>>> = Mutex::new(None);

/// The logger set up by `setup_bg_logging` (None: no -l)
pub fn bglogger() -> Option<Arc<BgLogger>> {
    MAIN.lock().unwrap().clone()
}

/// queuelogger.setup_bg_logging(filename, debuglevel)
pub fn setup_bg_logging(filename: &str, debuglevel: u8) -> std::io::Result<Arc<BgLogger>> {
    let base_filename = abspath(filename);
    let stream = open_append(&base_filename)?;
    // TimedRotatingFileHandler.__init__: from the file's mtime if it exists
    let t = match std::fs::metadata(&base_filename).and_then(|m| m.modified()) {
        Ok(m) => m.duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs() as i64).unwrap_or(0),
        Err(_) => time_time() as i64,
    };
    let shared = Arc::new(Mutex::new(Shared { rollover_at: compute_rollover(t), rollover_info: BTreeMap::new() }));
    let (tx, rx) = channel();
    let h = Handler { base_filename: base_filename.clone(), stream: Some(stream) };
    let sh2 = shared.clone();
    let th = std::thread::Builder::new().name("queuelogger".into()).spawn(move || bg_thread(h, sh2, rx))?;
    let ql = Arc::new(BgLogger { tx: Mutex::new(Some(tx.clone())), thread: Mutex::new(Some(th)), shared, base_filename });
    kiln_serial::log::set_sink(Box::new(QueueWriter { tx, buf: Vec::new() }));
    kiln_serial::log::set_level(debuglevel);
    *MAIN.lock().unwrap() = Some(ql.clone());
    Ok(ql)
}

impl BgLogger {
    /// set_rollover_info(name, info) (None removes)
    pub fn set_rollover_info(&self, name: &str, info: Option<&str>) {
        let mut sh = self.shared.lock().unwrap();
        match info {
            None => {
                sh.rollover_info.remove(name);
            }
            Some(i) => {
                sh.rollover_info.insert(name.to_string(), i.to_string());
            }
        }
    }

    /// clear_rollover_info()
    pub fn clear_rollover_info(&self) {
        self.shared.lock().unwrap().rollover_info.clear();
    }

    /// rolloverAt (Kiln patch 0006 reads it)
    pub fn rollover_at(&self) -> i64 {
        self.shared.lock().unwrap().rollover_at
    }

    /// stop(): the queue's end, then the thread joined (everything queued
    /// before is written)
    pub fn stop(&self) {
        // the log's sink goes back to stderr: nothing is queued after this
        kiln_serial::log::set_sink(Box::new(std::io::stderr()));
        if let Some(tx) = self.tx.lock().unwrap().take() {
            let _ = tx.send(None);
        }
        if let Some(t) = self.thread.lock().unwrap().take() {
            let _ = t.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rollover_time_and_names() {
        // UTC (TZ is the process's; the test sets none: compare with the
        // C library's own midnight)
        let t = 1795869987; // Sat Nov 28 2026 12:46:27 UTC
        let r = compute_rollover(t);
        let tm = localtime(r);
        assert_eq!((tm.hour, tm.min, tm.sec), (0, 0, 0));
        assert!(r > t && r - t <= DAY);
        // exactly at midnight: the next one
        assert_eq!(compute_rollover(r), r + DAY);
        assert!(is_date_suffix("2026-11-28"));
        assert!(!is_date_suffix("2026-11-28.gz") && !is_date_suffix("2026-1-28"));
    }

    #[test]
    fn asctime_like_python() {
        let tm = Tm { year: 2026, mon: 11, mday: 3, hour: 7, min: 5, sec: 9, wday: 2, isdst: false };
        // time.asctime((2026, 11, 3, 7, 5, 9, 1, 307, 0))
        assert_eq!(asctime(&tm), "Tue Nov  3 07:05:09 2026");
    }

    #[test]
    fn rollover_renames_keeps_five_and_writes_header() {
        let dir = std::env::temp_dir().join(format!("kiln-ql-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let base = dir.join("klippy.log").to_string_lossy().into_owned();
        for d in ["2026-11-01", "2026-11-02", "2026-11-03", "2026-11-04", "2026-11-05", "2026-11-06"] {
            std::fs::write(format!("{base}.{d}"), "old\n").unwrap();
        }
        std::fs::write(format!("{base}.notadate"), "x\n").unwrap();
        let mut h = Handler { base_filename: base.clone(), stream: open_append(&base).ok() };
        // a rollover time in the past: the next record rolls over
        let now = time_time() as i64;
        let shared = Mutex::new(Shared { rollover_at: now - 10, rollover_info: BTreeMap::new() });
        shared.lock().unwrap().rollover_info.insert("versions".into(), "Git version: 'v1'".into());
        shared.lock().unwrap().rollover_info.insert("config".into(), "===== Config file =====".into());
        h.write("before\n");
        h.emit(&shared, "after\n");
        let rolled = format!("{base}.{}", ymd(&localtime(now - 10 - DAY)));
        assert_eq!(std::fs::read_to_string(&rolled).unwrap(), "before\n");
        let cur = std::fs::read_to_string(&base).unwrap();
        let lines: Vec<&str> = cur.lines().collect();
        // rollover info sorted by name, then the rollover line, then the record
        assert_eq!(lines[0], "===== Config file =====");
        assert_eq!(lines[1], "Git version: 'v1'");
        assert!(lines[2].starts_with("=============== Log rollover at "));
        assert_eq!(lines[3], "after");
        // backupCount 5: the oldest dated files went, the other kept
        let mut left: Vec<String> = std::fs::read_dir(&dir)
            .unwrap()
            .flatten()
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .filter(|n| n.starts_with("klippy.log."))
            .collect();
        kiln_py::sort(&mut left);
        assert_eq!(left.len(), 6, "{left:?}");
        assert!(left.contains(&"klippy.log.notadate".to_string()));
        assert!(!left.contains(&"klippy.log.2026-11-01".to_string()));
        assert!(shared.lock().unwrap().rollover_at > now);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
