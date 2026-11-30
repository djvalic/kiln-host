//! klippy.py's live mode (no `-o`): main()'s start (the log thread, the
//! G-code tty, the versions), the restart loop (a new Printer in the same
//! process after RESTART or FIRMWARE_RESTART, 1 s apart; exit and
//! error_exit end it), Printer.run (the reactor, then klippy:firmware_restart
//! and klippy:disconnect) and Printer._connect after the config load
//! (klippy:mcu_identify, klippy:connect, the ready handlers, the error
//! paths: "Config error", "Protocol error", "MCU error during connect",
//! "Unhandled exception during connect").
//!
//! kiln-host loads the config before the reactor runs (klippy does it in
//! the reactor's first callback; nothing in the config load pauses), so a
//! config error has no Host to keep the reactor running for RESTART: it
//! is logged as klippy does, then kiln-host exits 3 (not ported).

pub mod info;
pub mod log;
pub mod mcu;
pub mod pty;
// the stand-in without the test-harness feature: replay_off.rs
#[cfg_attr(not(feature = "test-harness"), path = "replay_off.rs")]
pub mod replay;

use std::collections::HashMap;
use std::os::fd::{FromRawFd, RawFd};

use kiln_config::ErrorKind;
use kiln_serial::log as klog;

use crate::printer::{self, Host, StartConfig, StartError};

/// klippy.py message_restart
use kiln_config::printer::MESSAGE_RESTART;

/// main()'s options in live mode
pub struct Opts {
    pub config: String,
    /// -i (a file instead of the tty)
    pub debuginput: Option<String>,
    /// -I (no default: without it kiln-host makes no tty)
    pub inputtty: Option<String>,
    /// -a
    pub apiserver: Option<String>,
    /// -l
    pub logfile: Option<String>,
    pub verbose: bool,
    /// --allow-device: serial devices under /dev/tty* (stage 9)
    pub allow_device: bool,
    /// --stats: counters on stderr at the end
    pub stats: bool,
    pub argv: Vec<String>,
}

/// printer.set_rollover_info(name, info, log)
pub fn set_rollover_info(name: &str, info: &str, log_it: bool) {
    if log_it {
        klog::info(info);
    }
    if let Some(b) = log::bglogger() {
        b.set_rollover_info(name, Some(info));
    }
}

fn die(msg: &str, code: i32) -> ! {
    klog::error(msg);
    if let Some(b) = log::bglogger() {
        b.stop();
    }
    eprintln!("{msg}");
    std::process::exit(code);
}

/// The klippy source dir kiln-host takes .version and the build files
/// from (the printer's klippy; the bench's staged copy)
fn klippy_dir() -> String {
    std::env::var("KILN_KLIPPY_DIR").unwrap_or_else(|_| "/opt/klipper/klippy".into())
}

/// The G-code input of one Printer: the -i file or the tty (a dup of the
/// pty master: the master itself lives as long as the process)
fn gcode_input(o: &Opts, ptyfd: Option<RawFd>) -> Option<std::fs::File> {
    if let Some(p) = &o.debuginput {
        return Some(std::fs::File::open(p).unwrap_or_else(|e| die(&format!("{p}: {e}"), 1)));
    }
    let fd = ptyfd?;
    // SAFETY: a fresh dup of our own fd
    let d = unsafe { libc::fcntl(fd, libc::F_DUPFD_CLOEXEC, 0) };
    if d < 0 {
        die(&format!("dup: {}", std::io::Error::last_os_error()), 1);
    }
    Some(unsafe { std::fs::File::from_raw_fd(d) })
}

/// klippy.py main() in live mode
pub fn main(o: Opts) -> ! {
    // util.fix_sigint(): SIGINT back to the default (a shell starts a
    // background job with it ignored)
    // SAFETY: setting a signal's disposition to the default
    unsafe { libc::signal(libc::SIGINT, libc::SIG_DFL) };
    // kiln-host's own guards (never Python klippy's socket or a live one)
    if let Some(a) = &o.apiserver
        && let Err(e) = pty::check_api_socket(a)
    {
        eprintln!("kiln-host: {e}");
        std::process::exit(3);
    }
    let mut start_args: HashMap<String, String> = HashMap::new();
    start_args.insert("config_file".into(), o.config.clone());
    if let Some(a) = &o.apiserver {
        start_args.insert("apiserver".into(), a.clone());
    }
    start_args.insert("start_reason".into(), "startup".into());
    let debuglevel = if o.verbose { klog::DEBUG } else { klog::INFO };
    let mut ptyfd = None;
    if let Some(p) = &o.debuginput {
        start_args.insert("debuginput".into(), p.clone());
    } else if let Some(t) = &o.inputtty {
        match pty::create_pty(t) {
            Ok(fd) => ptyfd = Some(fd),
            Err(e) => {
                eprintln!("kiln-host: {t}: {e}");
                std::process::exit(1);
            }
        }
    }
    let bglogger = match &o.logfile {
        Some(l) => {
            start_args.insert("log_file".into(), l.clone());
            match log::setup_bg_logging(l, debuglevel) {
                Ok(b) => Some(b),
                Err(e) => {
                    eprintln!("kiln-host: {l}: {e}");
                    std::process::exit(1);
                }
            }
        }
        None => {
            klog::set_level(debuglevel);
            None
        }
    };
    klog::info("Starting Klippy...");
    let v = info::versions(&o.argv, &klippy_dir());
    start_args.insert("software_version".into(), v.software_version.clone());
    start_args.insert("cpu_info".into(), v.cpu_info.clone());
    start_args.insert("device".into(), v.device.clone());
    start_args.insert("linux_version".into(), v.linux_version.clone());
    if bglogger.is_some() {
        klog::info(&v.text);
    } else {
        klog::warning("No log file specified! Severe timing issues may result!");
    }
    let mut n_printers = 0u64;
    let res = loop {
        if let Some(b) = &bglogger {
            b.clear_rollover_info();
            b.set_rollover_info("versions", Some(&v.text));
        }
        let input = gcode_input(&o, ptyfd);
        let res = run_printer(&o, &start_args, input);
        n_printers += 1;
        if o.stats {
            let (user, sys, hwm, rss) = crate::proc_stats();
            eprintln!(
                "kiln-host stats: printer {n_printers} ended ({res}); cpu user {user:.2} s sys {sys:.2} s; VmHWM {hwm} kB VmRSS {rss} kB"
            );
        }
        if res == "exit" || res == "error_exit" || res == "kiln_exit3" {
            break res;
        }
        std::thread::sleep(std::time::Duration::from_secs(1));
        klog::info("Restarting printer");
        start_args.insert("start_reason".into(), res.to_string());
    };
    if let Some(b) = &bglogger {
        b.stop();
    }
    if res == "kiln_exit3" {
        std::process::exit(3);
    }
    std::process::exit(if res == "error_exit" { 255 } else { 0 });
}

/// One Printer: built from the config, run until it asks to exit, then
/// klippy:firmware_restart (if asked) and klippy:disconnect, the reactor
/// finalized. Its run_result ("kiln_exit3": a kiln-host limit).
fn run_printer(o: &Opts, start_args: &HashMap<String, String>, input: Option<std::fs::File>) -> &'static str {
    let sc = StartConfig {
        config_file: o.config.clone(),
        start_args: kiln_serial::batch::StartArgs::default(),
        input,
        mcu_json: None,
        klippy_args: start_args.clone(),
        trace: false,
        live: Some(printer::LiveStart { allow_device: o.allow_device }),
    };
    let mut h = match Host::start(sc) {
        Ok(h) => h,
        Err((StartError::Klippy(e), p)) => {
            if let Some(p) = &p {
                kiln_config::modules::motion_stepper::forget(p);
            }
            // Printer._connect's config error path (the state is klippy's;
            // with no Host the reactor can't serve it)
            let (header, _state) = match e.kind {
                ErrorKind::Config | ErrorKind::Pins => ("Config error", format!("{}\n{MESSAGE_RESTART}", e.msg)),
                _ => ("Unhandled exception during connect", format!("Internal error during connect: {}\n{MESSAGE_RESTART}", e.msg)),
            };
            crate::log_exception(header, &e);
            klog::error("kiln-host: the error state after a config error (klippy stays up for RESTART) is not ported");
            return "kiln_exit3";
        }
        Err((StartError::Host(m), p)) => {
            if let Some(p) = &p {
                kiln_config::modules::motion_stepper::forget(p);
            }
            klog::error(&m);
            eprintln!("{m}");
            return "kiln_exit3";
        }
    };
    // Printer.__init__: reactor.register_callback(self._connect)
    h.reactor.register_callback("_connect", |h: &mut Host, _| live_connect(h), kiln_reactor::NOW);
    h.run_live();
    let mut res = h.printer.run_result.unwrap_or("exit");
    if h.pkg_l.stats.lines > 0 || o.stats {
        klog::debug(&format!("kiln-host: {} Stats lines", h.pkg_l.stats.lines));
    }
    if h.pkg_l.not_ported {
        res = "kiln_exit3";
    }
    // Printer.run: klippy:firmware_restart, then klippy:disconnect
    if res == "firmware_restart"
        && let Err(e) = h.send_event("klippy:firmware_restart", &[])
    {
        klog::error(&format!("Unhandled exception during post run: {}", e.msg));
    }
    h.finish();
    // main(): time.sleep(1.) then main_reactor.finalize() (before the
    // sleep here: nothing runs in between)
    h.reactor.finalize();
    // main_reactor = printer = None: Python's collector frees the old
    // Printer. Here its timers and fds go first (their callbacks may hold
    // the reactor: a cycle), then the Host, then the planner's
    // steppersync manager (load.rs leaks it for the 'static handles; the
    // movequeue sinks in it hold the boards' serialqueues)
    let mgr = h.w.borrow().mgr as *const kiln_chelper::SteppersyncMgr as *mut kiln_chelper::SteppersyncMgr;
    for t in h.reactor.timers() {
        h.reactor.unregister_timer(&t);
    }
    if let Some(fh) = h.gcode_io.fd_handle.take() {
        h.reactor.unregister_fd(&fh);
    }
    // kiln-config's per-printer motion state (keyed by the Printer's
    // address, which a later Printer may get)
    kiln_config::modules::motion_stepper::forget(&h.printer);
    drop(h);
    // SAFETY: Box::leak'd in Build::new for this Printer only; its users
    // (the Host's steppersync handles) are gone
    unsafe { drop(Box::from_raw(mgr)) };
    res
}

/// Printer._connect after _read_config: klippy:mcu_identify, the connect
/// handlers, then the ready handlers; klippy's error paths
fn live_connect(h: &mut Host) {
    let r = kiln_config::printer::connect_events(h, |h| &mut h.printer);
    if let Err(e) = r {
        match &e.kind {
            ErrorKind::Config | ErrorKind::Pins => {
                crate::log_exception("Config error", &e);
                h.printer.set_state(&format!("{}\n{MESSAGE_RESTART}", e.msg));
            }
            ErrorKind::Internal(t) if t == "msgproto.error" || t == "mcu.error" => {
                let msg = if t == "msgproto.error" { "Protocol error" } else { "MCU error during connect" };
                crate::log_exception(msg, &e);
                h.printer.set_state(msg);
                let args = [
                    kiln_config::printer::EventArg::Val(kiln_config::PyVal::Str(msg.into())),
                    kiln_config::printer::EventArg::Val(kiln_config::PyVal::Str(e.msg.clone())),
                ];
                if let Err(e2) = h.send_event("klippy:notify_mcu_error", &args) {
                    klog::error(&format!("klippy:notify_mcu_error: {}", e2.msg));
                }
                info::dump_mcu_build(&klippy_dir());
            }
            ErrorKind::NotPorted => {
                klog::error(&e.msg);
                eprintln!("{}", e.msg);
                h.pkg_l.not_ported = true;
                h.request_exit("error_exit");
            }
            _ => {
                crate::log_exception("Unhandled exception during connect", &e);
                h.printer.set_state(&format!("Internal error during connect: {}\n{MESSAGE_RESTART}", e.msg));
            }
        }
        return;
    }
    if h.printer.state_message != kiln_config::printer::MESSAGE_STARTUP {
        return;
    }
    h.ready_pub();
}

/// garbage_collection.py: reactor.set_latency_notifier(THRESHOLD,
/// _analyze_callback): a warning when the reactor was busy 50 ms or more
/// (the callbacks by their reactor names: Python prints its functions)
pub fn set_latency_notifier(h: &mut Host) {
    h.reactor.set_latency_notifier(
        0.05,
        std::rc::Rc::new(|_h: &mut Host, eventtime: f64, prev_eventtime: f64, cbs: &[std::rc::Rc<str>]| {
            let duration = eventtime - prev_eventtime;
            let pretty: Vec<String> = cbs.iter().map(|c| format!("'{c} (kiln-host)'")).collect();
            klog::warning(&format!(
                "Reactor {} busy for {} with:\n- {}",
                kiln_py::fmt_f(eventtime, 3),
                kiln_py::fmt_f(duration, 3),
                pretty.join(",\n- ")
            ));
        }),
    );
}

/// gcode.py GCodeIO._respond_raw(msg): to the tty while its pipe is
/// active (an error: logged, the pipe inactive until the next read)
pub fn gcode_io_respond_raw(h: &mut Host, msg: &str) {
    use std::os::fd::AsRawFd;
    if h.gcode.is_fileinput || !h.gcode_io.pipe_is_active {
        return;
    }
    let Some(f) = h.gcode_io.file.as_ref() else { return };
    let data = format!("{msg}\n");
    // SAFETY: our fd, a live buffer
    let r = unsafe { libc::write(f.as_raw_fd(), data.as_ptr() as *const libc::c_void, data.len()) };
    if r < 0 {
        let e = std::io::Error::last_os_error();
        let n = e.raw_os_error().unwrap_or(0);
        let ty = if n == libc::EAGAIN { "BlockingIOError" } else { "OSError" };
        klog::exception("Write g-code response", ty, &format!("[Errno {n}] {}", kiln_serial::sys::py_strerror(n)));
        h.gcode_io.pipe_is_active = false;
    }
}

/// klippy.py Printer.run's first line
pub fn log_start_printer(monotime: f64) {
    let systime = log::time_time();
    klog::info(&format!(
        "Start printer at {} ({} {})",
        log::asctime(&log::localtime(systime as i64)),
        kiln_py::fmt_f(systime, 1),
        kiln_py::fmt_f(monotime, 1)
    ));
}

/// configfile.PrinterConfig.log_config with Kiln patch 0006: the config in
/// full, or a one-line note when this log file has it already
pub fn log_config(p: &kiln_config::Printer, config: &kiln_config::configfile::ConfigWrapper) {
    let Some(bg) = log::bglogger() else { return };
    let info = [
        "===== Config file =====".to_string(),
        kiln_config::configfile::build_config_string(&config.fileconfig),
        "=======================".to_string(),
    ]
    .join("\n");
    let debugoutput = p.get_start_args().contains_key("debugoutput");
    let note = kiln_config_note(&bg.base_filename, bg.rollover_at(), debugoutput, &info, &kiln_log_state());
    if let Some(n) = &note {
        klog::info(n);
    }
    set_rollover_info("config", &info, note.is_none());
}

/// Kiln patch 0006: KILN_LOG_STATE (what log_config last wrote in full)
fn kiln_log_state() -> String {
    std::env::var("KILN_LOG_STATE").unwrap_or_else(|_| "/home/klipper/printer_data/comms/klippy-config.json".into())
}

/// Kiln patch 0006 `_kiln_config_note`: the note when this config is in
/// full further up the current log file, else None (and remember it)
fn kiln_config_note(base_filename: &str, rollover_at: i64, debugoutput: bool, info: &str, state: &str) -> Option<String> {
    let state = state.to_string();
    let dir_ok = std::path::Path::new(&state).parent().is_some_and(|d| d.is_dir());
    if debugoutput || !dir_ok {
        return None;
    }
    let data = info.as_bytes();
    let digest = sha1_hex(data);
    // (rollover_at was read before the stat: a rollover between the two
    // shows as a new inode)
    use std::os::unix::fs::MetadataExt;
    let st = std::fs::metadata(base_filename).ok()?;
    if let Ok(text) = std::fs::read_to_string(&state)
        && let Ok(old) = serde_json::from_str::<serde_json::Value>(&text)
    {
        let same = old.get("sha1").and_then(|v| v.as_str()) == Some(digest.as_str())
            && old.get("ino").and_then(|v| v.as_u64()) == Some(st.ino())
            && old.get("end").and_then(|v| v.as_u64()).is_some_and(|e| st.size() >= e)
            && (log::time_time() as i64) < rollover_at;
        if same {
            let date = old.get("date").and_then(|v| v.as_str()).unwrap_or("");
            return Some(format!(
                "===== Config file unchanged since {} (sha1 {}); in full further up this log =====",
                date,
                &digest[..12]
            ));
        }
    }
    let tmp = format!("{state}.tmp");
    let tm = log::localtime(log::time_time() as i64);
    let date = format!("{:04}-{:02}-{:02} {:02}:{:02}:{:02}", tm.year, tm.mon, tm.mday, tm.hour, tm.min, tm.sec);
    let j = serde_json::json!({"sha1": digest, "ino": st.ino(), "end": st.size() + data.len() as u64, "date": date});
    // json.dump's separators: ", " and ": "
    let text = format!(
        "{{\"sha1\": \"{}\", \"ino\": {}, \"end\": {}, \"date\": \"{}\"}}",
        j["sha1"].as_str().unwrap(),
        st.ino(),
        st.size() + data.len() as u64,
        date
    );
    if std::fs::write(&tmp, text).and_then(|_| std::fs::rename(&tmp, &state)).is_err() {
        klog::warning(&format!("Unable to write {state}"));
    }
    None
}

/// hashlib.sha1(data).hexdigest()
pub fn sha1_hex(data: &[u8]) -> String {
    let mut h: [u32; 5] = [0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0];
    let mut msg = data.to_vec();
    let bitlen = (data.len() as u64).wrapping_mul(8);
    msg.push(0x80);
    while msg.len() % 64 != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&bitlen.to_be_bytes());
    for chunk in msg.chunks(64) {
        let mut w = [0u32; 80];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([chunk[4 * i], chunk[4 * i + 1], chunk[4 * i + 2], chunk[4 * i + 3]]);
        }
        for i in 16..80 {
            w[i] = (w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16]).rotate_left(1);
        }
        let (mut a, mut b, mut c, mut d, mut e) = (h[0], h[1], h[2], h[3], h[4]);
        for (i, wi) in w.iter().enumerate() {
            let (f, k) = match i {
                0..=19 => ((b & c) | ((!b) & d), 0x5A827999),
                20..=39 => (b ^ c ^ d, 0x6ED9EBA1),
                40..=59 => ((b & c) | (b & d) | (c & d), 0x8F1BBCDC),
                _ => (b ^ c ^ d, 0xCA62C1D6u32),
            };
            let t = a.rotate_left(5).wrapping_add(f).wrapping_add(e).wrapping_add(k).wrapping_add(*wi);
            e = d;
            d = c;
            c = b.rotate_left(30);
            b = a;
            a = t;
        }
        h[0] = h[0].wrapping_add(a);
        h[1] = h[1].wrapping_add(b);
        h[2] = h[2].wrapping_add(c);
        h[3] = h[3].wrapping_add(d);
        h[4] = h[4].wrapping_add(e);
    }
    h.iter().map(|x| format!("{x:08x}")).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Kiln patch 0006: the config in full once per log file; the same
    /// config again in the same file is a note; a new file (another
    /// inode), a changed config or a passed rollover time logs it in full
    #[test]
    fn config_note_once_per_log_file() {
        let d = std::env::temp_dir().join(format!("kiln-0006-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(d.join("comms")).unwrap();
        let logf = d.join("klippy.log").to_string_lossy().into_owned();
        let state = d.join("comms/klippy-config.json").to_string_lossy().into_owned();
        let info = "===== Config file =====\n[mcu]\nserial = /dev/null\n=======================";
        let later = log::time_time() as i64 + 3600;
        std::fs::write(&logf, "start\n").unwrap();
        assert_eq!(kiln_config_note(&logf, later, false, info, &state), None);
        // the full text is now in the log (as set_rollover_info logged it)
        let mut t = std::fs::read_to_string(&logf).unwrap();
        t.push_str(info);
        t.push('\n');
        std::fs::write(&logf, &t).unwrap();
        let note = kiln_config_note(&logf, later, false, info, &state).expect("a note");
        assert!(note.starts_with("===== Config file unchanged since "), "{note}");
        assert!(note.ends_with(&format!("(sha1 {}); in full further up this log =====", &sha1_hex(info.as_bytes())[..12])));
        // another config: in full
        assert_eq!(kiln_config_note(&logf, later, false, "x", &state), None);
        // the rollover time passed: in full
        let _ = kiln_config_note(&logf, later, false, info, &state);
        assert_eq!(kiln_config_note(&logf, 0, false, info, &state), None);
        // batch mode, or no comms dir: never a note, no state written
        assert_eq!(kiln_config_note(&logf, later, true, info, &state), None);
        let nostate = d.join("none/klippy-config.json").to_string_lossy().into_owned();
        assert_eq!(kiln_config_note(&logf, later, false, info, &nostate), None);
        assert!(!d.join("none").exists());
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn sha1_like_hashlib() {
        // hashlib.sha1(b"").hexdigest(), sha1(b"abc"), a 2-block message
        assert_eq!(sha1_hex(b""), "da39a3ee5e6b4b0d3255bfef95601890afd80709");
        assert_eq!(sha1_hex(b"abc"), "a9993e364706816aba3e25717850c26c9cd0d89d");
        assert_eq!(
            sha1_hex(b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
            "84983e441c3bd26ebaae4aa1f95129e5e54670f1"
        );
    }
}

/// mcu.py's estimated_print_time for the toolhead: the primary MCU's
/// clocksync (batch mode: world::BatchClock, 0)
pub struct LiveClock {
    pub mcu: std::sync::Arc<kiln_serial::mcu::Mcu>,
}

impl kiln_motion::reactor::McuClock for LiveClock {
    fn estimated_print_time(&self, eventtime: f64) -> f64 {
        self.mcu.estimated_print_time(eventtime)
    }
    fn is_fileoutput(&self) -> bool {
        false
    }
}

/// error_mcu.py message_mcu_connect_error
const MESSAGE_MCU_CONNECT_ERROR: &str = "
Once the underlying issue is corrected, use the
\"FIRMWARE_RESTART\" command to reset the firmware, reload the
config, and restart the host software.
Error configuring printer
";

/// error_mcu.py message_protocol_error1 and 2
const MESSAGE_PROTOCOL_ERROR1: &str = "
This is frequently caused by running an older version of the
firmware on the MCU(s). Fix by recompiling and flashing the
firmware.
";
const MESSAGE_PROTOCOL_ERROR2: &str = "
Once the underlying issue is corrected, use the \"RESTART\"
command to reload the config and restart the host software.
";

/// error_mcu.py Common_MCU_errors (in dict order)
const COMMON_MCU_ERRORS: &[(&[&str], &str)] = &[
    (&["Timer too close"], "
This often indicates the host computer is overloaded. Check
for other processes consuming excessive CPU time, high swap
usage, disk errors, overheating, unstable voltage, or
similar system problems on the host computer."),
    (&["Missed scheduling of next "], "
This is generally indicative of an intermittent
communication failure between micro-controller and host."),
    (&["ADC out of range"], "
This generally occurs when a heater temperature exceeds
its configured min_temp or max_temp."),
    (&["Rescheduled timer in the past", "Stepper too far in past"], "
This generally occurs when the micro-controller has been
requested to step at a rate higher than it is capable of
obtaining."),
    (&["Command request"], "
This generally occurs in response to an M112 G-Code command
or in response to an internal error in the host software."),
];

/// error_mcu.error_hint(msg)
fn error_hint(msg: &str) -> &'static str {
    for (prefixes, help) in COMMON_MCU_ERRORS {
        if prefixes.iter().any(|p| msg.starts_with(p)) {
            return help;
        }
    }
    ""
}

/// error_mcu.PrinterMCUError._check_mcu_shutdown's new message (no
/// clarify callbacks are ported)
pub fn check_mcu_shutdown(d: &kiln_serial::mcu::ShutdownDetails) -> String {
    let prefix = if d.event_type == "is_shutdown" {
        format!("Previous MCU '{}' shutdown: ", d.mcu)
    } else {
        format!("MCU '{}' shutdown: ", d.mcu)
    };
    format!("{prefix}{}{}{}", d.reason, error_hint(&d.reason), crate::gcode::MESSAGE_SHUTDOWN)
}

/// error_mcu.PrinterMCUError._handle_notify_mcu_error: the new state message
pub fn notify_mcu_error(h: &Host, msg: &str, error: &str) -> Option<String> {
    match msg {
        "MCU error during connect" => Some(format!("{error}{MESSAGE_MCU_CONNECT_ERROR}")),
        "Protocol error" => {
            // _check_protocol_error
            let host_version = h.printer.get_start_args().get("software_version").cloned().unwrap_or_default();
            let (mut update, mut updated) = (Vec::new(), Vec::new());
            for (name, _) in h.printer.lookup_objects(Some("mcu")) {
                let Some(st) = mcu::get_status(h, &name) else { continue };
                let crate::pyval::PyVal::Dict(items) = st else { continue };
                let v = items.iter().find(|(k, _)| k.py_eq(&crate::pyval::PyVal::str("mcu_version")));
                let Some((_, crate::pyval::PyVal::Str(mcu_version))) = v else { continue };
                let short = name.split_whitespace().last().unwrap_or(&name).to_string();
                if *mcu_version != host_version {
                    update.push(format!("{short}: Current version {mcu_version}"));
                } else {
                    updated.push(format!("{short}: Current version {mcu_version}"));
                }
            }
            if update.is_empty() {
                update.push("<none>".into());
            }
            if updated.is_empty() {
                updated.push("<none>".into());
            }
            let mut newmsg = vec![
                "MCU Protocol error".to_string(),
                MESSAGE_PROTOCOL_ERROR1.to_string(),
                format!("Your Klipper version is: {host_version}"),
                "MCU(s) which should be updated:".to_string(),
            ];
            newmsg.extend(update);
            newmsg.push("Up-to-date MCU(s):".into());
            newmsg.extend(updated);
            newmsg.push(MESSAGE_PROTOCOL_ERROR2.to_string());
            newmsg.push(error.to_string());
            Some(newmsg.join("\n"))
        }
        _ => None,
    }
}
