//! kiln-link: connect to Klipper MCUs, identify, send the config, keep the
//! clocks synced and print klippy's `Stats` line once a second.
//!
//! usage: kiln-link CONFIG.json [-t SECS] [-l LOG] [-v] [--stats-json FILE]
//!
//! CONFIG.json:
//!   {"boards": [{"name": "mcu", "serial": "~/.cache/kiln-edge/bench/run/mcu/host.tty",
//!                "baud": 230400, "oids": 2,
//!                "config": ["config_digital_out oid=0 pin=... value=0 ..."],
//!                "restart": [], "init": ["query_analog_in oid=1 clock={query_slot} ..."],
//!                "crc": 2764149463, "responses": [["analog_in_state", 1]]}, ...]}
//! The first board is the primary clock (klippy's [mcu]); the others follow
//! it (SecondarySync). "baud": 0 opens the path as a pipe. "crc" (optional)
//! is checked against the finalize_config crc kiln-link computes;
//! "responses" (name, oid) are the async responses the config's modules
//! would handle (counted, not logged as unhandled).
//! Exit: 0 after -t SECS or SIGINT/SIGTERM; 1 on a connect/config error;
//! 2 if the printer went to shutdown (e.g. "Lost communication with MCU").

use std::io::Write;
use std::sync::{Arc, Mutex};

use kiln_serial::clocksync::ClockSync;
use kiln_serial::mcu::{BoardConfig, Mcu, Printer};
use kiln_serial::reactor::{NOW, Reactor};
use kiln_serial::{log, sys};
use serde_json::{Map, Value as Json, json};

/// SIGINT and SIGTERM, blocked in every thread (before any is spawned) and
/// taken by the main thread's `wait_for_stop`.
fn stop_signals() -> libc::sigset_t {
    unsafe {
        let mut set: libc::sigset_t = std::mem::zeroed();
        libc::sigemptyset(&mut set);
        libc::sigaddset(&mut set, libc::SIGINT);
        libc::sigaddset(&mut set, libc::SIGTERM);
        set
    }
}

/// Sleep until SIGINT/SIGTERM or `secs` s after `start` (secs <= 0: no
/// limit), in sigtimedwait: no wake-ups in between.
fn wait_for_stop(set: &libc::sigset_t, start: f64, secs: f64) {
    loop {
        let ts = if secs > 0. {
            let rem = start + secs - sys::monotonic();
            if rem <= 0. {
                return;
            }
            Some(libc::timespec {
                tv_sec: rem.trunc() as libc::time_t,
                tv_nsec: ((rem - rem.trunc()) * 1e9) as libc::c_long,
            })
        } else {
            None
        };
        let tp = ts.as_ref().map_or(std::ptr::null(), |t| t as *const libc::timespec);
        let r = unsafe { libc::sigtimedwait(set, std::ptr::null_mut(), tp) };
        if r == libc::SIGINT || r == libc::SIGTERM {
            return;
        }
        // -1: EAGAIN (the time is up: checked above) or EINTR
    }
}

fn die(msg: &str) -> ! {
    eprintln!("kiln-link: {msg}");
    std::process::exit(1);
}

fn expand(p: &str) -> String {
    match p.strip_prefix("~/") {
        Some(rest) => format!("{}/{}", std::env::var("HOME").unwrap_or_default(), rest),
        None => p.to_string(),
    }
}

fn strings(v: Option<&Json>) -> Vec<String> {
    v.and_then(Json::as_array)
        .map(|a| a.iter().filter_map(|s| s.as_str().map(str::to_string)).collect())
        .unwrap_or_default()
}

fn load_config(path: &str) -> Vec<BoardConfig> {
    let text = std::fs::read_to_string(path).unwrap_or_else(|e| die(&format!("{path}: {e}")));
    let j: Json = serde_json::from_str(&text).unwrap_or_else(|e| die(&format!("{path}: {e}")));
    let boards = j.get("boards").and_then(Json::as_array).unwrap_or_else(|| die("config: no \"boards\" list"));
    boards
        .iter()
        .map(|b| BoardConfig {
            name: b.get("name").and_then(Json::as_str).unwrap_or_else(|| die("board without name")).into(),
            serial: expand(b.get("serial").and_then(Json::as_str).unwrap_or_else(|| die("board without serial"))),
            baud: b.get("baud").and_then(Json::as_u64).unwrap_or(250000) as u32,
            oid_count: b.get("oids").and_then(Json::as_u64).unwrap_or(0) as u32,
            config_cmds: strings(b.get("config")),
            restart_cmds: strings(b.get("restart")),
            init_cmds: strings(b.get("init")),
            expect_crc: b.get("crc").and_then(Json::as_u64).map(|c| c as u32),
            responses: b
                .get("responses")
                .and_then(Json::as_array)
                .map(|a| {
                    a.iter()
                        .filter_map(|r| {
                            let r = r.as_array()?;
                            Some((r.first()?.as_str()?.to_string(), r.get(1).and_then(Json::as_i64)))
                        })
                        .collect()
                })
                .unwrap_or_default(),
        })
        .collect()
}

/// statistics.py `PrinterSysStats.stats`
struct SysStats {
    last_process_time: f64,
    total_process_time: f64,
}

impl SysStats {
    fn stats(&mut self) -> String {
        let ptime = sys::process_time();
        let pdiff = ptime - self.last_process_time;
        self.last_process_time = ptime;
        if pdiff > 0. {
            self.total_process_time += pdiff;
        }
        let mut msg = format!("sysload={:.2} cputime={:.3}", sys::loadavg(), self.total_process_time);
        if let Ok(m) = std::fs::read_to_string("/proc/meminfo") {
            if let Some(l) = m.lines().find(|l| l.starts_with("MemAvailable:")) {
                if let Some(v) = l.split_whitespace().nth(1) {
                    msg = format!("{msg} memavail={v}");
                }
            }
        }
        msg
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (mut cfg_path, mut secs, mut logpath, mut verbose, mut stats_json) = (None, 0f64, None, false, None);
    let mut identify_only = false;
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-t" => { i += 1; secs = args.get(i).and_then(|s| s.parse().ok()).unwrap_or_else(|| die("-t SECS")); }
            "-l" => { i += 1; logpath = Some(args.get(i).cloned().unwrap_or_else(|| die("-l LOG"))); }
            "-v" => verbose = true,
            "--identify-only" => identify_only = true,
            "--stats-json" => { i += 1; stats_json = Some(args.get(i).cloned().unwrap_or_else(|| die("--stats-json FILE"))); }
            "-h" | "--help" => {
                eprintln!("usage: kiln-link CONFIG.json [-t SECS] [-l LOG] [-v] [--stats-json FILE]");
                std::process::exit(0);
            }
            a if cfg_path.is_none() && !a.starts_with('-') => cfg_path = Some(a.to_string()),
            a => die(&format!("unknown argument {a}")),
        }
        i += 1;
    }
    let cfg_path = cfg_path.unwrap_or_else(|| die("usage: kiln-link CONFIG.json [-t SECS] [-l LOG] [-v] [--stats-json FILE]"));
    if verbose {
        log::set_level(log::DEBUG);
    }
    if let Some(p) = &logpath {
        let f = std::fs::File::create(p).unwrap_or_else(|e| die(&format!("{p}: {e}")));
        log::set_sink(Box::new(std::io::LineWriter::new(f)));
    }
    let stop = stop_signals();
    unsafe {
        libc::pthread_sigmask(libc::SIG_BLOCK, &stop, std::ptr::null_mut());
    }
    let boards = load_config(&cfg_path);
    if boards.is_empty() {
        die("config: no boards");
    }

    log::info(&format!("Starting kiln-link (kiln-serial {})...", env!("CARGO_PKG_VERSION")));
    let reactor = Reactor::new();
    {
        let r = reactor.clone();
        std::thread::Builder::new().name("reactor".into()).spawn(move || r.run()).unwrap();
    }
    let printer = Printer::new(reactor.clone());
    let main_sync = ClockSync::new();
    let mcus: Vec<Arc<Mcu>> = boards
        .into_iter()
        .enumerate()
        .map(|(i, b)| {
            let cs = if i == 0 { main_sync.clone() } else { ClockSync::new_secondary(main_sync.clone()) };
            Mcu::new(&printer, b, cs)
        })
        .collect();

    let fail = |m: &Mcu, e: &dyn std::fmt::Display| -> ! {
        log::error(&format!("MCU '{}' error: {}", m.name, e));
        for m in &mcus {
            m.serial.disconnect();
        }
        reactor.end();
        die(&format!("MCU '{}': {}", m.name, e));
    };
    // klippy:mcu_identify, in config order
    for m in &mcus {
        if let Err(e) = m.identify() {
            fail(m, &e);
        }
        let cs = m.clocksync.clone();
        reactor.register_timer(NOW, move |t| cs.get_clock_event(t));
    }
    if identify_only {
        // No get_config, no config, no reset, no emergency_stop: the boards
        // keep whatever config they have (a real printer's, from klippy)
        for m in &mcus {
            m.disarm_emergency_stop();
        }
        log::info("kiln-link: identify only (no config sent), clock sync running");
    } else {
        // klippy:connect
        for m in &mcus {
            if let Err(e) = m.connect() {
                fail(m, &e);
            }
        }
        // klippy:ready
        for m in &mcus {
            m.ready();
        }
        log::info("kiln-link: ready");
    }

    // statistics.py PrinterStats.generate_stats, once a second, plus
    // motion_queuing.stats (calibrate_clock + check_timeout per MCU, idle
    // toolhead: sync_time 0)
    let json_out: Option<Arc<Mutex<std::fs::File>>> = stats_json.map(|p| {
        Arc::new(Mutex::new(std::fs::File::create(&p).unwrap_or_else(|e| die(&format!("{p}: {e}")))))
    });
    {
        let mcus = mcus.clone();
        let mut sysst = SysStats { last_process_time: 0., total_process_time: 0. };
        reactor.register_timer(NOW, move |eventtime| {
            let mut parts: Vec<String> = mcus.iter().map(|m| m.stats()).collect();
            parts.push(sysst.stats());
            let line = format!("Stats {:.1}: {}", eventtime, parts.join(" "));
            println!("{line}");
            let _ = std::io::stdout().flush();
            log::info(&line);
            if let Some(f) = &json_out {
                let mut status = Map::new();
                for (i, m) in mcus.iter().enumerate() {
                    let key = if i == 0 { "mcu".to_string() } else { format!("mcu {}", m.name) };
                    status.insert(key, json!({"last_stats": Json::Object(m.last_stats.lock().unwrap().clone())}));
                }
                let row = json!({"eventtime": eventtime, "status": status});
                let _ = writeln!(f.lock().unwrap(), "{row}");
            }
            for m in &mcus {
                m.calibrate_clock(0., eventtime);
            }
            eventtime + 1.
        });
    }

    wait_for_stop(&stop, sys::monotonic(), secs);
    let shut = printer.is_shutdown();
    log::info(&format!("kiln-link: exit ({})", if shut {
        format!("shutdown: {}", printer.state_message.lock().unwrap())
    } else {
        "ready".into()
    }));
    reactor.end();
    for m in &mcus {
        m.serial.disconnect();
    }
    std::process::exit(if shut { 2 } else { 0 });
}
