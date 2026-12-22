//! kiln-host: Klipper's host (klippy) in Rust, batch mode: the motion path
//! (stage 2), the G-code layer with the stage 3 G-code modules (stage 3b),
//! and klippy's config load through kiln-config (stage 4). Loads a
//! printer.cfg as klippy does and writes the command streams the boards
//! would get for a G-code file, as klippy's batch mode
//! (`klippy.py printer.cfg -i FILE -o OUT -d DICT ...`) does.
//!
//! usage: kiln-host printer.cfg -i FILE.gcode -o OUT -d mainboard.dict
//!            [-d NAME=DICT]... [-l LOG] [-v] [--mcu-config CONFIG.json]
//!            [--float-trace FILE] [--config-trace FILE]
//!
//! klippy.py's options: `-i/--debuginput FILE`, `-I/--input-tty TTY`,
//! `-a/--api-server SOCKET`, `-l/--logfile FILE`, `-v`, `-o/--debugoutput
//! FILE`, `-d/--dictionary [NAME=]FILE` (also `--opt=VALUE`). With `-o`
//! the boards are files (batch mode, the oracle's mode); without it klippy
//! talks to the boards (live mode, live/: the boards, the restart loop,
//! the log thread, the -I tty).
//!
//! Live mode: `kiln-host printer.cfg [-a SOCKET] [-l LOG] [-I TTY | -i
//! FILE] [-v] [--allow-device] [--stats]`. No default -I (klippy's is
//! /tmp/printer: kiln-host makes no tty without one). Refused: `-a
//! /tmp/klippy_uds`, a socket path a server answers on or an existing file
//! kiln-host did not make, serial devices under /dev/tty* without
//! --allow-device (stage 9). Exit 0 (exit), 255 (error_exit), 3 (a
//! kiln-host limit).
//!
//! `--mcu-config CONFIG.json`: a config dump of the same config
//! (tools/edge-oracle.sh -C); only its "mcu" part is used: klippy's config
//! commands for the boards' objects of modules not ported yet (mcu.rs).
//!
//! `--float-trace FILE`: every chelper call with motion floats (trapq
//! appends and positions, stepper positions, ...), floats as their bits,
//! as tools/edge-oracle/float_trace.py records klippy's (kiln-chelper's
//! `trace`).
//!
//! `--config-trace FILE`: the config load's calls and result in
//! tools/edge-oracle/config_trace.py's form (as kiln-config-check --json).
//!
//! `--heater-replay SCENARIO.json --config CONFIG.json -d DICT -d
//! eboard=DICT [--klippy DIR] [-o TRACE] [--perturb-kp]`: the heater
//! modules on a tools/edge-oracle/heater scenario, as
//! tools/edge-oracle/heater_replay.py runs klippy's (heater_replay.rs).
//!
//! `--heater-replay`, `--live-replay`, `--shaper-calibrate` and the
//! oracle's test modules ([edge_api], [edge_hooks], [edge_u1], [edge_p],
//! [edge_v]) are the test harness: only in a build with the test-harness
//! feature (the check scripts'; the printer build has none). Without it
//! they exit 2 (the options) or 3 (a config with the sections);
//! `--test-harness` exits 0 only when it is built in.
//!
//! `--stats`: at the end, on stderr: wall time of the config load, of
//! connect + ready and of the run, the process's CPU time and peak and
//! current RSS (/proc/self), the reactor model's counters.
//!
//! The config's paths are the printer's (/usr/share/ad5x,
//! /home/klipper/printer_data, ...): on the laptop kiln-host runs in the
//! oracle's sandbox layout (tools/edge-oracle/check-host.sh).
//!
//! Output: OUT (the "mcu" board), OUT-NAME for each other MCU (klippy's
//! file names). The log has klippy's log lines; with [edge_trace] in the
//! config also every G-code response ("edge_out: ..."), as the oracle's
//! tools/edge-oracle/edge_trace.py writes them. Commands klippy does not
//! know get "Unknown command"; commands of modules not ported yet and
//! gcode_macro commands (stage 5) are errors. As in klippy's batch mode, a
//! config error ("Config error" and the exception in the log) and a
//! command error end the run through error_exit (exit 255, also after a
//! shutdown such as M112). Exit 0, 1 on a usage or file error, 3 when the
//! config needs something kiln-host does not port or the planner shut
//! down (internal stepcompress error).

// The ported classes keep klippy's whole interface (positions, names,
// shaping on/off) even where the batch path does not call every method.
#![allow(dead_code)]
// subprocess's start_new_session through posix_spawn (dev/spawn.rs)
#![feature(process_setsid)]

mod dev;
mod endstop;
mod events;
mod extras;
mod gcode;
#[cfg(feature = "test-harness")]
mod heater_replay;
mod live;
mod load;
mod mcu;
mod mcu_pins;
mod printer;
mod pyval;
mod shaper;
mod stepper;
mod webhooks;
mod world;

use kiln_serial::batch::StartArgs;
use kiln_serial::log;

#[optimize(size)]
fn die(msg: &str) -> ! {
    die_code(msg, 1)
}

#[optimize(size)]
fn die_code(msg: &str, code: i32) -> ! {
    eprintln!("kiln-host: {msg}");
    exit(code);
}

/// process::exit after the float trace is written out
#[optimize(size)]
fn exit(code: i32) -> ! {
    if let Err(e) = kiln_chelper::trace::finish() {
        eprintln!("kiln-host: float trace: {e}");
        std::process::exit(1);
    }
    std::process::exit(code);
}

const USAGE: &str = "usage: kiln-host printer.cfg -i FILE.gcode -o OUT -d DICT [-d NAME=DICT]... \
     [-l LOG] [-v] [-I TTY] [-a SOCKET] [--mcu-config CONFIG.json] [--float-trace FILE] [--config-trace FILE] [--stats] [--api-bench ROUNDS]
\
       kiln-host printer.cfg [-a SOCKET] [-l LOG] [-I TTY | -i FILE] [-v] [--allow-device] [--stats]   (live mode)\n\
       kiln-host --native-ports   (the plugin modules ported natively, JSON)";

/// klippy.py's options and kiln-host's own
#[derive(Default)]
struct Opts {
    config: Option<String>,
    /// -i/--debuginput
    debuginput: Option<String>,
    /// -I/--input-tty (default /tmp/printer)
    inputtty: String,
    /// -I given (live mode has no default tty)
    inputtty_set: bool,
    /// --allow-device (live mode: serial devices under /dev/tty*)
    allow_device: bool,
    /// -a/--api-server
    apiserver: Option<String>,
    /// -l/--logfile
    logfile: Option<String>,
    verbose: bool,
    start_args: StartArgs,
    mcu_config: Option<String>,
    config_trace: Option<String>,
    float_trace: Option<String>,
    stats: bool,
    /// --api-bench ROUNDS (stage 6 W)
    api_bench: Option<usize>,
}

/// The mode klippy runs in: batch with -o (the boards are files), else
/// live (the boards, the API socket, the G-code tty)
#[derive(Debug, PartialEq)]
enum Mode {
    Batch,
    Live,
}

impl Opts {
    #[optimize(size)]
    fn mode(&self) -> Mode {
        if self.start_args.debugoutput.is_some() { Mode::Batch } else { Mode::Live }
    }
}

/// `kiln-host --unported`: the klippy modules whose sections kiln-host
/// refuses at load (a module of klippy's extras with a load_config or
/// load_config_prefix and no port), and the sensor types it refuses
/// (anywhere, or as a heater's sensor). One JSON line, lists sorted.
/// Refusals that depend on more than a section's module or sensor type
/// (e.g. homing_heaters with a heater_generic) are not in it: kiln-host
/// still refuses those at load (exit 3).
#[optimize(size)]
fn unported_json() -> String {
    let r = extras::registry();
    let mut modules: Vec<&str> = r
        .python
        .values()
        .filter(|m| (m.load_config || m.load_config_prefix) && !r.modules.contains_key(m.name))
        .map(|m| m.name)
        .collect();
    kiln_py::sort(&mut modules);
    use kiln_config::modules::heaters as h;
    serde_json::json!({
        "format": 1,
        "modules": modules,
        "sensor_types": h::unported_sensor_types(),
        "heater_sensor_types": h::UNPORTED_HEATER_SENSOR_TYPES,
    })
    .to_string()
}

/// klippy.py main()'s optparse options (`-x VALUE`, `--long VALUE`,
/// `--long=VALUE`, `-xVALUE`) and kiln-host's
#[optimize(size)]
fn parse_args(args: impl Iterator<Item = String>) -> Opts {
    let mut o = Opts { inputtty: "/tmp/printer".into(), ..Default::default() };
    let mut it = args.peekable();
    while let Some(a) = it.next() {
        // --long=VALUE and -xVALUE
        let (key, inline) = match a.split_once('=') {
            Some((k, v)) if k.starts_with("--") => (k.to_string(), Some(v.to_string())),
            _ if a.len() > 2 && a.starts_with('-') && !a.starts_with("--") && "iIalod".contains(&a[1..2]) => {
                (a[..2].to_string(), Some(a[2..].to_string()))
            }
            _ => (a.clone(), None),
        };
        let mut val = || inline.clone().or_else(|| it.next()).unwrap_or_else(|| die(&format!("{key} needs a value\n{USAGE}")));
        match key.as_str() {
            "-i" | "--debuginput" => o.debuginput = Some(val()),
            "-I" | "--input-tty" => {
                o.inputtty = val();
                o.inputtty_set = true;
            }
            "--allow-device" => o.allow_device = true,
            "-a" | "--api-server" => o.apiserver = Some(val()),
            "-l" | "--logfile" => o.logfile = Some(val()),
            "-v" => o.verbose = true,
            "-o" | "--debugoutput" => o.start_args.debugoutput = Some(val()),
            "-d" | "--dictionary" => o.start_args.arg_dictionary(&val()),
            "--import-test" => die_code("--import-test is not ported", 3),
            "--mcu-config" => o.mcu_config = Some(val()),
            "--config-trace" => o.config_trace = Some(val()),
            "--float-trace" => o.float_trace = Some(val()),
            "--stats" => o.stats = true,
            "--api-bench" => o.api_bench = Some(val().parse().unwrap_or_else(|_| die("--api-bench needs a number of rounds"))),
            "--shaper-table" => {
                shaper::print_table();
                std::process::exit(0);
            }
            // stage 8 H1: the native ports (module -> plugin, sha256 of
            // the file the port follows, version), for the Python CLI's
            // host choice before Klipper starts (ad5x_plugins.py host)
            // stage 17: what kiln-host refuses at load, for Kiln's check
            // before it starts kiln-host (ad5x_plugins.py)
            "--unported" => {
                println!("{}", unported_json());
                std::process::exit(0);
            }
            "--native-ports" => {
                println!("{}", kiln_config::modules::kiln_plugins::native_ports_json());
                std::process::exit(0);
            }
            // stage 7 V: the offline SHAPER_CALIBRATE oracle's dump
            #[cfg(feature = "test-harness")]
            "--shaper-calibrate" => {
                let dir = val();
                if let Err(e) = extras::shaper_calibrate::offline_main(&dir) {
                    die(&e);
                }
                std::process::exit(0);
            }
            #[cfg(not(feature = "test-harness"))]
            "--shaper-calibrate" => no_harness("--shaper-calibrate"),
            "--test-harness" => {
                if !cfg!(feature = "test-harness") {
                    no_harness("--test-harness");
                }
                println!("kiln-host: test harness built in");
                std::process::exit(0);
            }
            "-h" | "--help" => {
                println!("{USAGE}");
                std::process::exit(0);
            }
            _ if o.config.is_none() && !a.starts_with('-') => o.config = Some(a),
            _ => die(USAGE),
        }
    }
    o
}

/// /proc/self: (user s, system s, VmHWM kB, VmRSS kB)
#[optimize(size)]
pub fn proc_stats() -> (f64, f64, u64, u64) {
    let stat = std::fs::read_to_string("/proc/self/stat").unwrap_or_default();
    // the fields after "(comm)": utime and stime are the 12th and 13th
    let rest = stat.rsplit_once(')').map(|(_, r)| r).unwrap_or("");
    let f: Vec<&str> = rest.split_whitespace().collect();
    let tick = |i: usize| f.get(i).and_then(|v| v.parse::<f64>().ok()).unwrap_or(0.) / 100.;
    let status = std::fs::read_to_string("/proc/self/status").unwrap_or_default();
    let kb = |k: &str| {
        status
            .lines()
            .find(|l| l.starts_with(k))
            .and_then(|l| l.split_whitespace().nth(1))
            .and_then(|v| v.parse().ok())
            .unwrap_or(0)
    };
    (tick(11), tick(12), kb("VmHWM:"), kb("VmRSS:"))
}

/// logging.exception(header): the message, Python's traceback (not
/// reproduced) and the exception line
#[optimize(size)]
pub fn log_exception(header: &str, e: &kiln_config::Error) {
    use kiln_config::ErrorKind;
    let pytype = match &e.kind {
        // configparser's own subclasses, by their fixed message
        ErrorKind::Config if e.msg.starts_with("File contains no section headers.") => {
            "configparser.MissingSectionHeaderError".to_string()
        }
        ErrorKind::Config if e.msg.starts_with("Source contains parsing errors: ") => "configparser.ParsingError".to_string(),
        ErrorKind::Config => "configparser.Error".to_string(),
        ErrorKind::Pins => "pins.error".to_string(),
        ErrorKind::Command => "gcode.CommandError".to_string(),
        ErrorKind::Internal(t) => t.clone(),
        ErrorKind::NotPorted => "kiln-host".to_string(),
        ErrorKind::Ready => "Exception".to_string(),
    };
    log::error(&format!("{header}\nTraceback (most recent call last):\n  (kiln-host: no Python traceback)\n{pytype}: {}", e.msg));
}

#[optimize(size)]
fn write_trace(path: &Option<String>, p: &kiln_config::Printer, res: &kiln_config::Result<()>) {
    if let Some(path) = path
        && let Err(e) = std::fs::write(path, format!("{}\n", p.trace_json(res, "kiln-host")))
    {
        die(&format!("{path}: {e}"));
    }
}

/// An option of the oracle's test harness in a build without it: exit 2
#[optimize(size)]
fn no_harness(opt: &str) -> ! {
    die_code(&format!("{opt}: built without the test-harness feature (cargo build --features test-harness)"), 2)
}

// main's --heater-replay arguments
#[cfg(feature = "test-harness")]
#[optimize(size)]
fn heater_replay_main(mut it: impl Iterator<Item = String>) -> ! {
    let scenario = it.next().unwrap_or_else(|| die("--heater-replay needs a SCENARIO.json"));
    let mut a = heater_replay::Args {
        scenario,
        config: String::new(),
        start_args: StartArgs::default(),
        klippy_dir: None,
        out: None,
        perturb_kp: false,
    };
    while let Some(arg) = it.next() {
        let mut val = || it.next().unwrap_or_else(|| die(&format!("{arg} needs a value")));
        match arg.as_str() {
            "--config" => a.config = val(),
            "-d" => a.start_args.arg_dictionary(&val()),
            "--klippy" => a.klippy_dir = Some(val()),
            "-o" => a.out = Some(val()),
            "--perturb-kp" => a.perturb_kp = true,
            _ => die(&format!("--heater-replay: unknown argument {arg}")),
        }
    }
    if a.config.is_empty() {
        die("--heater-replay needs --config CONFIG.json");
    }
    std::process::exit(heater_replay::main(a));
}

// main's --live-replay arguments (tools/edge-oracle/live-replay)
#[cfg(feature = "test-harness")]
#[optimize(size)]
fn live_replay_main(mut it: impl Iterator<Item = String>) -> ! {
    let scenario = it.next().unwrap_or_else(|| die("--live-replay needs a SCENARIO.json"));
    let mut a = live::replay::Args { scenario, out: None, dicts: String::new(), ifs_dicts: None, plugins: None, streams: String::new(), perturb: None };
    while let Some(arg) = it.next() {
        let mut val = || it.next().unwrap_or_else(|| die(&format!("{arg} needs a value")));
        match arg.as_str() {
            "-o" => a.out = Some(val()),
            "--dicts" => a.dicts = val(),
            "--ifs-dicts" => a.ifs_dicts = Some(val()),
            "--plugins" => a.plugins = Some(val()),
            "--streams" => a.streams = val(),
            "--perturb" => a.perturb = Some(val()),
            _ => die(&format!("--live-replay: unknown argument {arg}")),
        }
    }
    if a.dicts.is_empty() || a.streams.is_empty() {
        die("--live-replay needs --dicts DIR and --streams DIR");
    }
    std::process::exit(live::replay::main(a));
}

#[optimize(size)]
fn main() {
    {
        let mut it = std::env::args().skip(1);
        match it.next().as_deref() {
            #[cfg(feature = "test-harness")]
            Some("--heater-replay") => heater_replay_main(it),
            #[cfg(feature = "test-harness")]
            Some("--live-replay") => live_replay_main(it),
            #[cfg(not(feature = "test-harness"))]
            Some(a @ ("--heater-replay" | "--live-replay")) => no_harness(a),
            _ => {}
        }
    }
    let o = parse_args(std::env::args().skip(1));
    let Some(config) = o.config.clone() else { die(&format!("Incorrect number of arguments\n{USAGE}")) };
    if o.mode() == Mode::Live {
        // klippy.py without -o: the boards, the API server (-a), the G-code
        // tty (-I) or file (-i) on the reactor (live/)
        live::main(live::Opts {
            config,
            debuginput: o.debuginput,
            inputtty: if o.inputtty_set { Some(o.inputtty) } else { None },
            apiserver: o.apiserver,
            logfile: o.logfile,
            verbose: o.verbose,
            allow_device: o.allow_device,
            stats: o.stats,
            argv: std::env::args().collect(),
        });
    }
    let Opts { debuginput, logfile, verbose, start_args, mcu_config, config_trace, float_trace, stats, api_bench, apiserver, .. } = o;
    let mut klippy_args = std::collections::HashMap::new();
    if let Some(p) = logfile {
        let f = std::fs::File::create(&p).unwrap_or_else(|e| die(&e.to_string()));
        log::set_sink(Box::new(std::io::LineWriter::new(f)));
        klippy_args.insert("log_file".to_string(), p);
    }
    if let Some(p) = float_trace {
        let f = std::fs::File::create(&p).unwrap_or_else(|e| die(&format!("{p}: {e}")));
        kiln_chelper::trace::start(Box::new(std::io::BufWriter::new(f)));
    }
    if verbose {
        log::set_level(log::DEBUG);
    }
    let input = debuginput.unwrap_or_else(|| die(&format!("no -i FILE.gcode (batch mode reads a file)\n{USAGE}")));
    let out = start_args.debugoutput.clone().expect("batch mode");
    // debuginput = open(options.debuginput, 'rb'): start_args['gcode_fd']
    let gcode = std::fs::File::open(&input).unwrap_or_else(|e| die(&format!("{input}: {e}")));
    let mcu_json = mcu_config.map(|p| {
        let text = std::fs::read_to_string(&p).unwrap_or_else(|e| die(&format!("{p}: {e}")));
        let j: serde_json::Value = serde_json::from_str(&text).unwrap_or_else(|e| die(&format!("{p}: {e}")));
        j.get("mcu").cloned().unwrap_or_else(|| die(&format!("{p}: no \"mcu\" object (tools/edge-oracle.sh -C)")))
    });
    // klippy.py main(): the start arguments
    for (k, v) in &start_args.dictionary {
        klippy_args.insert(k.clone(), v.clone());
    }
    klippy_args.insert("debuginput".to_string(), input);
    klippy_args.insert("debugoutput".to_string(), out);
    klippy_args.insert("start_reason".to_string(), "startup".to_string());
    // -a: webhooks' ServerSocket (not opened with file input, as klippy)
    if let Some(a) = apiserver {
        klippy_args.insert("apiserver".to_string(), a);
    }
    let trace = config_trace.is_some();
    // klippy.py main(): a Printer per run; RESTART (and SAVE_CONFIG's
    // restart) builds the next one from the config again, with the same
    // G-code file (start_args['gcode_fd'], at its end by then) and the
    // same output files (opened again: the last Printer's streams stay)
    let mut first = true;
    let result = loop {
        let sc = printer::StartConfig {
            config_file: config.clone(),
            start_args: start_args.clone(),
            input: Some(gcode.try_clone().unwrap_or_else(|e| die(&e.to_string()))),
            live: None,
            mcu_json: mcu_json.clone(),
            klippy_args: klippy_args.clone(),
            trace,
        };
        let mut host = match printer::Host::start(sc) {
            Ok(h) => h,
            Err((err, p)) => {
                match err {
                    printer::StartError::Klippy(e) => {
                        // klippy.py _connect's error paths
                        use kiln_config::ErrorKind;
                        let restart = kiln_config::printer::MESSAGE_RESTART;
                        let (header, state) = match e.kind {
                            ErrorKind::Config | ErrorKind::Pins => ("Config error", format!("{}\n{restart}", e.msg)),
                            _ => ("Unhandled exception during connect", format!("Internal error during connect: {}\n{restart}", e.msg)),
                        };
                        log_exception(header, &e);
                        if let Some(mut p) = p {
                            p.set_state(&state);
                            write_trace(&config_trace, &p, &Err(e));
                        }
                        // klippy.py: sys.exit(-1) after error_exit
                        exit(255);
                    }
                    printer::StartError::Host(m) => {
                        log::error(&m);
                        if let Some(p) = p {
                            let e = kiln_config::Error { kind: kiln_config::ErrorKind::NotPorted, msg: m.clone() };
                            write_trace(&config_trace, &p, &Err(e));
                        }
                        eprintln!("{m}");
                        exit(3);
                    }
                }
            }
        };
        let res = match host.ready_error.clone() {
            Some(e) => Err(e),
            None => Ok(()),
        };
        if first {
            write_trace(&config_trace, &host.printer, &res);
        }
        if let Some(rounds) = api_bench {
            let r = extras::pkg_w::api_bench(&mut host, rounds);
            let (user, sys, hwm, rss) = proc_stats();
            eprintln!("{r}; cpu user {user:.2} s sys {sys:.2} s; VmHWM {hwm} kB VmRSS {rss} kB");
            exit(0);
        }
        let t_run = std::time::Instant::now();
        host.run();
        let t_run = t_run.elapsed().as_secs_f64();
        let (errors, unknown) = (host.n_errors, host.n_unknown);
        let result = host.printer.run_result;
        let shutdown = host.w.borrow().shutdown_msg.clone();
        {
            let s = host.reactor.stats();
            let counters = format!(
                "{} reads, {} dispatch iterations, {} timers run, {} pauses, {} switches, {} greenlets, {} batch sleeps, greenlet stack high water {} kB",
                host.gcode_io.n_reads,
                s.iterations,
                s.timers_run,
                s.pauses,
                s.switches,
                s.greenlets,
                s.batch_sleeps,
                host.reactor.stack_high_water() / 1024
            );
            log::debug(&format!("kiln-host: {counters}"));
            if stats {
                let (user, sys, hwm, rss) = proc_stats();
                eprintln!(
                    "kiln-host stats: config load {:.3} s, connect+ready {:.3} s, run {:.3} s; cpu user {:.2} s sys {:.2} s; \
                     VmHWM {hwm} kB VmRSS {rss} kB; {counters}",
                    host.t_load, host.t_connect, t_run, user, sys
                );
                // commands still without a runtime handler (stage 7 F's check)
                let g = &host.printer.gcode;
                let mut un: Vec<String> = Vec::new();
                for (_, e) in g.ready.iter().chain(g.base.iter()) {
                    if let kiln_config::gcode_commands::Cmd::Unported(n) = &e.h {
                        if !un.contains(n) {
                            un.push(n.clone());
                        }
                    }
                }
                for (c, m) in g.mux.iter() {
                    for (_, h) in &m.values {
                        if let kiln_config::gcode_commands::Cmd::Unported(_) = h {
                            un.push(format!("{c} (mux)"));
                        }
                    }
                }
                eprintln!("kiln-host stats: {} commands not ported{}{}", un.len(), if un.is_empty() { "" } else { ": " }, un.join(" "));
            }
        }
        host.finish();
        // klippy.py: printer.reactor.finalize() after the run
        host.reactor.finalize();
        if errors != 0 || unknown != 0 {
            eprintln!("kiln-host: {errors} command errors, {unknown} unknown commands (see the log)");
        }
        if let Some(m) = shutdown {
            eprintln!("kiln-host: shutdown: {m}");
            exit(3);
        }
        match result {
            Some("exit") | Some("error_exit") | None => break result,
            Some(res) => {
                // main_reactor = printer = None (as live mode's run_printer)
                let mgr = host.w.borrow().mgr as *const kiln_chelper::SteppersyncMgr as *mut kiln_chelper::SteppersyncMgr;
                for t in host.reactor.timers() {
                    host.reactor.unregister_timer(&t);
                }
                if let Some(fh) = host.gcode_io.fd_handle.take() {
                    host.reactor.unregister_fd(&fh);
                }
                kiln_config::modules::motion_stepper::forget(&host.printer);
                drop(host);
                // SAFETY: Box::leak'd in Build::new for that Printer only;
                // its users (the Host's steppersync handles) are gone
                unsafe { drop(Box::from_raw(mgr)) };
                // time.sleep(1.) is wall time: nothing to wait for here
                log::info("Restarting printer");
                klippy_args.insert("start_reason".to_string(), res.to_string());
                first = false;
            }
        }
        };
        // klippy.py: sys.exit(-1) after an error_exit (a command error in
        // batch mode)
    exit(if result == Some("error_exit") { 255 } else { 0 });
}
