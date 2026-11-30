//! kiln-config-check: load a Klipper config as klippy does and print
//! klippy's config error (or OK) and its warnings.
//!
//! usage: kiln-config-check [--json OUT.json] [--replay KLIPPY_TRACE.json]
//!                          CONFIG [klippy.py options]
//!
//! --replay (development): modules not ported yet replay what klippy did
//! for their sections in that trace of the same config (replay.rs).
//! klippy.py's own options (-i, -o, -d, -l, -a, -I, -v) are accepted and
//! noted in the start arguments, so the tool runs where klippy.py would
//! (tools/edge-oracle.sh -R). With -o (batch mode) and a dictionary per
//! MCU (-d FILE, -d NAME=FILE) the connect-phase checks run as klippy's
//! (connect_checks.rs: pin names, reserved pins, buses, soft PWM); without
//! -o only the config and the modules' own connect checks. --json writes
//! the trace and result in config_trace.py's format. Exit 0 when the config
//! loads, 1 on a config error (or a ready handler's), 3 when it needs a
//! module not ported yet, 2 on bad usage.

use kiln_config::{ErrorKind, Printer, modules};
use serde_json::{Value as Json, json};
use std::collections::HashMap;
use std::rc::Rc;

fn usage() -> ! {
    eprintln!("usage: kiln-config-check [--json OUT.json] [--replay KLIPPY_TRACE.json] CONFIG [klippy.py options]");
    std::process::exit(2);
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut json_out = None;
    let mut replay = None;
    let mut config = None;
    let mut start_args: HashMap<String, String> = HashMap::new();
    let mut i = 0;
    while i < args.len() {
        let a = args[i].as_str();
        let val = |i: usize| args.get(i + 1).cloned().unwrap_or_else(|| usage());
        match a {
            "--json" => {
                json_out = Some(val(i));
                i += 1;
            }
            "--replay" => {
                replay = Some(val(i));
                i += 1;
            }
            "-i" | "--debuginput" => {
                start_args.insert("debuginput".into(), val(i));
                i += 1;
            }
            "-o" | "--debugoutput" => {
                start_args.insert("debugoutput".into(), val(i));
                i += 1;
            }
            "-l" | "--logfile" => {
                start_args.insert("log_file".into(), val(i));
                i += 1;
            }
            "-a" | "--api-server" => {
                start_args.insert("apiserver".into(), val(i));
                i += 1;
            }
            "-d" | "--dictionary" => {
                // klippy.py arg_dictionary: [MCU=]FILE
                let v = val(i);
                match v.split_once('=') {
                    Some((mcu, f)) => start_args.insert(format!("dictionary_{mcu}"), f.to_string()),
                    None => start_args.insert("dictionary".into(), v),
                };
                i += 1;
            }
            "-I" | "--input-tty" => i += 1,
            "-v" => {}
            "-h" | "--help" => usage(),
            _ if a.starts_with('-') => usage(),
            _ => {
                if config.is_some() {
                    usage();
                }
                config = Some(a.to_string());
            }
        }
        i += 1;
    }
    let Some(config) = config else { usage() };
    start_args.insert("config_file".into(), config);
    start_args.insert("start_reason".into(), "startup".into());

    let mut printer = Printer::new(Rc::new(modules::registry()), start_args);
    #[cfg(not(feature = "test-harness"))]
    if replay.is_some() {
        eprintln!("kiln-config-check: --replay needs a build with the test-harness feature (cargo build --features test-harness)");
        std::process::exit(2);
    }
    #[cfg(feature = "test-harness")]
    if let Some(r) = replay {
        match kiln_config::replay::Replay::load(&r) {
            Ok(r) => printer.replay = Some(Rc::new(r)),
            Err(e) => {
                eprintln!("kiln-config-check: {e}");
                std::process::exit(2);
            }
        }
    }
    let res = printer.connect();
    let shared = printer.shared.clone();
    let warnings: Vec<String> = shared
        .warnings
        .borrow()
        .status
        .iter()
        .map(|w| w["message"].as_str().unwrap_or("").to_string())
        .collect();
    let log_warnings: Vec<(&str, String)> = shared.warnings.borrow().log.clone();
    let (mut error, mut internal, mut not_ported, mut ready) = (Json::Null, Json::Null, Json::Null, Json::Null);
    let code = match &res {
        Ok(()) => {
            println!("OK");
            0
        }
        Err(e) => {
            match &e.kind {
                ErrorKind::Config | ErrorKind::Pins => error = json!(e.state_text()),
                ErrorKind::NotPorted => not_ported = json!(e.msg),
                ErrorKind::Ready => ready = json!(e.state_text()),
                _ => internal = json!(e.state_text()),
            }
            println!("{}", e.state_text());
            if e.kind == ErrorKind::NotPorted { 3 } else { 1 }
        }
    };
    for w in &warnings {
        println!("warning: {w}");
    }
    for (phase, w) in &log_warnings {
        if *phase != "connect" {
            println!("log warning: {w}");
        }
    }
    if let Some(path) = json_out {
        let status: Vec<Json> = shared.warnings.borrow().status.clone();
        let out = json!({
            "format": "kiln-edge-config-trace 1",
            "tool": "kiln-config-check",
            "result": {
                "error": error,
                "internal_error": internal,
                "not_ported": not_ported,
                "ready_error": ready,
                "error_phase": if res.is_err() { json!(shared.phase.get()) } else { Json::Null },
                "warnings": warnings,
                "status_warnings": status,
                "log_warnings": log_warnings.iter().map(|(p, m)| json!({"phase": p, "msg": m})).collect::<Vec<_>>(),
                "phase": shared.phase.get(),
            },
            "ops": shared.trace.borrow().ops,
        });
        if let Err(e) = std::fs::write(&path, format!("{}\n", out)) {
            eprintln!("kiln-config-check: {path}: {e}");
            std::process::exit(2);
        }
    }
    std::process::exit(code);
}
