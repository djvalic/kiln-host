//! kiln-reactor: the reactor's own checks.
//!
//! usage: kiln-reactor --scenario FILE.json [--force-nesting]
//!        kiln-reactor --selftest [--switches N] [--wrong-guard]
//!
//! `--scenario`: run a tools/edge-oracle/reactor-py scenario, print its
//! trace (as reactor_ref.py does with klippy's reactor.py).
//! `--force-nesting`: the oracle's wrong build (resumes forced to nest, as
//! kiln-host's old batch model): the non-nested scenarios must differ.
//! `--selftest`: f64 work in 8 greenlets across 10^5 switches, a stack
//! guard hit, the switch cost (selftest.rs). `--wrong-guard`: the guard
//! check against stacks without a guard page (must fail).

use std::io::Write;

fn die(msg: &str) -> ! {
    eprintln!("kiln-reactor: {msg}");
    std::process::exit(2);
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut scenario = None;
    let mut selftest = false;
    let mut force_nesting = false;
    let mut wrong_guard = false;
    let mut switches = 100_000u64;
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--scenario" => scenario = Some(it.next().unwrap_or_else(|| die("--scenario needs a file")).clone()),
            "--force-nesting" => force_nesting = true,
            "--selftest" => selftest = true,
            "--wrong-guard" => wrong_guard = true,
            "--switches" => {
                switches = it.next().and_then(|v| v.parse().ok()).unwrap_or_else(|| die("--switches needs a number"))
            }
            _ => die("usage: kiln-reactor --scenario FILE.json [--force-nesting] | --selftest [--switches N] [--wrong-guard]"),
        }
    }
    if selftest {
        std::process::exit(if kiln_reactor::selftest::main(switches, wrong_guard) { 0 } else { 1 });
    }
    let Some(path) = scenario else { die("--scenario FILE or --selftest") };
    let text = std::fs::read_to_string(&path).unwrap_or_else(|e| die(&format!("{path}: {e}")));
    let sc: serde_json::Value = serde_json::from_str(&text).unwrap_or_else(|e| die(&format!("{path}: {e}")));
    let lines = kiln_reactor::scenario::run(sc, force_nesting);
    let mut out = std::io::stdout().lock();
    for l in lines {
        writeln!(out, "{l}").unwrap();
    }
}
