//! kiln-motion-replay CONFIG.cfg SEQ.gcode batch|live
//!
//! Runs a motion oracle sequence (tests/seq) through the Rust planner
//! and prints the same record lines as tests/motion_ref.py writes to
//! SEQ.CONFIG.MODE.ref.
use kiln_motion::config::Config;
use std::io::Write;

fn main() {
    let a: Vec<String> = std::env::args().collect();
    if a.len() != 4 || !(a[3] == "batch" || a[3] == "live") {
        eprintln!("usage: kiln-motion-replay CONFIG.cfg SEQ.gcode batch|live");
        std::process::exit(2);
    }
    let cfg = Config::parse(&std::fs::read_to_string(&a[1]).expect("config"));
    let seq = std::fs::read_to_string(&a[2]).expect("sequence");
    let out = kiln_motion::replay::run(&cfg, &seq, a[3] == "live");
    let mut o = std::io::BufWriter::new(std::io::stdout().lock());
    for l in out {
        writeln!(o, "{l}").unwrap();
    }
}
