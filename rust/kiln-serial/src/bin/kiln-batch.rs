//! kiln-batch: the MCU side of klippy's batch mode in Rust. Attaches every
//! MCU of a resolved-config dump to its file, sends what klippy sends at
//! startup (config, finalize_config with klippy's CRC, init commands), then
//! optional extra commands per MCU, and writes the streams as klippy does
//! (`-o out.serial` -> out.serial, out.serial-eboard, out.serial-ifs).
//!
//! usage: kiln-batch CONFIG.json -o OUT -d DICT [-d NAME=DICT]...
//!            [--cmds NAME=FILE]... [-l LOG]
//!
//! CONFIG.json: `tools/edge-oracle.sh -C` (or an oracle dir's config.json).
//! --cmds: one command per line in klippy's text form (e.g. "queue_step
//! oid=5 interval=1000 count=10 add=0"), sent on the MCU's default queue
//! after its config; "#" lines are skipped. MCU names as in klippy ("mcu"
//! is the primary). Exit 1 on an error.

use kiln_serial::batch::{BatchHost, StartArgs, boards_from_config_dump};
use kiln_serial::log;

fn die(msg: &str) -> ! {
    eprintln!("kiln-batch: {msg}");
    std::process::exit(1);
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut config = None;
    let mut start_args = StartArgs::default();
    let mut cmds: Vec<(String, String)> = Vec::new();
    let mut it = args.into_iter();
    while let Some(a) = it.next() {
        let mut val = || it.next().unwrap_or_else(|| die(&format!("{a} needs a value")));
        match a.as_str() {
            "-o" => start_args.debugoutput = Some(val()),
            "-d" => start_args.arg_dictionary(&val()),
            "--cmds" => {
                let v = val();
                let (n, f) = v.split_once('=').unwrap_or_else(|| die("--cmds NAME=FILE"));
                cmds.push((n.to_string(), f.to_string()));
            }
            "-l" => {
                let f = std::fs::File::create(val()).unwrap_or_else(|e| die(&e.to_string()));
                log::set_sink(Box::new(std::io::LineWriter::new(f)));
            }
            _ if config.is_none() && !a.starts_with('-') => config = Some(a),
            _ => die("usage: kiln-batch CONFIG.json -o OUT -d DICT [-d NAME=DICT]... [--cmds NAME=FILE]... [-l LOG]"),
        }
    }
    let config = config.unwrap_or_else(|| die("no CONFIG.json"));
    let text = std::fs::read_to_string(&config).unwrap_or_else(|e| die(&format!("{config}: {e}")));
    let dump: serde_json::Value = serde_json::from_str(&text).unwrap_or_else(|e| die(&format!("{config}: {e}")));
    let boards = boards_from_config_dump(&dump).unwrap_or_else(|e| die(&e));
    let host = BatchHost::start(start_args, boards).unwrap_or_else(|e| die(&e.0));
    for (name, file) in &cmds {
        let m = host.mcu(name).unwrap_or_else(|| die(&format!("--cmds: no MCU '{name}'")));
        let text = std::fs::read_to_string(file).unwrap_or_else(|e| die(&format!("{file}: {e}")));
        for line in text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')) {
            m.serial.send(line, 0, 0).unwrap_or_else(|e| die(&format!("{name}: {line}: {}", e.0)));
        }
    }
    host.finish();
}
