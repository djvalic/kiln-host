//! Equivalence with the real klippy planner (tests/motion_ref.py).
//!
//! Every sequence in tests/seq runs on both configs (ad5x = Kiln's
//! klipper/ad5x.cfg limits, cart = cartesian with every optional limit
//! at its default) in batch and live mode. The record stream must equal
//! the Python one byte for byte (floats as IEEE bits): tests/data/
//! digests.txt holds each stream's line count, byte count and CRC-32.
//! When a digest differs and the full Python streams are there
//! (rust/kiln-motion/check-oracle.sh writes them to
//! rust/target/motion-oracle), the first differing line is shown with its
//! floats decoded.

use kiln_motion::config::Config;
use kiln_motion::replay;
use std::path::{Path, PathBuf};

fn crc32(data: &[u8]) -> u32 {
    let mut table = [0u32; 256];
    for (i, t) in table.iter_mut().enumerate() {
        let mut c = i as u32;
        for _ in 0..8 {
            c = if c & 1 != 0 { 0xedb88320 ^ (c >> 1) } else { c >> 1 };
        }
        *t = c;
    }
    let mut crc = !0u32;
    for &b in data {
        crc = table[((crc ^ b as u32) & 0xff) as usize] ^ (crc >> 8);
    }
    !crc
}

fn decode(line: &str) -> String {
    line.split(' ')
        .map(|t| {
            if t.len() == 16 && t.chars().all(|c| c.is_ascii_hexdigit()) {
                format!("{:?}", f64::from_bits(u64::from_str_radix(t, 16).unwrap()))
            } else {
                t.to_string()
            }
        })
        .collect::<Vec<_>>()
        .join(" ")
}

#[test]
fn motion_matches_klippy() {
    let here = Path::new(env!("CARGO_MANIFEST_DIR"));
    let data = here.join("tests/data");
    let full: PathBuf = here.join("../target/motion-oracle");
    let digests = std::fs::read_to_string(data.join("digests.txt")).expect("tests/data/digests.txt");
    let mut runs = 0;
    let mut moves = 0;
    let mut bad = Vec::new();
    for l in digests.lines() {
        let f: Vec<&str> = l.split_whitespace().collect();
        let (name, nlines, nbytes, crc) = (f[0], f[1], f[2], f[3]);
        let parts: Vec<&str> = name.rsplitn(3, '.').collect();
        let (mode, cname, seq) = (parts[0], parts[1], parts[2]);
        let cfg = Config::parse(&std::fs::read_to_string(data.join(format!("{cname}.cfg"))).unwrap());
        let seqtext = std::fs::read_to_string(here.join(format!("tests/seq/{seq}.gcode"))).unwrap();
        let out = replay::run(&cfg, &seqtext, mode == "live");
        let text = out.join("\n") + "\n";
        runs += 1;
        moves += out.iter().filter(|l| l.starts_with("A ")).count();
        let got = format!("{} {} {:08x}", out.len(), text.len(), crc32(text.as_bytes()));
        let want = format!("{nlines} {nbytes} {crc}");
        if got == want {
            continue;
        }
        let mut msg = format!("{name}: got {got}, want {want}");
        if let Ok(reference) = std::fs::read_to_string(full.join(format!("{name}.ref"))) {
            for (i, (a, b)) in out.iter().zip(reference.lines()).enumerate() {
                if a != b {
                    msg += &format!("\n  line {}:\n  rust:   {}\n  python: {}", i + 1, decode(a), decode(b));
                    break;
                }
            }
        }
        bad.push(msg);
    }
    eprintln!("motion oracle: {runs} runs, {moves} trapq moves compared");
    assert!(runs >= 44, "digests.txt incomplete");
    assert!(bad.is_empty(), "{}", bad.join("\n"));
}
