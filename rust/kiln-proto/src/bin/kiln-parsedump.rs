//! kiln-parsedump DICT FILE: decode a serial dump (e.g. klippy batch mode
//! `-o out.serial`) with an MCU data dictionary. Same output as Klipper's
//! `klippy/parsedump.py`: one line per message, the `seq:` line dropped,
//! "ERROR:root:Invalid data" on stderr for each byte skipped.
//!
//! kiln-parsedump --roundtrip DICT FILE: instead of the text, decode and
//! re-encode every block and compare the bytes; prints counts, exit 1 on a
//! mismatch. Blocks with unknown or truncated messages are counted apart.

use std::io::Write;
use std::process::ExitCode;

use kiln_proto::MessageParser;
use kiln_proto::frame::{Check, check_packet};

fn main() -> ExitCode {
    let mut args: Vec<String> = std::env::args().collect();
    let roundtrip = args.get(1).is_some_and(|a| a == "--roundtrip");
    if roundtrip {
        args.remove(1);
    }
    if args.len() != 3 {
        eprintln!("usage: kiln-parsedump [--roundtrip] DICT FILE");
        return ExitCode::from(2);
    }
    let read = |p: &str| {
        std::fs::read(p).map_err(|e| {
            eprintln!("kiln-parsedump: {p}: {e}");
        })
    };
    let Ok(dict) = read(&args[1]) else { return ExitCode::FAILURE };
    let Ok(data) = read(&args[2]) else { return ExitCode::FAILURE };
    let mp = match MessageParser::from_dict(&dict) {
        Ok(mp) => mp,
        Err(e) => {
            eprintln!("kiln-parsedump: {e}");
            return ExitCode::FAILURE;
        }
    };
    if roundtrip {
        return run_roundtrip(&mp, &data);
    }
    let stdout = std::io::stdout();
    let mut out = std::io::BufWriter::with_capacity(1 << 16, stdout.lock());
    let mut pos = 0;
    let mut rc = ExitCode::SUCCESS;
    loop {
        match check_packet(&data[pos..]) {
            Check::NeedMore => break,
            Check::Discard(n) => {
                // logging.error() at module level: basicConfig format
                eprintln!("ERROR:root:Invalid data");
                pos += n;
            }
            Check::Block(l) => {
                let block = &data[pos..pos + l];
                match mp.dump(block) {
                    Ok(msgs) => {
                        let _ = out.write_all(msgs[1..].join("\n").as_bytes());
                        let _ = out.write_all(b"\n");
                    }
                    Err(e) => {
                        // parsedump.py dies here with a traceback
                        let _ = out.flush();
                        eprintln!("kiln-parsedump: offset {pos}: {e}");
                        rc = ExitCode::FAILURE;
                        break;
                    }
                }
                pos += l;
            }
        }
    }
    let _ = out.flush();
    rc
}

fn run_roundtrip(mp: &MessageParser, data: &[u8]) -> ExitCode {
    let (mut blocks, mut msgs, mut skipped, mut bad, mut invalid) = (0, 0, 0, 0, 0);
    let mut pos = 0;
    loop {
        match check_packet(&data[pos..]) {
            Check::NeedMore => break,
            Check::Discard(n) => {
                invalid += n;
                pos += n;
            }
            Check::Block(l) => {
                let block = &data[pos..pos + l];
                match mp.parse_block(block) {
                    Ok(ms) => match mp.reencode_block(block) {
                        Ok(again) if again == block => {
                            blocks += 1;
                            msgs += ms.len();
                        }
                        Ok(_) => {
                            eprintln!("roundtrip: offset {pos}: bytes differ");
                            bad += 1;
                        }
                        Err(_) => skipped += 1,
                    },
                    Err(_) => skipped += 1,
                }
                pos += l;
            }
        }
    }
    println!("blocks={blocks} messages={msgs} mismatched={bad} not_encodable={skipped} invalid_bytes={invalid}");
    if bad > 0 { ExitCode::FAILURE } else { ExitCode::SUCCESS }
}
