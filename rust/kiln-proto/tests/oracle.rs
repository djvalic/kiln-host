//! Acceptance tests against Kiln's MCU dictionaries and the stage 0 oracle.
//!
//! - Encodings checked against Klipper's msgproto.py (values recorded from
//!   the pinned klippy, `MessageParser.create_command`).
//! - Every board stream in the oracle dirs: decoded text equals the stored
//!   parsedump.py output (`BOARD.txt`) byte for byte, and every block
//!   decodes and re-encodes to the same bytes.
//!
//! Oracle dirs: `KILN_ORACLE_DIRS` (colon separated), default
//! `$KILN_EDGE_CACHE/oracle-check:$KILN_EDGE_CACHE/oracle` (KILN_EDGE_CACHE
//! default `~/.cache/kiln-edge`). Missing dirs
//! are skipped unless `KILN_ORACLE_REQUIRED=1` (check-oracle.sh sets it).

use std::path::{Path, PathBuf};

use kiln_proto::frame::{Check, check_packet, encode_msgblock};
use kiln_proto::identify::Identify;
use kiln_proto::{MessageParser, Value};

fn repo() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn dict_path(board: &str) -> PathBuf {
    let d = repo().join("data/mcu-dicts");
    let pin = if board == "ifs" { "FLASHED_IFS" } else { "FLASHED" };
    let ver = std::fs::read_to_string(d.join(pin)).expect("mcu-dicts pin");
    d.join(ver.trim()).join(format!("{board}.dict"))
}

fn parser(board: &str) -> MessageParser {
    MessageParser::from_dict(&std::fs::read(dict_path(board)).unwrap()).unwrap()
}

#[test]
fn encodings_match_klipper() {
    let mp = parser("mainboard");
    let cases = [
        ("queue_step oid=3 interval=1000 count=10 add=-2", "160387680a7e"),
        (
            "config_digital_out oid=14 pin=PB9 value=0 default_value=0 max_duration=432000000",
            "110e19000081cdff9800",
        ),
        ("spi_send oid=2 data=0x01ff7e", "2302040001ff7e"),
        ("queue_digital_out oid=5 clock=4294967295 on_ticks=0x10", "0f058fffffff7f10"),
        ("config_analog_in oid=13 pin=ADC_TEMPERATURE", "210d817e"),
        ("identify offset=0 count=40", "010028"),
    ];
    for (cmd, hex) in cases {
        let b = mp.create_command(cmd).unwrap();
        assert_eq!(to_hex(&b), hex, "{cmd}");
        // and back to the text form ("0x01ff7e" is 4 bytes: len("0x01ff7e")//2)
        let blk = encode_msgblock(1, &b);
        let text = mp.dump(&blk).unwrap();
        let want = cmd.replace("0x01ff7e", "b'\\x00\\x01\\xff~'").replace("0x10", "16");
        assert_eq!(text[1], want);
    }
    assert_eq!(to_hex(&encode_msgblock(3, &mp.create_command("get_uptime").unwrap())), "06130416377e");
    assert_eq!(mp.lookup_msgid("queue_step oid=%c interval=%u count=%hu add=%hi").unwrap(), 22);
    // typed encode from a format string
    let qs = mp.lookup_command("queue_step oid=%c interval=%u count=%hu add=%hi").unwrap();
    let b = qs
        .encode(&[Value::Int(3), Value::Int(1000), Value::Int(10), Value::Int(-2)])
        .unwrap();
    assert_eq!(to_hex(&b), "160387680a7e");
    assert!(mp.lookup_command("queue_step oid=%c").is_err());
    // errors as Klipper words them
    assert_eq!(
        mp.create_command("config_analog_in oid=1 pin=PZ9").unwrap_err().0,
        "Unknown value 'PZ9' in enumeration 'pin'"
    );
    assert_eq!(mp.create_command("nope x=1").unwrap_err().0, "Unknown command: nope");
    assert_eq!(
        mp.create_command("queue_step oid=3").unwrap_err().0,
        "Unable to encode: queue_step"
    );
    assert_eq!(
        mp.create_command("queue_step oid=x interval=1 count=1 add=1").unwrap_err().0,
        "Unable to extract params from: queue_step"
    );
    // enumeration ranges expanded
    let pin = mp.enumeration("pin").unwrap();
    assert_eq!(pin.value("PA0").unwrap(), 0);
    assert_eq!(pin.value("PB9").unwrap(), 25);
    assert_eq!(pin.name_of(254), "ADC_TEMPERATURE");
    assert_eq!(pin.name_of(9999), "?9999");
    assert!(!mp.version.is_empty());
    assert!(mp.get_constant_int("CLOCK_FREQ").unwrap() > 0);
}

#[test]
fn identify_round_trip() {
    use std::io::Write;
    let raw = std::fs::read(dict_path("eboard")).unwrap();
    let mut z = flate2::write::ZlibEncoder::new(vec![], flate2::Compression::best());
    z.write_all(&raw).unwrap();
    let zdata = z.finish().unwrap();
    // fake MCU answering with the default message ids
    let boot = MessageParser::default();
    let resp = boot.format_by_name("identify_response").unwrap().clone();
    let mut id = Identify::new();
    let mut rounds = 0;
    loop {
        let req = id.request();
        let m = boot.parse(&encode_msgblock(1, &req)).unwrap();
        let (off, cnt) = (m.int("offset").unwrap() as usize, m.int("count").unwrap() as usize);
        let chunk = &zdata[off.min(zdata.len())..(off + cnt).min(zdata.len())];
        let payload = resp.encode(&[Value::Int(off as i64), Value::Bytes(chunk.to_vec())]).unwrap();
        let r = boot.parse(&encode_msgblock(2, &payload)).unwrap();
        rounds += 1;
        if id.response(&r).unwrap() {
            break;
        }
    }
    assert_eq!(rounds, zdata.len().div_ceil(40) + 1);
    let mp = id.parser("eboard: ").unwrap();
    assert_eq!(mp.raw_identify_data, raw);
    assert_eq!(mp.version, parser("eboard").version);
}

fn oracle_dirs() -> Vec<PathBuf> {
    let cache = std::env::var("KILN_EDGE_CACHE")
        .unwrap_or(format!("{}/.cache/kiln-edge", std::env::var("HOME").unwrap_or_default()));
    let spec = std::env::var("KILN_ORACLE_DIRS").unwrap_or(format!("{cache}/oracle-check:{cache}/oracle"));
    spec.split(':').filter(|s| !s.is_empty()).map(PathBuf::from).collect()
}

#[test]
fn oracle_streams() {
    let required = std::env::var("KILN_ORACLE_REQUIRED").is_ok_and(|v| v == "1");
    let boards = [("out.serial", "mainboard"), ("out.serial-eboard", "eboard"), ("out.serial-ifs", "ifs")];
    let parsers: Vec<MessageParser> = boards.iter().map(|(_, b)| parser(b)).collect();
    let (mut streams, mut blocks, mut msgs) = (0, 0, 0);
    let mut failures = vec![];
    for dir in oracle_dirs() {
        let Ok(rd) = std::fs::read_dir(&dir) else {
            assert!(!required, "oracle dir missing: {}", dir.display());
            eprintln!("skip: no {}", dir.display());
            continue;
        };
        let mut cases: Vec<PathBuf> = rd.flatten().map(|e| e.path()).filter(|p| p.is_dir()).collect();
        cases.sort();
        for case in cases {
            for ((stream, board), mp) in boards.iter().zip(&parsers) {
                let (sp, tp) = (case.join(stream), case.join(format!("{board}.txt")));
                let (Ok(data), Ok(want)) = (std::fs::read(&sp), std::fs::read(&tp)) else {
                    continue;
                };
                streams += 1;
                let mut text = Vec::new();
                let mut pos = 0;
                loop {
                    match check_packet(&data[pos..]) {
                        Check::NeedMore => break,
                        Check::Discard(n) => {
                            failures.push(format!("{}: invalid data at {pos}", sp.display()));
                            pos += n;
                        }
                        Check::Block(l) => {
                            let blk = &data[pos..pos + l];
                            let lines = mp.dump(blk).unwrap();
                            text.extend_from_slice(lines[1..].join("\n").as_bytes());
                            text.push(b'\n');
                            let again = mp.reencode_block(blk).unwrap();
                            if again != blk {
                                failures.push(format!("{}: round trip differs at {pos}", sp.display()));
                            }
                            blocks += 1;
                            msgs += lines.len() - 1;
                            pos += l;
                        }
                    }
                }
                if text != want {
                    failures.push(format!("{}: text differs from {}", sp.display(), tp.display()));
                }
            }
        }
    }
    eprintln!("oracle: {streams} streams, {blocks} blocks, {msgs} messages compared");
    assert!(failures.is_empty(), "{failures:#?}");
    assert!(!required || streams > 0, "no oracle streams found");
}

fn to_hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}
