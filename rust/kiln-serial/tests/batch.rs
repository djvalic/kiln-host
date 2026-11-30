//! Batch mode (klippy `-o`/`-d`): MCUs writing their streams to files.
//!
//! - `batch_writes_commands`: a small config and a few commands on two
//!   MCUs go to `out.serial` / `out.serial-eboard`; decoded with
//!   kiln-proto's `MessageParser::dump` (what kiln-parsedump prints) they
//!   are the expected lines, in queue order; blocks valid, seq from 1.
//! - `batch_preamble_equals_oracle`: the resolved config's MCU commands
//!   (`tools/edge-oracle.sh -C`) give the same startup streams as Python
//!   klippy's batch run of an empty G-code file (tests/data/batch, from
//!   `tests/batch_ref.sh`): same decoded lines in the same order and the
//!   same message bytes; only the packing into blocks may differ (klippy's
//!   follows wall-clock timing).

use std::path::{Path, PathBuf};

use kiln_proto::MessageParser;
use kiln_proto::frame::{Check, check_packet, crc16_ccitt};
use kiln_serial::batch::{BatchHost, StartArgs, boards_from_config_dump};
use kiln_serial::mcu::{BoardConfig, crc32};
use kiln_serial::serialqueue::CommandQueue;

fn repo() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

/// The flashed boards' data dictionaries (data/mcu-dicts, as the oracle)
fn dict(board: &str) -> PathBuf {
    let d = repo().join("data/mcu-dicts");
    let which = if board == "ifs" { "FLASHED_IFS" } else { "FLASHED" };
    let sub = std::fs::read_to_string(d.join(which)).unwrap();
    d.join(sub.trim()).join(format!("{board}.dict"))
}

fn tmpdir(name: &str) -> PathBuf {
    let p = std::env::temp_dir().join(format!("kiln-batch-test-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&p);
    std::fs::create_dir_all(&p).unwrap();
    p
}

fn start_args(dir: &Path) -> StartArgs {
    let mut sa = StartArgs::default();
    sa.debugoutput = Some(dir.join("out.serial").to_string_lossy().into());
    sa.arg_dictionary(dict("mainboard").to_str().unwrap());
    sa.arg_dictionary(&format!("eboard={}", dict("eboard").display()));
    sa.arg_dictionary(&format!("ifs={}", dict("ifs").display()));
    sa
}

/// Split a stream into blocks, checking framing, CRC and seq (1, 2, ...)
fn blocks(data: &[u8]) -> Vec<Vec<u8>> {
    let (mut pos, mut out) = (0, vec![]);
    while pos < data.len() {
        match check_packet(&data[pos..]) {
            Check::Block(l) => {
                let b = &data[pos..pos + l];
                let crc = crc16_ccitt(&b[..l - 3]);
                assert_eq!(((b[l - 3] as u16) << 8) | b[l - 2] as u16, crc);
                assert_eq!(b[1], 0x10 | ((out.len() as u8 + 1) & 0x0f), "seq of block {}", out.len());
                out.push(b.to_vec());
                pos += l;
            }
            other => panic!("bad stream at {pos}: {:?}", matches!(other, Check::NeedMore)),
        }
    }
    out
}

/// kiln-parsedump's text (one line per message, no seq line)
fn decode(dict_path: &Path, data: &[u8]) -> Vec<String> {
    let mp = MessageParser::from_dict(&std::fs::read(dict_path).unwrap()).unwrap();
    blocks(data).iter().flat_map(|b| mp.dump(b).unwrap()[1..].to_vec()).collect()
}

fn payload(data: &[u8]) -> Vec<u8> {
    blocks(data).iter().flat_map(|b| b[2..b.len() - 3].to_vec()).collect()
}

#[test]
fn start_args_like_klippy() {
    let mut sa = StartArgs::default();
    assert!(!sa.is_fileoutput());
    sa.debugoutput = Some("/tmp/o".into());
    sa.arg_dictionary("/d/main.dict");
    sa.arg_dictionary("eboard=/d/e=b.dict");
    assert_eq!(sa.files("mcu"), (Some("/tmp/o".into()), Some("/d/main.dict".into())));
    assert_eq!(sa.files("eboard"), (Some("/tmp/o-eboard".into()), Some("/d/e=b.dict".into())));
    assert_eq!(sa.files("ifs"), (Some("/tmp/o-ifs".into()), None));
}

fn board(name: &str, oids: u32, config: &[&str], init: &[&str]) -> BoardConfig {
    BoardConfig {
        name: name.into(),
        serial: String::new(),
        baud: 0,
        oid_count: oids,
        config_cmds: config.iter().map(|s| s.to_string()).collect(),
        restart_cmds: vec![],
        init_cmds: init.iter().map(|s| s.to_string()).collect(),
        expect_crc: None,
        responses: vec![],
    }
}

#[test]
fn batch_writes_commands() {
    let dir = tmpdir("cmds");
    let mcu_cfg = [
        "config_digital_out oid=0 pin=PB1 value=1 default_value=1 max_duration=0",
        "config_stepper oid=1 step_pin=PB13 dir_pin=PB12 invert_step=-1 step_pulse_ticks=14",
    ];
    let eb_cfg = ["config_digital_out oid=0 pin=PB5 value=0 default_value=0 max_duration=0"];
    let host = BatchHost::start(
        start_args(&dir),
        vec![
            board("mcu", 2, &mcu_cfg, &["queue_digital_out oid=0 clock={print_clock:0.200} on_ticks=0"]),
            board("eboard", 1, &eb_cfg, &["queue_digital_out oid=0 clock={query_slot} on_ticks=0"]),
        ],
    )
    .unwrap();
    let mcu = host.mcu("mcu").unwrap();
    let eboard = host.mcu("eboard").unwrap();
    // print time -> clock: (0, CLOCK_FREQ) on both (batch mode), serialqueue
    // clock estimate at 1e12 Hz
    assert_eq!(mcu.clocksync.print_time_to_clock(1.), 144000000);
    assert_eq!(eboard.clocksync.print_time_to_clock(2.5), 360000000);
    assert_eq!(mcu.serial.get_serialqueue().unwrap().get_clock_est().est_freq, 1e12);
    assert_eq!(mcu.estimated_print_time(12345.), 0.);
    // two command queues: the stepper's (req_clock order across queues)
    // and the default queue
    let sq = mcu.serial.get_serialqueue().unwrap();
    let mp = mcu.serial.get_msgparser();
    let stepq = CommandQueue::alloc();
    let enc = |s: &str| mp.create_command(s).unwrap();
    sq.send(&stepq, &enc("set_next_step_dir oid=1 dir=1"), 0, 144000000, 0);
    sq.send(&stepq, &enc("queue_step oid=1 interval=1000 count=10 add=0"), 0, 144000000, 0);
    sq.send(&stepq, &enc("queue_step oid=1 interval=900 count=20 add=-3"), 0, 144010000, 0);
    mcu.serial.send("queue_digital_out oid=0 clock=150000000 on_ticks=1", 0, 150000000).unwrap();
    eboard.serial.send("queue_digital_out oid=0 clock=288000000 on_ticks=1", 0, 0).unwrap();
    host.finish();

    let crc = |cmds: &[&str], n: u32| {
        let mut v = vec![format!("allocate_oids count={n}")];
        v.extend(cmds.iter().map(|s| s.to_string()));
        crc32(v.join("\n").as_bytes())
    };
    let got = decode(&dict("mainboard"), &std::fs::read(dir.join("out.serial")).unwrap());
    let want = vec![
        "allocate_oids count=2".to_string(),
        mcu_cfg[0].into(),
        // %u params decode as unsigned (as parsedump.py prints them)
        "config_stepper oid=1 step_pin=PB13 dir_pin=PB12 invert_step=4294967295 step_pulse_ticks=14".into(),
        format!("finalize_config crc={}", crc(&mcu_cfg, 2)),
        // {print_clock:0.200}: estimated_print_time 0 in batch mode
        "queue_digital_out oid=0 clock=28800000 on_ticks=0".into(),
        "set_next_step_dir oid=1 dir=1".into(),
        "queue_step oid=1 interval=1000 count=10 add=0".into(),
        "queue_step oid=1 interval=900 count=20 add=-3".into(),
        "queue_digital_out oid=0 clock=150000000 on_ticks=1".into(),
    ];
    assert_eq!(got, want);
    let got = decode(&dict("eboard"), &std::fs::read(dir.join("out.serial-eboard")).unwrap());
    let want = vec![
        "allocate_oids count=1".to_string(),
        eb_cfg[0].into(),
        format!("finalize_config crc={}", crc(&eb_cfg, 1)),
        // get_query_slot(0): int(0 + 1.5) s = 144000000 + 0 * 0.01 s
        "queue_digital_out oid=0 clock=144000000 on_ticks=0".into(),
        "queue_digital_out oid=0 clock=288000000 on_ticks=1".into(),
    ];
    assert_eq!(got, want);
    assert!(!dir.join("out.serial-ifs").exists());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn batch_preamble_equals_oracle() {
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/batch");
    let dump: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(data.join("config.json")).unwrap()).unwrap();
    let boards = boards_from_config_dump(&dump).unwrap();
    assert_eq!(boards.iter().map(|b| b.name.as_str()).collect::<Vec<_>>(), ["mcu", "ifs", "eboard"]);
    let dir = tmpdir("preamble");
    // BatchHost::start checks each finalize_config CRC against klippy's
    let host = BatchHost::start(start_args(&dir), boards).unwrap();
    host.finish();
    for (file, board) in [("out.serial", "mainboard"), ("out.serial-eboard", "eboard"), ("out.serial-ifs", "ifs")] {
        let ours = std::fs::read(dir.join(file)).unwrap();
        let theirs = std::fs::read(data.join(file)).unwrap();
        let want: Vec<String> =
            std::fs::read_to_string(data.join(format!("{board}.txt"))).unwrap().lines().map(String::from).collect();
        assert_eq!(decode(&dict(board), &ours), want, "{board}: decoded");
        assert_eq!(decode(&dict(board), &theirs), want, "{board}: oracle's own decode");
        assert_eq!(payload(&ours), payload(&theirs), "{board}: message bytes");
    }
    let _ = std::fs::remove_dir_all(&dir);
}
