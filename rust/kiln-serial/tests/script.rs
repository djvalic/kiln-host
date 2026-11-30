//! The scripted session (serialhdl.rs `set_script`, the live replay): the
//! connect from the dictionary file, every send to the hook (with the ack
//! to complete), board messages framed with the next sequence number and
//! delivered as `_bg_thread` does (fast reader first, then the handler or
//! the delivery queue), clocksync's estimate kept apart from the step
//! stream's serialqueue, the stream file written, no thread.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};

use kiln_proto::Value;
use kiln_serial::serialhdl::{DeliveryQueue, ScriptHook, ScriptMsg, ScriptSend, SerialReader};
use kiln_serial::serialqueue::{CommandQueue, FastReader};
use kiln_serial::wait::{NEVER, Signal, Wait};

fn dictionary() -> Vec<u8> {
    let d = concat!(env!("CARGO_MANIFEST_DIR"), "/../../data/mcu-dicts");
    let ver = std::fs::read_to_string(format!("{d}/FLASHED")).unwrap();
    std::fs::read(format!("{d}/{}/mainboard.dict", ver.trim())).unwrap()
}

/// A send as the hook saw it
#[derive(Debug, Clone, PartialEq)]
struct Sent {
    text: String,
    min: u64,
    req: u64,
    ack: bool,
    trdispatch: bool,
}

/// The script: the sends, the acks to complete and the board's answers
#[derive(Default)]
struct Board {
    sent: Vec<Sent>,
    acks: Vec<kiln_serial::serialhdl::ScriptAck>,
    /// answers given before the next ack: (message text, sent_time)
    answers: Vec<(String, f64)>,
}

fn text(sr: &SerialReader, cmd: &[u8]) -> String {
    let mp = sr.get_msgparser();
    let (m, _) = mp.parse_at(cmd, 0).unwrap();
    mp.format(&m).unwrap()
}

fn hook(board: Arc<Mutex<Board>>) -> ScriptHook {
    Arc::new(move |sr: &SerialReader, s: ScriptSend<'_>| {
        let mut b = board.lock().unwrap();
        b.sent.push(Sent { text: text(sr, s.cmd), min: s.minclock, req: s.reqclock, ack: s.ack.is_some(), trdispatch: s.trdispatch });
        if let Some(a) = s.ack {
            b.acks.push(a);
        }
    })
}

/// A response's payload from its text (msgproto's encode of a response)
fn payload(sr: &SerialReader, name: &str, fields: &[(&str, Value)]) -> Vec<u8> {
    sr.get_msgparser().format_by_name(name).unwrap().encode_by_name(fields).unwrap()
}

/// The caller's waits: the board answers, then the ack comes (as the
/// replay delivers them: board messages before acks of the same time)
struct ScriptWait {
    sr: Arc<SerialReader>,
    board: Arc<Mutex<Board>>,
    now: f64,
}

impl Wait for ScriptWait {
    fn monotonic(&mut self) -> f64 {
        self.now
    }
    fn pause(&mut self, waketime: f64) -> f64 {
        self.now = self.now.max(waketime);
        self.now
    }
    fn wait<T: Clone + Send + 'static>(&mut self, sig: &Arc<Signal<T>>, _waketime: f64) -> Option<T> {
        let (answers, ack) = {
            let mut b = self.board.lock().unwrap();
            (std::mem::take(&mut b.answers), b.acks.pop())
        };
        self.now += 0.002;
        for (name, sent) in answers {
            let p = match name.as_str() {
                "uptime" => payload(&self.sr, "uptime", &[("high", Value::Int(0)), ("clock", Value::Int(900145439))]),
                _ => payload(&self.sr, "clock", &[("clock", Value::Int(907633439))]),
            };
            let m = self.sr.script_parse(&p, sent, self.now).unwrap();
            self.sr.script_deliver(m);
        }
        if let Some(a) = ack {
            a.complete(self.now - 0.002, self.now);
        }
        sig.result()
    }
}

fn scripted(name: &str) -> (Arc<SerialReader>, Arc<Mutex<Board>>, std::path::PathBuf) {
    let sr = SerialReader::new(name);
    let board = Arc::new(Mutex::new(Board::default()));
    let path = std::env::temp_dir().join(format!("kiln-script-{}-{name}", std::process::id()));
    let f = std::fs::File::create(&path).unwrap();
    sr.set_script(dictionary(), f, hook(board.clone()));
    (sr, board, path)
}

#[test]
fn connect_send_ack_and_response() {
    let (sr, board, path) = scripted("t1");
    assert!(sr.is_scripted());
    let mut w = ScriptWait { sr: sr.clone(), board: board.clone(), now: 1000. };
    // connect_uart: no port, the dictionary from the file
    sr.connect_uart_w(&mut w, "/dev/ttyS2", 230400, true).unwrap();
    assert!(sr.get_serialqueue().is_some());
    assert!(sr.get_msgparser().lookup_command("get_uptime").is_ok());
    // send_with_response: the send with its ack, the answer before the
    // ack, from the handler SerialRetryCommand registered
    board.lock().unwrap().answers.push(("uptime".into(), 1000.));
    let p = sr.send_with_response_w(&mut w, "get_uptime", "uptime").unwrap();
    assert_eq!((p.int("clock"), p.sent_time, p.receive_time), (Some(900145439), 1000., 1000.002));
    // a plain send: no ack
    sr.send("get_clock", 0, 0).unwrap();
    let sent = board.lock().unwrap().sent.clone();
    let s = |t: &str, ack| Sent { text: t.into(), min: 0, req: 0, ack, trdispatch: false };
    assert_eq!(sent, vec![s("get_uptime", true), s("get_clock", false)]);
    // a raw_send_wait_ack whose ack is aborted: "No communication"
    let cq = CommandQueue::alloc();
    let cmd = sr.get_msgparser().create_command("get_clock").unwrap();
    sr.abort_wait_acks();
    let e = sr.raw_send_wait_ack_w(&mut w, &cmd, 0, 0, &cq).unwrap_err();
    assert_eq!(e.0, "mcu 't1': No communication with MCU");
    // scripted sessions report no serial stats or dumps (live_replay.py)
    assert_eq!((sr.stats(), sr.dump_debug()), (String::new(), String::new()));
    sr.disconnect();
    let _ = std::fs::remove_file(path);
}

#[test]
fn clock_estimate_kept_apart() {
    let (sr, board, path) = scripted("t2");
    let mut w = ScriptWait { sr: sr.clone(), board, now: 1000. };
    sr.connect_pipe_w(&mut w, "/tmp/none").unwrap();
    let sq = sr.get_serialqueue().unwrap();
    // the step stream's serialqueue: batch mode's 1e12 Hz from connect
    assert_eq!(sq.get_clock_est().est_freq, 1000000000000.);
    assert_eq!(sr.script_clock_est().unwrap().est_freq, 0.);
    sr.set_clock_est(144000000., 1000.5, 123456);
    let ce = sr.script_clock_est().unwrap();
    assert_eq!((ce.est_freq, ce.conv_time, ce.conv_clock), (144000000., 1000.5, 123456));
    assert_eq!(sr.fast_clock_est(), ce);
    assert_eq!(sq.get_clock_est().est_freq, 1000000000000.);
    sr.disconnect();
    let _ = std::fs::remove_file(path);
}

#[test]
fn fast_reader_then_handler_then_delivery() {
    let (sr, board, path) = scripted("t3");
    let mut w = ScriptWait { sr: sr.clone(), board: board.clone(), now: 1000. };
    sr.connect_uart_w(&mut w, "/dev/ttyS2", 230400, true).unwrap();
    let mp = sr.get_msgparser();
    let order = Arc::new(Mutex::new(Vec::<String>::new()));
    // trdispatch's fast reader on trsync_state: sees the framed block
    // first and sends from the board's thread
    let tag = mp.lookup_msgid("trsync_state oid=%c can_trigger=%c trigger_reason=%c clock=%u").unwrap();
    let mut prefix = Vec::new();
    kiln_proto::vlq::encode(&mut prefix, tag);
    prefix.push(3);
    let (o2, sr2) = (order.clone(), Arc::downgrade(&sr));
    let fr = Arc::new(FastReader {
        prefix,
        func: Box::new(move |eventtime, block| {
            o2.lock().unwrap().push(format!("fast {eventtime} seq {}", block[1] & 0xf));
            let s = sr2.upgrade().unwrap();
            let cmd = s.get_msgparser().create_command("get_clock").unwrap();
            s.fast_send(&CommandQueue::alloc(), &cmd, 5, 6);
        }),
    });
    sr.add_fastreader(fr.clone());
    let o3 = order.clone();
    sr.register_response(
        Some(Arc::new(move |p: &kiln_serial::serialhdl::Params| {
            o3.lock().unwrap().push(format!("handler {} {}", p.name(), p.int("clock").unwrap()))
        })),
        "trsync_state",
        Some(3),
    );
    let msg = |oid: i64, clock: i64| {
        let p = payload(
            &sr,
            "trsync_state",
            &[("oid", Value::Int(oid)), ("can_trigger", Value::Int(1)), ("trigger_reason", Value::Int(0)), ("clock", Value::Int(clock))],
        );
        sr.script_parse(&p, 1000.1, 1000.2).unwrap()
    };
    // the first board message is sequence 1, then 2 (no session sent any)
    let m: ScriptMsg = msg(3, 77);
    assert_eq!(m.block[1] & 0xf, 1);
    sr.script_deliver(m);
    assert_eq!(*order.lock().unwrap(), vec!["fast 1000.2 seq 1", "handler trsync_state 77"]);
    let last = board.lock().unwrap().sent.last().cloned().unwrap();
    assert_eq!(last, Sent { text: "get_clock".into(), min: 5, req: 6, ack: false, trdispatch: true });
    // another oid: no fast reader (the prefix has the oid), the default
    // handler (logged)
    order.lock().unwrap().clear();
    sr.script_deliver(msg(4, 78));
    assert!(order.lock().unwrap().is_empty());
    // removed: the handler only
    sr.rm_fastreader(&fr);
    sr.script_deliver(msg(3, 79));
    assert_eq!(*order.lock().unwrap(), vec!["handler trsync_state 79"]);
    // a delivered response: into the queue with its hook, one wake
    let wakes = Arc::new(AtomicUsize::new(0));
    let w2 = wakes.clone();
    let q = DeliveryQueue::new(move || {
        w2.fetch_add(1, Ordering::SeqCst);
    });
    sr.set_delivery_queue(Some(q.clone()));
    sr.register_delivery("trsync_state", Some(5), Some(Arc::new(|p: &mut kiln_serial::serialhdl::Params| p.ext_clock = Some(42))));
    sr.script_deliver(msg(5, 80));
    let got = q.take();
    assert_eq!((got.len(), got[0].ext_clock, got[0].int("clock"), wakes.load(Ordering::SeqCst)), (1, Some(42), Some(80), 1));
    sr.disconnect();
    let _ = std::fs::remove_file(path);
}

#[test]
fn step_stream_written_to_the_file() {
    let (sr, board, path) = scripted("t4");
    let mut w = ScriptWait { sr: sr.clone(), board: board.clone(), now: 1000. };
    sr.connect_uart_w(&mut w, "/dev/ttyS2", 230400, true).unwrap();
    // what steppersync gives the serialqueue goes to the file, not the hook
    let sq = sr.get_serialqueue().unwrap();
    let cmd = sr.get_msgparser().create_command("queue_step oid=1 interval=1000 count=3 add=-2").unwrap();
    sq.send(&CommandQueue::alloc(), &cmd, 0, 5000, 0);
    sr.disconnect();
    assert!(sr.get_serialqueue().is_none());
    assert!(board.lock().unwrap().sent.is_empty());
    let data = std::fs::read(&path).unwrap();
    let mp = sr.get_msgparser();
    let dump = mp.dump(&data).unwrap();
    assert_eq!(dump[1..], ["queue_step oid=1 interval=1000 count=3 add=-2".to_string()]);
    let _ = std::fs::remove_file(path);
}

#[test]
fn a_second_connect_is_an_error() {
    let (sr, board, path) = scripted("t5");
    let mut w = ScriptWait { sr: sr.clone(), board, now: 1000. };
    sr.connect_uart_w(&mut w, "/dev/ttyS2", 230400, true).unwrap();
    sr.disconnect();
    let e = sr.connect_uart_w(&mut w, "/dev/ttyS2", 230400, true).unwrap_err();
    assert_eq!(e.0, "mcu 't5': scripted session: connected twice");
    let _ = std::fs::remove_file(path);
    let _ = NEVER;
}
