//! serialqueue.c behaviour, driven without threads or a port: a fake Io
//! (captured writes, fake clock) and the background thread's callbacks
//! called by hand. Expected values follow serialqueue.c's formulas.

use kiln_proto::frame::encode_msgblock;
use kiln_serial::serialqueue::*;
use std::sync::{Arc, Mutex};

struct FakeIo {
    now: f64,
    writes: Vec<Vec<u8>>,
    flushes: usize,
}

impl Io for FakeIo {
    fn write(&mut self, buf: &[u8]) {
        self.writes.push(buf.to_vec());
    }
    fn flush_output(&mut self) {
        self.flushes += 1;
    }
    fn monotonic(&mut self) -> f64 {
        self.now
    }
}

fn setup() -> (Shared, FakeIo, Timers) {
    (Shared::new(SQT_UART, -1), FakeIo { now: 0., writes: vec![], flushes: 0 }, Timers::default())
}

/// Split written bytes into blocks (a retransmit starts with a sync byte).
fn blocks(buf: &[u8]) -> Vec<Vec<u8>> {
    let mut out = vec![];
    let mut i = 0;
    while i < buf.len() {
        if buf[i] == 0x7e {
            i += 1;
            continue;
        }
        let n = buf[i] as usize;
        out.push(buf[i..i + n].to_vec());
        i += n;
    }
    out
}

fn payload(b: &[u8]) -> &[u8] {
    &b[2..b.len() - 3]
}

fn seq(b: &[u8]) -> u8 {
    b[1] & 0x0f
}

/// An MCU block: ack (no payload) or data, with sequence `rseq`.
fn mcu_block(rseq: u64, data: &[u8]) -> Vec<u8> {
    encode_msgblock(rseq, data)
}

fn msg(bytes: &[u8], min_clock: u64, req_clock: u64) -> QueueMessage {
    let mut qm = QueueMessage::fill(bytes);
    qm.min_clock = min_clock;
    qm.req_clock = req_clock;
    qm
}

#[test]
fn rto_math_rfc6298_as_serialqueue_c() {
    // first sample: srtt = 10 * delta (a high start), rttvar = delta / 2
    let (srtt, rttvar, rto) = rtt_update(0., 0., 0.001);
    assert_eq!((srtt, rttvar), (0.01, 0.0005));
    assert_eq!(rto, MIN_RTO); // 0.01 + 0.002 < 0.025
    // later samples: srtt += (delta - srtt) / 8, rttvar += (|srtt - delta| - rttvar) / 4
    let (srtt, rttvar, rto) = rtt_update(0.1, 0.01, 0.2);
    assert_eq!(srtt, (7.0 * 0.1 + 0.2) / 8.0);
    assert_eq!(rttvar, (3.0 * 0.01 + 0.1f64) / 4.0);
    assert_eq!(rto, srtt + 4.0 * rttvar);
    // 4 * rttvar is at least 1 ms
    let (srtt, _, rto) = rtt_update(0.05, 0., 0.05);
    assert_eq!(rto, srtt + 0.001);
    // clamped to MAX_RTO
    assert_eq!(rtt_update(0., 0., 1.0).2, MAX_RTO);
}

#[test]
fn rtt_sample_from_ack() {
    let (sh, mut io, mut t) = setup();
    sh.send_batch(&CommandQueue::alloc(), vec![msg(&[1, 2, 3], 0, 0)]);
    // clock unknown (est_freq 0): ready messages go out at once
    assert_eq!(sh.command_event(&mut io, &mut t, 1.0), PR_NOW);
    let b = blocks(&io.writes[0]);
    assert_eq!(b.len(), 1);
    assert_eq!(seq(&b[0]), 1);
    assert_eq!(payload(&b[0]), &[1, 2, 3]);
    // retransmit timer armed at idletime + rto
    assert_eq!(t.get_timer(SQPT_RETRANSMIT), 1.0 + MIN_RTO);
    // ack for seq 1 (MCU now expects 2) 2 ms later
    sh.handle_message(&mut io, &mut t, 1.002, &mcu_block(2, &[]));
    let m = sh.main.lock().unwrap();
    assert_eq!(m.receive_seq, 2);
    assert!((m.srtt - 0.002 * 10.).abs() < 1e-12);
    assert!((m.rttvar - 0.001).abs() < 1e-12);
    assert_eq!(m.rto, MIN_RTO);
    assert!(m.sent_queue.is_empty());
    assert_eq!(t.get_timer(SQPT_RETRANSMIT), PR_NEVER);
    assert_eq!(t.get_timer(SQPT_COMMAND), PR_NOW);
}

#[test]
fn retransmit_on_timeout_doubles_rto() {
    let (sh, mut io, mut t) = setup();
    sh.send_batch(&CommandQueue::alloc(), vec![msg(&[9; 4], 0, 0)]);
    sh.command_event(&mut io, &mut t, 0.);
    let block = blocks(&io.writes[0])[0].clone();
    t.update_timer(SQPT_COMMAND, PR_NEVER);
    t.next_timer = MIN_RTO;
    // nothing due yet
    sh.check_timers(&mut io, &mut t, 0.01, false);
    assert_eq!(io.writes.len(), 1);
    // due: retransmit everything pending, after a sync byte
    sh.check_timers(&mut io, &mut t, 0.03, false);
    assert_eq!(io.flushes, 1); // tcflush(TCOFLUSH) first (UART)
    let mut want = vec![0x7e];
    want.extend_from_slice(&block);
    assert_eq!(io.writes[1], want);
    let m = sh.main.lock().unwrap();
    assert_eq!(m.rto, 2. * MIN_RTO);
    assert_eq!(m.bytes_retransmit as usize, block.len() + 1);
    assert_eq!(m.retransmit_seq, 2);
    assert_eq!(m.ignore_nak_seq, 2);
    assert_eq!(t.get_timer(SQPT_RETRANSMIT), 0.03 + 2. * MIN_RTO);
    drop(m);
    // keeps doubling up to MAX_RTO
    for i in 0..10 {
        let w = t.get_timer(SQPT_RETRANSMIT);
        sh.check_timers(&mut io, &mut t, w + 0.0001 * i as f64, false);
    }
    assert_eq!(sh.main.lock().unwrap().rto, MAX_RTO);
}

#[test]
fn nak_fast_retransmit_keeps_rto() {
    let (sh, mut io, mut t) = setup();
    sh.send_batch(&CommandQueue::alloc(), vec![msg(&[5; 3], 0, 0)]);
    sh.command_event(&mut io, &mut t, 0.);
    // MCU still expects seq 1: the first ack is taken as an ack...
    sh.handle_message(&mut io, &mut t, 0.001, &mcu_block(1, &[]));
    assert_eq!(t.get_timer(SQPT_RETRANSMIT), MIN_RTO);
    // ...a duplicate one is a nak: retransmit now
    sh.handle_message(&mut io, &mut t, 0.002, &mcu_block(1, &[]));
    assert_eq!(t.get_timer(SQPT_RETRANSMIT), PR_NOW);
    sh.check_timers(&mut io, &mut t, 0.002, false);
    assert_eq!(io.writes.len(), 2);
    assert_eq!(io.writes[1][0], 0x7e);
    let m = sh.main.lock().unwrap();
    assert_eq!(m.rto, MIN_RTO); // a nak does not back off
    assert_eq!(m.ignore_nak_seq, 1); // = receive_seq
    drop(m);
    // a third ack for the same seq is ignored (ignore_nak_seq)
    sh.handle_message(&mut io, &mut t, 0.003, &mcu_block(1, &[]));
    assert_ne!(t.get_timer(SQPT_RETRANSMIT), PR_NOW);
}

#[test]
fn ack_for_unsent_seq_resyncs_send_seq() {
    // connection init: klippy's first identify goes out with seq 1, a fresh
    // MCU naks with its own seq (0): send_seq jumps to 16, so the retry
    // goes out with seq 0 (the reference session's "seq=0 identify")
    let (sh, mut io, mut t) = setup();
    sh.handle_message(&mut io, &mut t, 0.0, &mcu_block(0, &[]));
    let m = sh.main.lock().unwrap();
    assert_eq!((m.send_seq, m.receive_seq), (16, 16));
    drop(m);
    sh.send_batch(&CommandQueue::alloc(), vec![msg(&[1], 0, 0)]);
    sh.command_event(&mut io, &mut t, 0.1);
    assert_eq!(seq(&blocks(&io.writes[0])[0]), 0);
}

#[test]
fn out_of_window_seq_is_invalid() {
    let (sh, mut io, mut t) = setup();
    sh.handle_message(&mut io, &mut t, 0.0, &mcu_block(3, &[]));
    // now receive_seq = send_seq = 3; an ack for seq 5 was never sent
    let blk = mcu_block(5, &[]);
    sh.handle_message(&mut io, &mut t, 0.0, &blk);
    let m = sh.main.lock().unwrap();
    assert_eq!(m.receive_seq, 3);
    assert_eq!(m.bytes_invalid as usize, blk.len());
}

/// Clock tests run at T0 + x s (an eventtime of exactly 0. would read as
/// PR_NOW, which real time never is), MCU clock 0 at T0.
const T0: f64 = 100.;

fn with_clock(sh: &Shared, freq: f64) {
    sh.main.lock().unwrap().ce.fill(freq, T0, 0);
}

#[test]
fn lowest_req_clock_goes_first_across_queues() {
    let (sh, mut io, mut t) = setup();
    with_clock(&sh, 1e6);
    let (a, b) = (CommandQueue::alloc(), CommandQueue::alloc());
    sh.send_batch(&a, vec![msg(&[0xa1], 0, 5000), msg(&[0xa2], 0, 9000)]);
    sh.send_batch(&b, vec![msg(&[0xb1], 0, 1000), msg(&[0xb2], 0, 7000)]);
    sh.command_event(&mut io, &mut t, T0 + 0.);
    let b0 = blocks(&io.writes[0]);
    assert_eq!(b0.len(), 1);
    // one block, interleaved by req_clock, each queue in its own order
    assert_eq!(payload(&b0[0]), &[0xb1, 0xa1, 0xb2, 0xa2]);
}

#[test]
fn equal_req_clock_first_ready_queue_wins() {
    let (sh, mut io, mut t) = setup();
    with_clock(&sh, 1e6);
    let (a, b) = (CommandQueue::alloc(), CommandQueue::alloc());
    sh.send_batch(&b, vec![msg(&[0xb1], 0, 1000)]);
    sh.send_batch(&a, vec![msg(&[0xa1], 0, 1000)]);
    sh.command_event(&mut io, &mut t, T0 + 0.);
    assert_eq!(payload(&blocks(&io.writes[0])[0]), &[0xb1, 0xa1]);
}

#[test]
fn req_clock_far_ahead_waits_until_min_reqtime_delta() {
    let (sh, mut io, mut t) = setup();
    with_clock(&sh, 1e6);
    sh.send_batch(&CommandQueue::alloc(), vec![msg(&[1], 0, 1_000_000)]);
    // sent MIN_REQTIME_DELTA (0.1 s) before req_clock: wake at 0.9 s
    let w = sh.command_event(&mut io, &mut t, T0 + 0.);
    assert!(io.writes.is_empty());
    assert!((w - T0 - 0.9).abs() < 1e-9, "{w}");
    assert_eq!(sh.command_event(&mut io, &mut t, T0 + 0.9), PR_NOW);
    assert_eq!(io.writes.len(), 1);
}

#[test]
fn min_clock_holds_message_in_upcoming() {
    let (sh, mut io, mut t) = setup();
    with_clock(&sh, 1e6);
    let cq = CommandQueue::alloc();
    sh.send_batch(&cq, vec![msg(&[7], 500_000, 600_000)]);
    assert_eq!(sh.tr.lock().unwrap().min_release_clock, 500_000);
    let w = sh.command_event(&mut io, &mut t, T0 + 0.);
    assert!(io.writes.is_empty());
    assert!((w - T0 - 0.5).abs() < 1e-9, "{w}");
    let tr = sh.tr.lock().unwrap();
    assert_eq!(tr.upcoming_bytes, 1);
    assert_eq!(tr.need_kick_clock, 500_000);
    drop(tr);
    assert_eq!(sh.main.lock().unwrap().ready_bytes, 0);
    // at min_clock it moves to the ready queue and, req_clock being
    // within 0.1 s, out
    assert_eq!(sh.command_event(&mut io, &mut t, T0 + 0.5), PR_NOW);
    assert_eq!(payload(&blocks(&io.writes[0])[0]), &[7]);
    assert_eq!(sh.tr.lock().unwrap().upcoming_bytes, 0);
}

#[test]
fn far_req_clock_caps_min_clock_31_bit() {
    // serialqueue_send_batch: min_clock is raised to req_clock - 3<<29
    let (sh, _io, _t) = setup();
    let cq = CommandQueue::alloc();
    sh.send_batch(&cq, vec![msg(&[1], 0, 4u64 << 29)]);
    assert_eq!(sh.tr.lock().unwrap().min_release_clock, 1u64 << 29);
}

#[test]
fn background_priority_yields_to_timed_messages() {
    let (sh, mut io, mut t) = setup();
    with_clock(&sh, 1e6);
    let (a, b) = (CommandQueue::alloc(), CommandQueue::alloc());
    // background messages count from idle_time (the end of the last
    // write; a link that has been writing)
    sh.main.lock().unwrap().idle_time = T0;
    sh.send_batch(&a, vec![msg(&[0xbb], 0, BACKGROUND_PRIORITY_CLOCK)]);
    // alone: treated as due MIN_REQTIME_DELTA + MIN_BACKGROUND_DELTA after
    // idle: wake 5 ms later
    let w = sh.command_event(&mut io, &mut t, T0 + 0.);
    assert!(io.writes.is_empty());
    assert!((w - T0 - 0.005).abs() < 1e-9, "{w}");
    // a timed message due now goes first, the background one rides along
    sh.send_batch(&b, vec![msg(&[0x11], 0, 50_000)]);
    sh.command_event(&mut io, &mut t, T0 + 0.001);
    assert_eq!(payload(&blocks(&io.writes[0])[0]), &[0x11, 0xbb]);
}

#[test]
fn full_block_goes_at_once() {
    // ready_bytes >= MESSAGE_PAYLOAD_MAX: send now, whatever req_clock
    let (sh, mut io, mut t) = setup();
    with_clock(&sh, 1e6);
    let cq = CommandQueue::alloc();
    let v: Vec<QueueMessage> = (0..6).map(|i| msg(&[i; 10], 0, 10_000_000)).collect();
    sh.send_batch(&cq, v);
    sh.command_event(&mut io, &mut t, T0 + 0.);
    let b = blocks(&io.writes[0]);
    assert_eq!(b.len(), 1);
    assert_eq!(payload(&b[0]).len(), 50); // 5 of 10 bytes fit (max 59)
    assert_eq!(sh.main.lock().unwrap().ready_bytes, 10);
}

#[test]
fn max_pending_blocks_then_ack() {
    let (sh, mut io, mut t) = setup();
    let cq = CommandQueue::alloc();
    let v: Vec<QueueMessage> = (0..14).map(|i| msg(&[i; 50], 0, 0)).collect();
    sh.send_batch(&cq, v);
    let w = sh.command_event(&mut io, &mut t, 0.);
    // one write of 12 blocks; then wait for an ack
    assert_eq!(blocks(&io.writes[0]).len(), MAX_PENDING_BLOCKS as usize);
    assert_eq!(w, PR_NOW);
    assert_eq!(sh.command_event(&mut io, &mut t, 0.001), 0.001 + 0.250);
    // ack all 12 (MCU expects 13)
    sh.handle_message(&mut io, &mut t, 0.002, &mcu_block(13, &[]));
    sh.command_event(&mut io, &mut t, 0.002);
    assert_eq!(blocks(&io.writes[1]).len(), 2);
}

#[test]
fn receive_window_limits_bytes_in_flight() {
    let (sh, mut io, mut t) = setup();
    sh.main.lock().unwrap().receive_window = 100;
    let cq = CommandQueue::alloc();
    let v: Vec<QueueMessage> = (0..3).map(|i| msg(&[i; 50], 0, 0)).collect();
    sh.send_batch(&cq, v);
    sh.command_event(&mut io, &mut t, 0.);
    // 55 bytes in flight + MESSAGE_MAX > 100: one block until acked
    assert_eq!(blocks(&io.writes[0]).len(), 1);
    sh.handle_message(&mut io, &mut t, 0.001, &mcu_block(2, &[]));
    sh.command_event(&mut io, &mut t, 0.001);
    assert_eq!(blocks(&io.writes[1]).len(), 1);
}

#[test]
fn notify_after_the_ack_not_the_response() {
    let (sh, mut io, mut t) = setup();
    let mut qm = msg(&[0x42], 0, 0);
    qm.notify_id = 7;
    sh.send_batch(&CommandQueue::alloc(), vec![qm]);
    sh.command_event(&mut io, &mut t, 1.0);
    assert_eq!(sh.main.lock().unwrap().notify_queue.len(), 1);
    // the response (data block seq 2) comes first: queued, no notify yet
    io.now = 1.0015;
    sh.handle_message(&mut io, &mut t, 1.001, &mcu_block(2, &[0x55, 0x01]));
    {
        let r = sh.receiver.lock().unwrap();
        assert_eq!(r.queue.len(), 1);
        assert_eq!(r.queue[0].notify_id, 0);
        assert_eq!(r.queue[0].sent_time, 1.0); // the block it answers
        assert_eq!(r.queue[0].receive_time, 1.0015);
    }
    // then the ack: notification with the block's times
    sh.handle_message(&mut io, &mut t, 1.002, &mcu_block(2, &[]));
    let r = sh.receiver.lock().unwrap();
    assert_eq!(r.queue.len(), 2);
    assert_eq!((r.queue[1].notify_id, r.queue[1].len), (7, 0));
    assert_eq!(r.queue[1].sent_time, 1.0);
    assert_eq!(r.queue[1].receive_time, 1.002);
}

#[test]
fn retransmitted_answer_has_no_sent_time() {
    // a response to a retransmitted block: sent_time 0 (clocksync then
    // skips the sample)
    let (sh, mut io, mut t) = setup();
    sh.send_batch(&CommandQueue::alloc(), vec![msg(&[1], 0, 0)]);
    sh.command_event(&mut io, &mut t, 0.);
    sh.check_timers(&mut io, &mut t, 0.03, false); // timeout retransmit
    sh.handle_message(&mut io, &mut t, 0.031, &mcu_block(2, &[0x10]));
    assert_eq!(sh.receiver.lock().unwrap().queue[0].sent_time, 0.);
}

#[test]
fn bad_bytes_counted_as_msgblock_check() {
    let (sh, mut io, mut t) = setup();
    let mut inp = Input::default();
    let mut data = vec![0x01, 0x02, 0x7e]; // garbage up to a sync byte
    data.extend(mcu_block(2, &[]));
    inp.buf[..data.len()].copy_from_slice(&data);
    inp.pos = data.len();
    sh.process_input(&mut io, &mut t, &mut inp, 0.);
    let m = sh.main.lock().unwrap();
    assert_eq!(m.bytes_invalid, 3);
    assert_eq!(m.bytes_read, 5);
    assert_eq!(inp.pos, 0);
}

#[test]
fn fast_reader_runs_on_matching_prefix() {
    let (sh, mut io, mut t) = setup();
    let seen = Arc::new(Mutex::new(vec![]));
    let s2 = seen.clone();
    sh.main.lock().unwrap().fast_readers.push(Arc::new(FastReader {
        prefix: vec![0x33],
        func: Box::new(move |_, b| s2.lock().unwrap().push(b.to_vec())),
    }));
    sh.handle_message(&mut io, &mut t, 0., &mcu_block(1, &[0x34, 1]));
    sh.handle_message(&mut io, &mut t, 0., &mcu_block(1, &[0x33, 2]));
    assert_eq!(seen.lock().unwrap().len(), 1);
    assert_eq!(payload(&seen.lock().unwrap()[0]), &[0x33, 2]);
}

#[test]
fn clock_estimate_conversions() {
    let mut ce = ClockEstimate::default();
    ce.fill(50e6, 10., 1000);
    assert_eq!(ce.clock_from_time(11.), 50_001_000);
    assert_eq!(ce.clock_to_time(50_001_000), 11.);
    // (int64_t)(-49999999.5) truncates toward zero, then wraps as uint64
    assert_eq!(ce.clock_from_time(9.), (1000i64 - 49_999_999) as u64);
    assert_eq!(clock_from_clock32(0x1_0000_0010, 0x20), 0x1_0000_0020);
    assert_eq!(clock_from_clock32(0x1_0000_0010, 0xffff_fff0), 0xffff_fff0);
}

#[test]
fn stats_text_as_serialqueue_get_stats() {
    let s = Stats { bytes_write: 1, bytes_read: 2, bytes_retransmit: 3, bytes_invalid: 4, send_seq: 5,
        receive_seq: 6, retransmit_seq: 7, srtt: 0.0015, rttvar: 0.0004, rto: 0.025, ready_bytes: 8,
        upcoming_bytes: 9 };
    assert_eq!(s.text(), "bytes_write=1 bytes_read=2 bytes_retransmit=3 bytes_invalid=4 send_seq=5 \
        receive_seq=6 retransmit_seq=7 srtt=0.002 rttvar=0.000 rto=0.025 ready_bytes=8 upcoming_bytes=9");
}
