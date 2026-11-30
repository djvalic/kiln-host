//! Port of klippy/chelper/serialqueue.c (and the parts of pollreactor.c and
//! msgblock.c it uses): the low-level link to one MCU.
//!
//! A background thread (`background_thread`, a port of `pollreactor_run`
//! with the two fds and two timers serialqueue.c registers) reads and
//! frames incoming blocks, acks/naks, retransmits with an RFC 6298 RTO, and
//! builds outgoing blocks from the command queues, releasing each message
//! when its `min_clock` is near and ordering by `req_clock`.
//!
//! Function names and the order of operations follow the C file; each
//! function says which C function it ports. The C linked lists become
//! `VecDeque`s and `Vec`s of command-queue ids (list order kept, as the
//! scan order decides ties). The C locks are kept as three mutexes with the
//! same lock order: `main` (sq->lock), then `tr` (transmit_requests.lock);
//! `receiver` (receiver.lock) on its own.
//!
//! Not ported: CAN (SQT_CAN), only UART/pipe ('u') and debug file ('f').

use std::collections::VecDeque;
use std::os::fd::RawFd;
use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::thread::JoinHandle;

use kiln_proto::frame::{Check, SyncChecker, crc16_ccitt};
use kiln_proto::{
    MESSAGE_DEST, MESSAGE_HEADER_SIZE, MESSAGE_MAX, MESSAGE_MIN, MESSAGE_PAYLOAD_MAX,
    MESSAGE_POS_LEN, MESSAGE_POS_SEQ, MESSAGE_SEQ_MASK, MESSAGE_SYNC, MESSAGE_TRAILER_CRC,
    MESSAGE_TRAILER_SIZE, MESSAGE_TRAILER_SYNC,
};

use crate::{log, sys};

// serialqueue.h
pub const MAX_CLOCK: u64 = 0x7fffffffffffffff;
pub const BACKGROUND_PRIORITY_CLOCK: u64 = 0x7fffffff00000000;

// pollreactor.h
pub const PR_NOW: f64 = 0.;
pub const PR_NEVER: f64 = 9999999999999999.;

// serialqueue.c
pub const SQPT_RETRANSMIT: usize = 0;
pub const SQPT_COMMAND: usize = 1;

pub const SQT_UART: u8 = b'u';
pub const SQT_DEBUGFILE: u8 = b'f';

pub const MIN_RTO: f64 = 0.025;
pub const MAX_RTO: f64 = 5.000;
pub const MAX_PENDING_BLOCKS: u64 = 12;
pub const MIN_REQTIME_DELTA: f64 = 0.100;
pub const MIN_BACKGROUND_DELTA: f64 = 0.005;

const DEBUG_QUEUE_SENT: usize = 100;
const DEBUG_QUEUE_RECEIVE: usize = 100;

/// msgblock.h `struct queue_message`. C keeps min_clock/req_clock and
/// sent_time/receive_time in a union; here they are separate fields.
#[derive(Clone)]
pub struct QueueMessage {
    pub len: usize,
    pub msg: [u8; MESSAGE_MAX],
    pub min_clock: u64,
    pub req_clock: u64,
    pub sent_time: f64,
    pub receive_time: f64,
    pub notify_id: u64,
}

impl QueueMessage {
    /// msgblock.c `message_alloc`
    pub fn alloc() -> Self {
        QueueMessage {
            len: 0,
            msg: [0; MESSAGE_MAX],
            min_clock: 0,
            req_clock: 0,
            sent_time: 0.,
            receive_time: 0.,
            notify_id: 0,
        }
    }
    /// msgblock.c `message_fill`
    pub fn fill(data: &[u8]) -> Self {
        let mut qm = Self::alloc();
        qm.msg[..data.len()].copy_from_slice(data);
        qm.len = data.len();
        qm
    }
    pub fn bytes(&self) -> &[u8] {
        &self.msg[..self.len]
    }
}

/// serialqueue.h `struct pull_queue_message` (len -1: the link is closed)
#[derive(Clone, Debug)]
pub struct PullMessage {
    pub msg: Vec<u8>,
    pub len: i32,
    pub sent_time: f64,
    pub receive_time: f64,
    pub notify_id: u64,
}

/// msgblock.h `struct clock_estimate`
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ClockEstimate {
    pub conv_clock: u64,
    pub conv_time: f64,
    pub est_freq: f64,
}

impl ClockEstimate {
    /// msgblock.c `clock_to_time`
    pub fn clock_to_time(&self, clock: u64) -> f64 {
        self.conv_time + (clock.wrapping_sub(self.conv_clock) as i64) as f64 / self.est_freq
    }
    /// msgblock.c `clock_from_time`
    pub fn clock_from_time(&self, time: f64) -> u64 {
        (((time - self.conv_time) * self.est_freq + 0.5) as i64 as u64).wrapping_add(self.conv_clock)
    }
    /// msgblock.c `clock_fill`
    pub fn fill(&mut self, est_freq: f64, conv_time: f64, conv_clock: u64) {
        self.est_freq = est_freq;
        self.conv_time = conv_time;
        self.conv_clock = conv_clock;
    }
}

/// msgblock.c `clock_from_clock32`
pub fn clock_from_clock32(last_clock: u64, clock32: u32) -> u64 {
    let diff = (clock32.wrapping_sub(last_clock as u32)) as i32;
    last_clock.wrapping_add(diff as i64 as u64)
}

/// A command queue (`struct command_queue`). Messages on one queue go out
/// in order; queues are interleaved by req_clock.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct CommandQueue {
    id: usize,
}

static NEXT_CQ: AtomicUsize = AtomicUsize::new(1);

impl CommandQueue {
    /// `serialqueue_alloc_commandqueue`
    pub fn alloc() -> Self {
        CommandQueue { id: NEXT_CQ.fetch_add(1, Ordering::Relaxed) }
    }
    pub fn id(&self) -> usize {
        self.id
    }
}

/// The message queues of the command queues, indexed by command queue id
/// (small integers from `CommandQueue::alloc`), in place of the C
/// struct's per-queue lists: a Vec index, no hashing.
#[derive(Default)]
pub struct QueueMap(Vec<VecDeque<QueueMessage>>);

impl QueueMap {
    /// The queue of command queue `id` (made empty on first use).
    pub fn get(&mut self, id: usize) -> &mut VecDeque<QueueMessage> {
        if id >= self.0.len() {
            self.0.resize_with(id + 1, VecDeque::new);
        }
        &mut self.0[id]
    }
}

impl std::ops::Index<usize> for QueueMap {
    type Output = VecDeque<QueueMessage>;
    fn index(&self, id: usize) -> &VecDeque<QueueMessage> {
        &self.0[id]
    }
}

/// serialqueue.h `struct fastreader`: called from the background thread,
/// without the main lock, for blocks whose payload starts with `prefix`.
pub struct FastReader {
    pub prefix: Vec<u8>,
    pub func: Box<dyn Fn(f64, &[u8]) + Send + Sync>,
}

/// The fields of `struct serialqueue` under sq->lock.
pub struct Main {
    pub serial_fd_type: u8,
    pub receive_window: i32,
    pub bittime_adjust: f64,
    pub idle_time: f64,
    pub ce: ClockEstimate,
    pub last_receive_sent_time: f64,
    // Retransmit support
    pub send_seq: u64,
    pub receive_seq: u64,
    pub ignore_nak_seq: u64,
    pub last_ack_seq: u64,
    pub retransmit_seq: u64,
    pub rtt_sample_seq: u64,
    pub sent_queue: VecDeque<QueueMessage>,
    pub srtt: f64,
    pub rttvar: f64,
    pub rto: f64,
    // Pending transmission message queues
    pub ready_queues: Vec<usize>,
    pub ready_msgs: QueueMap,
    pub ready_bytes: i32,
    pub need_ack_bytes: i32,
    pub last_ack_bytes: i32,
    pub notify_queue: VecDeque<QueueMessage>,
    // Fastreader support
    pub fast_readers: Vec<Arc<FastReader>>,
    // Debugging
    pub old_sent: VecDeque<QueueMessage>,
    // Stats
    pub bytes_write: u32,
    pub bytes_read: u32,
    pub bytes_retransmit: u32,
    pub bytes_invalid: u32,
}

/// `struct transmit_requests` (under transmit_requests.lock)
pub struct TransmitRequests {
    pub upcoming_queues: Vec<usize>,
    pub upcoming_msgs: QueueMap,
    pub upcoming_bytes: i32,
    pub need_kick_clock: u64,
    pub min_release_clock: u64,
}

/// `struct receiver`
pub struct Receiver {
    pub waiting: bool,
    pub queue: VecDeque<QueueMessage>,
    pub old_receive: VecDeque<QueueMessage>,
}

/// The two pollreactor timers of a serialqueue (only the background
/// thread touches them).
#[derive(Debug, Clone)]
pub struct Timers {
    pub waketime: [f64; 2],
    pub next_timer: f64,
}

impl Default for Timers {
    fn default() -> Self {
        // pollreactor_alloc / pollreactor_add_timer
        Timers { waketime: [PR_NEVER; 2], next_timer: PR_NOW }
    }
}

impl Timers {
    /// pollreactor.c `pollreactor_update_timer`
    pub fn update_timer(&mut self, pos: usize, waketime: f64) {
        self.waketime[pos] = waketime;
        if waketime < self.next_timer {
            self.next_timer = waketime;
        }
    }
    /// pollreactor.c `pollreactor_get_timer`
    pub fn get_timer(&self, pos: usize) -> f64 {
        self.waketime[pos]
    }
}

/// The system side of the background thread, so the logic below can run
/// against a fake port and clock in tests.
pub trait Io {
    /// `do_write` (UART: write(); errors are logged, partial writes not
    /// retried, as in C)
    fn write(&mut self, buf: &[u8]);
    /// tcflush(TCOFLUSH) before a retransmit (UART only)
    fn flush_output(&mut self);
    /// get_monotonic()
    fn monotonic(&mut self) -> f64;
}

/// Everything shared between the background thread and the callers.
pub struct Shared {
    pub main: Mutex<Main>,
    pub tr: Mutex<TransmitRequests>,
    pub receiver: Mutex<Receiver>,
    pub receiver_cond: Condvar,
    /// with `main`: signalled after the background thread wrote blocks
    /// and when it exits (Rust only: `wait_written`)
    pub written_cond: Condvar,
    pub fast_reader_dispatch_lock: Mutex<()>,
    pub must_exit: AtomicBool,
    /// write end of the kick pipe (-1: none, as in tests)
    pub kick_fd: RawFd,
}

fn debug_queue_new(count: usize) -> VecDeque<QueueMessage> {
    // debug_queue_alloc: a ring of empty messages
    (0..count).map(|_| QueueMessage::alloc()).collect()
}

/// `_debug_queue_add` / `debug_queue_add`
fn debug_queue_add(root: &mut VecDeque<QueueMessage>, qm: QueueMessage) {
    root.push_back(qm);
    root.pop_front();
}

impl Shared {
    /// The state `serialqueue_alloc` sets up.
    pub fn new(serial_fd_type: u8, kick_fd: RawFd) -> Self {
        let (receive_seq, rto) = if serial_fd_type == SQT_DEBUGFILE {
            (u64::MAX, PR_NEVER) // receive_seq = -1
        } else {
            (1, MIN_RTO)
        };
        Shared {
            main: Mutex::new(Main {
                serial_fd_type,
                receive_window: 0,
                bittime_adjust: 0.,
                idle_time: 0.,
                ce: ClockEstimate::default(),
                last_receive_sent_time: 0.,
                send_seq: 1,
                receive_seq,
                ignore_nak_seq: 0,
                last_ack_seq: 0,
                retransmit_seq: 0,
                rtt_sample_seq: 0,
                sent_queue: VecDeque::new(),
                srtt: 0.,
                rttvar: 0.,
                rto,
                ready_queues: Vec::new(),
                ready_msgs: QueueMap::default(),
                ready_bytes: 0,
                need_ack_bytes: 0,
                last_ack_bytes: 0,
                notify_queue: VecDeque::new(),
                fast_readers: Vec::new(),
                old_sent: debug_queue_new(DEBUG_QUEUE_SENT),
                bytes_write: 0,
                bytes_read: 0,
                bytes_retransmit: 0,
                bytes_invalid: 0,
            }),
            tr: Mutex::new(TransmitRequests {
                upcoming_queues: Vec::new(),
                upcoming_msgs: QueueMap::default(),
                upcoming_bytes: 0,
                need_kick_clock: MAX_CLOCK,
                min_release_clock: MAX_CLOCK,
            }),
            receiver: Mutex::new(Receiver {
                waiting: false,
                queue: VecDeque::new(),
                old_receive: debug_queue_new(DEBUG_QUEUE_RECEIVE),
            }),
            receiver_cond: Condvar::new(),
            written_cond: Condvar::new(),
            fast_reader_dispatch_lock: Mutex::new(()),
            must_exit: AtomicBool::new(false),
            kick_fd,
        }
    }

    /// `receive_append_wake`
    fn receive_append_wake(&self, msgs: Vec<QueueMessage>) {
        let mut r = self.receiver.lock().unwrap();
        r.queue.extend(msgs);
        let dokick = r.waiting;
        if r.waiting {
            r.waiting = false;
        }
        drop(r);
        if dokick {
            self.receiver_cond.notify_all();
        }
    }

    /// `kick_bg_thread`
    fn kick_bg_thread(&self) {
        if self.kick_fd < 0 {
            return;
        }
        let ret = sys::write(self.kick_fd, b".");
        if ret < 0 {
            log::error(&format!("pipe write: {}", sys::errno_str(ret)));
        }
    }

    // ---- receive path (background thread) ----

    /// `handle_message`: a well formed block of `buf.len()` bytes.
    pub fn handle_message(&self, io: &mut dyn Io, t: &mut Timers, eventtime: f64, buf: &[u8]) {
        let len = buf.len();
        let mut m = self.main.lock().unwrap();

        // Calculate receive sequence number
        let rseq_delta =
            (buf[MESSAGE_POS_SEQ] as u64).wrapping_sub(m.receive_seq) & MESSAGE_SEQ_MASK as u64;
        let rseq = m.receive_seq.wrapping_add(rseq_delta);
        if rseq != m.receive_seq {
            // New sequence number
            if rseq > m.send_seq && m.receive_seq != 1 {
                // An ack for a message not sent?  Out of order message?
                m.bytes_invalid = m.bytes_invalid.wrapping_add(len as u32);
                return;
            }
            update_receive_seq(&mut m, t, eventtime, rseq);
        }
        m.bytes_read = m.bytes_read.wrapping_add(len as u32);

        // Check for pending messages on notify_queue
        let mut received = Vec::new();
        while let Some(qm) = m.notify_queue.front() {
            let wake_seq = rseq
                .wrapping_sub(1)
                .wrapping_sub(if len > MESSAGE_MIN { 1 } else { 0 });
            let notify_msg_sent_seq = qm.req_clock;
            if notify_msg_sent_seq > wake_seq {
                break;
            }
            let mut qm = m.notify_queue.pop_front().unwrap();
            qm.len = 0;
            qm.sent_time = m.last_receive_sent_time;
            qm.receive_time = eventtime;
            received.push(qm);
        }

        // Process message
        if len == MESSAGE_MIN {
            // Ack/nak message
            if m.last_ack_seq < rseq {
                m.last_ack_seq = rseq;
            } else if rseq > m.ignore_nak_seq && !m.sent_queue.is_empty() {
                // Duplicate Ack is a Nak - do fast retransmit
                t.update_timer(SQPT_RETRANSMIT, PR_NOW);
            }
        } else {
            // Data message - add to receive queue
            let mut qm = QueueMessage::fill(buf);
            qm.sent_time = if rseq > m.retransmit_seq { m.last_receive_sent_time } else { 0. };
            qm.receive_time = io.monotonic(); // must be time post read()
            qm.receive_time -= calculate_bittime(&m, len);
            received.push(qm);
        }

        if !received.is_empty() {
            self.receive_append_wake(received);
        }

        // Check fast readers
        let fr = m.fast_readers.iter().find(|fr| {
            len >= fr.prefix.len() + MESSAGE_MIN
                && buf[MESSAGE_HEADER_SIZE..MESSAGE_HEADER_SIZE + fr.prefix.len()] == fr.prefix[..]
        });
        if let Some(fr) = fr.cloned() {
            // Release main lock and invoke callback
            let _g = self.fast_reader_dispatch_lock.lock().unwrap();
            drop(m);
            (fr.func)(eventtime, buf);
        }
    }

    // ---- transmit path (background thread) ----

    /// `retransmit_event`: timer callback for a retransmit.
    pub fn retransmit_event(&self, io: &mut dyn Io, t: &mut Timers, eventtime: f64) -> f64 {
        let mut m = self.main.lock().unwrap();
        if m.serial_fd_type == SQT_UART {
            io.flush_output();
        }

        // Retransmit all pending messages
        let mut buf = Vec::with_capacity(MESSAGE_MAX * MAX_PENDING_BLOCKS as usize + 1);
        let mut first_buflen = 0;
        buf.push(MESSAGE_SYNC);
        for qm in &m.sent_queue {
            buf.extend_from_slice(qm.bytes());
            if first_buflen == 0 {
                first_buflen = qm.len + 1;
            }
        }
        io.write(&buf);
        m.bytes_retransmit = m.bytes_retransmit.wrapping_add(buf.len() as u32);

        // Update rto
        if t.get_timer(SQPT_RETRANSMIT) == PR_NOW {
            // Retransmit due to nak
            m.ignore_nak_seq = m.receive_seq;
            if m.receive_seq < m.retransmit_seq {
                // Second nak for this retransmit - don't allow third
                m.ignore_nak_seq = m.retransmit_seq;
            }
        } else {
            // Retransmit due to timeout
            m.rto *= 2.0;
            if m.rto > MAX_RTO {
                m.rto = MAX_RTO;
            }
            m.ignore_nak_seq = m.send_seq;
        }
        m.retransmit_seq = m.send_seq;
        m.rtt_sample_seq = 0;
        m.idle_time = eventtime + calculate_bittime(&m, buf.len());
        eventtime + m.rto + calculate_bittime(&m, first_buflen)
    }

    /// `command_event`: timer callback to send data to the serial port.
    pub fn command_event(&self, io: &mut dyn Io, t: &mut Timers, eventtime: f64) -> f64 {
        let mut m = self.main.lock().unwrap();
        let cap = MESSAGE_MAX * MAX_PENDING_BLOCKS as usize;
        let mut buf: Vec<u8> = Vec::with_capacity(cap);
        let mut waketime;
        loop {
            waketime = check_send_command(&mut m, &self.tr, buf.len(), eventtime);
            if waketime != PR_NOW {
                break;
            }
            build_and_send_command(&mut m, t, &mut buf, eventtime);
            if buf.len() + MESSAGE_MAX > cap {
                break;
            }
        }
        if !buf.is_empty() {
            // Write message blocks
            io.write(&buf);
            m.bytes_write = m.bytes_write.wrapping_add(buf.len() as u32);
            let idletime = if eventtime > m.idle_time { eventtime } else { m.idle_time };
            m.idle_time = idletime + calculate_bittime(&m, buf.len());
            waketime = PR_NOW;
            drop(m);
            // wait_written's waiters (none in klippy's C)
            self.written_cond.notify_all();
        }
        waketime
    }

    /// pollreactor.c `pollreactor_check_timers` for this queue's two timers
    /// (callbacks in index order: retransmit, command). Returns the poll
    /// timeout in ms.
    pub fn check_timers(&self, io: &mut dyn Io, t: &mut Timers, eventtime: f64, mut busy: bool) -> i32 {
        if eventtime >= t.next_timer {
            // Find and run pending timers
            t.next_timer = PR_NEVER;
            for i in 0..2 {
                let mut wt = t.waketime[i];
                if eventtime >= wt {
                    busy = true;
                    wt = if i == SQPT_RETRANSMIT {
                        self.retransmit_event(io, t, eventtime)
                    } else {
                        self.command_event(io, t, eventtime)
                    };
                    t.waketime[i] = wt;
                }
                if wt < t.next_timer {
                    t.next_timer = wt;
                }
            }
        }
        if busy {
            return 0;
        }
        // Calculate sleep duration
        let timeout = ((t.next_timer - eventtime) * 1000.).ceil();
        if timeout < 1. { 1 } else if timeout > 1000. { 1000 } else { timeout as i32 }
    }

    // ---- caller side ----

    /// `serialqueue_send_batch`
    pub fn send_batch(&self, cq: &CommandQueue, mut msgs: Vec<QueueMessage>) {
        // Make sure min_clock is set in list and calculate total bytes
        let mut len = 0i32;
        for qm in msgs.iter_mut() {
            if qm.min_clock.wrapping_add(3u64 << 29) < qm.req_clock
                && qm.req_clock != BACKGROUND_PRIORITY_CLOCK
            {
                // Avoid mcu clock comparison 31-bit overflow issues
                qm.min_clock = qm.req_clock.wrapping_sub(3u64 << 29);
            }
            len += qm.len as i32;
        }
        if len == 0 {
            return;
        }
        let min_clock = msgs[0].min_clock;

        // Add list to cq->upcoming_queue
        let mut mustwake = false;
        let mut tr = self.tr.lock().unwrap();
        let q = tr.upcoming_msgs.get(cq.id);
        if q.is_empty() {
            tr.upcoming_queues.push(cq.id);
            if min_clock < tr.min_release_clock {
                tr.min_release_clock = min_clock;
            }
            if min_clock < tr.need_kick_clock {
                tr.need_kick_clock = 0;
                mustwake = true;
            }
        }
        tr.upcoming_msgs.get(cq.id).extend(msgs);
        tr.upcoming_bytes += len;
        drop(tr);

        // Wake the background thread if necessary
        if mustwake {
            self.kick_bg_thread();
        }
    }
}

/// `calculate_bittime` (UART: bittime_adjust per byte)
pub fn calculate_bittime(m: &Main, bytes: usize) -> f64 {
    m.bittime_adjust * bytes as f64
}

/// The RFC 6298 update of `update_receive_seq` on its own: new (srtt,
/// rttvar, rto) after an RTT sample `delta`.
pub fn rtt_update(srtt: f64, rttvar: f64, delta: f64) -> (f64, f64, f64) {
    let (srtt, rttvar) = if srtt == 0. {
        (delta * 10.0, delta / 2.0) // use a higher start default
    } else {
        ((7.0 * srtt + delta) / 8.0, (3.0 * rttvar + (srtt - delta).abs()) / 4.0)
    };
    let mut rttvar4 = rttvar * 4.0;
    if rttvar4 < 0.001 {
        rttvar4 = 0.001;
    }
    let mut rto = srtt + rttvar4;
    if rto < MIN_RTO {
        rto = MIN_RTO;
    } else if rto > MAX_RTO {
        rto = MAX_RTO;
    }
    (srtt, rttvar, rto)
}

/// `update_receive_seq`: the receive sequence increased.
pub fn update_receive_seq(m: &mut Main, t: &mut Timers, eventtime: f64, rseq: u64) {
    // Remove from sent queue
    let mut sent_seq = m.receive_seq;
    loop {
        let Some(sent) = m.sent_queue.pop_front() else {
            // Got an ack for a message not sent; must be connection init
            m.send_seq = rseq;
            m.last_receive_sent_time = 0.;
            break;
        };
        m.need_ack_bytes -= sent.len as i32;
        let (receive_time, slen) = (sent.receive_time, sent.len);
        debug_queue_add(&mut m.old_sent, sent);
        sent_seq = sent_seq.wrapping_add(1);
        if rseq == sent_seq {
            // Found sent message corresponding with the received sequence
            m.last_receive_sent_time = receive_time;
            m.last_ack_bytes = slen as i32;
            break;
        }
    }
    m.receive_seq = rseq;
    t.update_timer(SQPT_COMMAND, PR_NOW);

    // Update retransmit info
    if m.rtt_sample_seq != 0 && rseq > m.rtt_sample_seq && m.last_receive_sent_time != 0. {
        // RFC6298 rtt calculations
        let delta = eventtime - m.last_receive_sent_time;
        let (srtt, rttvar, rto) = rtt_update(m.srtt, m.rttvar, delta);
        m.srtt = srtt;
        m.rttvar = rttvar;
        m.rto = rto;
        m.rtt_sample_seq = 0;
    }
    match m.sent_queue.front() {
        None => t.update_timer(SQPT_RETRANSMIT, PR_NEVER),
        Some(sent) => {
            let nr = eventtime + m.rto + calculate_bittime(m, sent.len);
            t.update_timer(SQPT_RETRANSMIT, nr);
        }
    }
}

/// `build_and_send_command`: one block from the ready queues, appended to
/// `buf` (`pending` = buf.len() before). Returns the block length.
pub fn build_and_send_command(m: &mut Main, t: &mut Timers, buf: &mut Vec<u8>, eventtime: f64) -> usize {
    let pending = buf.len();
    let mut out = [0u8; MESSAGE_MAX];
    let mut len = MESSAGE_HEADER_SIZE;
    while m.ready_bytes != 0 {
        // Find highest priority message (message with lowest req_clock)
        let mut min_clock = MAX_CLOCK;
        let mut cq = None;
        for &q in &m.ready_queues {
            let first = m.ready_msgs[q].front().unwrap();
            if first.req_clock < min_clock {
                min_clock = first.req_clock;
                cq = Some(q);
            }
        }
        // (C dereferences the first queue's message when every req_clock
        // is MAX_CLOCK or more; it never is in practice)
        let cq = cq.unwrap_or(m.ready_queues[0]);
        let qlen = m.ready_msgs[cq].front().unwrap().len;
        // Append message to outgoing command
        if len + qlen > MESSAGE_MAX - MESSAGE_TRAILER_SIZE {
            break;
        }
        let q = m.ready_msgs.get(cq);
        let mut qm = q.pop_front().unwrap();
        if q.is_empty() {
            m.ready_queues.retain(|&x| x != cq);
        }
        out[len..len + qm.len].copy_from_slice(qm.bytes());
        len += qm.len;
        m.ready_bytes -= qm.len as i32;
        if qm.notify_id != 0 {
            // Message requires notification - add to notify list
            qm.req_clock = m.send_seq;
            m.notify_queue.push_back(qm);
        }
    }

    // Fill header / trailer
    len += MESSAGE_TRAILER_SIZE;
    out[MESSAGE_POS_LEN] = len as u8;
    out[MESSAGE_POS_SEQ] = MESSAGE_DEST | (m.send_seq as u8 & MESSAGE_SEQ_MASK);
    let crc = crc16_ccitt(&out[..len - MESSAGE_TRAILER_SIZE]);
    out[len - MESSAGE_TRAILER_CRC] = (crc >> 8) as u8;
    out[len - MESSAGE_TRAILER_CRC + 1] = (crc & 0xff) as u8;
    out[len - MESSAGE_TRAILER_SYNC] = MESSAGE_SYNC;
    buf.extend_from_slice(&out[..len]);

    // Store message block
    let mut idletime = if eventtime > m.idle_time { eventtime } else { m.idle_time };
    idletime += calculate_bittime(m, pending + len);
    let mut sent = QueueMessage::fill(&out[..len]);
    sent.sent_time = eventtime;
    sent.receive_time = idletime;
    if m.sent_queue.is_empty() {
        t.update_timer(SQPT_RETRANSMIT, idletime + m.rto);
    }
    if m.rtt_sample_seq == 0 {
        m.rtt_sample_seq = m.send_seq;
    }
    m.send_seq = m.send_seq.wrapping_add(1);
    m.need_ack_bytes += len as i32;
    m.sent_queue.push_back(sent);
    len
}

/// `check_upcoming_queues`: move messages from upcoming to ready queues.
pub fn check_upcoming_queues(m: &mut Main, trl: &Mutex<TransmitRequests>, ack_clock: u64) -> u64 {
    let mut tr = trl.lock().unwrap();
    tr.need_kick_clock = 0;
    let min_release_clock = tr.min_release_clock;
    if ack_clock < min_release_clock {
        return min_release_clock;
    }

    let mut min_stalled_clock = MAX_CLOCK;
    let tr = &mut *tr;
    let mut i = 0;
    while i < tr.upcoming_queues.len() {
        let cq = tr.upcoming_queues[i];
        let rq = m.ready_msgs.get(cq);
        let not_in_ready_queues = rq.is_empty();
        // Move messages from the upcoming.msg_queue to the ready.msg_queue
        let uq = tr.upcoming_msgs.get(cq);
        while let Some(qm) = uq.front() {
            if ack_clock < qm.min_clock {
                if qm.min_clock < min_stalled_clock {
                    min_stalled_clock = qm.min_clock;
                }
                break;
            }
            let qm = uq.pop_front().unwrap();
            tr.upcoming_bytes -= qm.len as i32;
            m.ready_bytes += qm.len as i32;
            rq.push_back(qm);
        }
        // Remove cq from the list if it is now empty
        if uq.is_empty() {
            tr.upcoming_queues.remove(i);
        } else {
            i += 1;
        }
        // Add to ready queues
        if not_in_ready_queues && !rq.is_empty() {
            m.ready_queues.push(cq);
        }
    }
    tr.min_release_clock = min_stalled_clock;
    min_stalled_clock
}

/// `update_need_kick_clock`: true if the caller must not sleep.
pub fn update_need_kick_clock(trl: &Mutex<TransmitRequests>, wantclock: u64) -> bool {
    let mut tr = trl.lock().unwrap();
    if wantclock > tr.min_release_clock {
        return true;
    }
    tr.need_kick_clock = wantclock;
    false
}

/// `check_send_command`: PR_NOW if a block should be built now, else the
/// time to sleep until.
pub fn check_send_command(m: &mut Main, trl: &Mutex<TransmitRequests>, pending: usize, eventtime: f64) -> f64 {
    // Check for upcoming messages now ready
    let mut idletime = if eventtime > m.idle_time { eventtime } else { m.idle_time };
    idletime += calculate_bittime(m, pending + MESSAGE_MIN);
    let ack_clock = m.ce.clock_from_time(idletime);
    let min_stalled_clock = check_upcoming_queues(m, trl, ack_clock);

    // Check if valid to send messages
    if m.send_seq.wrapping_sub(m.receive_seq) >= MAX_PENDING_BLOCKS && m.receive_seq != u64::MAX {
        // Need an ack before more messages can be sent
        return eventtime + 0.250;
    }
    if m.send_seq > m.receive_seq && m.receive_window != 0 {
        let mut need_ack_bytes = m.need_ack_bytes + MESSAGE_MAX as i32;
        if m.last_ack_seq < m.receive_seq {
            need_ack_bytes += m.last_ack_bytes;
        }
        if need_ack_bytes > m.receive_window {
            // Wait for ack from past messages before sending next message
            return eventtime + 0.250;
        }
    }

    // Check if a block is fully ready to send
    if m.ready_bytes >= MESSAGE_PAYLOAD_MAX as i32 {
        return PR_NOW;
    }
    if m.ce.est_freq == 0. {
        // Clock unknown during initial startup - recheck on each add
        if m.ready_bytes != 0 {
            return PR_NOW;
        }
        let mustwake = update_need_kick_clock(trl, 1);
        if mustwake {
            return eventtime;
        }
        return PR_NEVER;
    }

    // Check if it is still needed to send messages from the ready_queues
    let mut min_ready_clock = MAX_CLOCK;
    for cq in &m.ready_queues {
        // Update min_ready_clock
        let qm = m.ready_msgs[*cq].front().unwrap();
        let mut req_clock = qm.req_clock;
        let bgtime = if pending != 0 { idletime } else { m.idle_time };
        let bgoffset = MIN_REQTIME_DELTA + MIN_BACKGROUND_DELTA;
        if req_clock == BACKGROUND_PRIORITY_CLOCK {
            req_clock = m.ce.clock_from_time(bgtime + bgoffset);
        }
        if req_clock < min_ready_clock {
            min_ready_clock = req_clock;
        }
    }
    let reqclock_delta = (MIN_REQTIME_DELTA * m.ce.est_freq) as u64;
    if min_ready_clock <= ack_clock.wrapping_add(reqclock_delta) {
        return PR_NOW;
    }

    // Determine next wakeup time
    if pending != 0 {
        // Caller wont sleep anyway - just return
        return eventtime;
    }
    let mut wantclock = min_ready_clock.wrapping_sub(reqclock_delta);
    if min_stalled_clock < wantclock {
        wantclock = min_stalled_clock;
    }
    let mustwake = update_need_kick_clock(trl, wantclock);
    if mustwake {
        // Raced with add of new command - avoid sleeping
        return eventtime;
    }
    idletime + wantclock.wrapping_sub(ack_clock) as f64 / m.ce.est_freq
}

/// Numbers of `serialqueue_get_stats`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stats {
    pub bytes_write: u32,
    pub bytes_read: u32,
    pub bytes_retransmit: u32,
    pub bytes_invalid: u32,
    pub send_seq: u32,
    pub receive_seq: u32,
    pub retransmit_seq: u32,
    pub srtt: f64,
    pub rttvar: f64,
    pub rto: f64,
    pub ready_bytes: u32,
    pub upcoming_bytes: u32,
}

impl Stats {
    /// The text `serialqueue_get_stats` writes (same printf formats).
    pub fn text(&self) -> String {
        format!(
            "bytes_write={} bytes_read={} bytes_retransmit={} bytes_invalid={} \
             send_seq={} receive_seq={} retransmit_seq={} srtt={:.3} rttvar={:.3} rto={:.3} \
             ready_bytes={} upcoming_bytes={}",
            self.bytes_write, self.bytes_read, self.bytes_retransmit, self.bytes_invalid,
            self.send_seq, self.receive_seq, self.retransmit_seq, self.srtt, self.rttvar,
            self.rto, self.ready_bytes, self.upcoming_bytes
        )
    }
}

/// The real port: fd writes, tcflush, CLOCK_MONOTONIC_RAW.
struct FdIo {
    fd: RawFd,
}

impl Io for FdIo {
    fn write(&mut self, buf: &[u8]) {
        let ret = sys::write(self.fd, buf);
        if ret < 0 {
            log::error(&format!("write: {}", sys::errno_str(ret)));
        }
    }
    fn flush_output(&mut self) {
        let ret = sys::tcflush(self.fd, libc::TCOFLUSH);
        if ret < 0 {
            log::error(&format!("tcflush: {}", sys::errno_str(ret as isize)));
        }
    }
    fn monotonic(&mut self) -> f64 {
        sys::monotonic()
    }
}

/// Input framing state of the background thread (`input_buf`,
/// `input_pos`, `need_sync`).
pub struct Input {
    pub buf: Box<[u8; 4096]>,
    pub pos: usize,
    pub sync: SyncChecker,
}

impl Default for Input {
    fn default() -> Self {
        Input { buf: Box::new([0; 4096]), pos: 0, sync: SyncChecker::default() }
    }
}

impl Shared {
    /// The framing loop of `input_event` over bytes already in `inp`.
    pub fn process_input(&self, io: &mut dyn Io, t: &mut Timers, inp: &mut Input, eventtime: f64) {
        loop {
            let len = match inp.sync.check(&inp.buf[..inp.pos]) {
                // Need more data
                Check::NeedMore => return,
                Check::Block(len) => {
                    // Received a valid message
                    let block = inp.buf[..len].to_vec();
                    self.handle_message(io, t, eventtime, &block);
                    len
                }
                Check::Discard(len) => {
                    // Skip bad data at beginning of input
                    let mut m = self.main.lock().unwrap();
                    m.bytes_invalid = m.bytes_invalid.wrapping_add(len as u32);
                    len
                }
            };
            inp.pos -= len;
            if inp.pos != 0 {
                inp.buf.copy_within(len..len + inp.pos, 0);
            }
        }
    }
}

/// `struct serialqueue`: the link to one MCU, with its background thread.
pub struct SerialQueue {
    sh: Arc<Shared>,
    pipe_r: RawFd,
    pipe_w: RawFd,
    thread: Mutex<Option<JoinHandle<()>>>,
}

impl SerialQueue {
    /// `serialqueue_alloc`: start the background thread on `serial_fd`
    /// (not owned: the caller closes it after `exit`).
    pub fn alloc(serial_fd: RawFd, serial_fd_type: u8, name: &str) -> std::io::Result<Arc<SerialQueue>> {
        let (pipe_r, pipe_w) = sys::pipe()?;
        sys::set_non_blocking(serial_fd)?;
        sys::set_non_blocking(pipe_r)?;
        sys::set_non_blocking(pipe_w)?;
        let sh = Arc::new(Shared::new(serial_fd_type, pipe_w));
        let sh2 = sh.clone();
        // sq->name is 16 bytes with the NUL (the thread name)
        let tname: String = name.chars().take(15).collect();
        let th = std::thread::Builder::new()
            .name(tname)
            .spawn(move || background_thread(sh2, serial_fd, pipe_r))?;
        Ok(Arc::new(SerialQueue { sh, pipe_r, pipe_w, thread: Mutex::new(Some(th)) }))
    }

    pub fn shared(&self) -> &Arc<Shared> {
        &self.sh
    }

    /// `serialqueue_exit`: stop the background thread and wait for it.
    pub fn exit(&self) {
        self.sh.must_exit.store(true, Ordering::SeqCst);
        self.sh.kick_bg_thread();
        if let Some(th) = self.thread.lock().unwrap().take() {
            if th.join().is_err() {
                log::error("pthread_join: background thread panicked");
            }
        }
    }

    pub fn is_exit(&self) -> bool {
        self.sh.must_exit.load(Ordering::SeqCst)
    }

    /// `serialqueue_send`
    pub fn send(&self, cq: &CommandQueue, msg: &[u8], min_clock: u64, req_clock: u64, notify_id: u64) {
        let mut qm = QueueMessage::fill(msg);
        qm.min_clock = min_clock;
        qm.req_clock = req_clock;
        qm.notify_id = notify_id;
        self.sh.send_batch(cq, vec![qm]);
    }

    /// `serialqueue_send_batch`
    pub fn send_batch(&self, cq: &CommandQueue, msgs: Vec<QueueMessage>) {
        self.sh.send_batch(cq, msgs);
    }

    /// `serialqueue_pull`: the next received message (or a notification);
    /// waits for one. `len == -1` once the link has closed.
    pub fn pull(&self) -> PullMessage {
        let mut r = self.sh.receiver.lock().unwrap();
        // Wait for message to be available
        while r.queue.is_empty() {
            if self.sh.must_exit.load(Ordering::SeqCst) {
                return PullMessage { msg: vec![], len: -1, sent_time: 0., receive_time: 0., notify_id: 0 };
            }
            r.waiting = true;
            r = self.sh.receiver_cond.wait(r).unwrap();
        }
        // Remove message from queue
        let qm = r.queue.pop_front().unwrap();
        let pqm = PullMessage {
            msg: qm.bytes().to_vec(),
            len: qm.len as i32,
            sent_time: qm.sent_time,
            receive_time: qm.receive_time,
            notify_id: qm.notify_id,
        };
        if qm.len != 0 {
            debug_queue_add(&mut r.old_receive, qm);
        }
        pqm
    }

    /// `pull` without waiting: None when nothing is queued (or the queue
    /// is exiting: the next `pull` says so)
    pub fn pull_nowait(&self) -> Option<PullMessage> {
        {
            let r = self.sh.receiver.lock().unwrap();
            if r.queue.is_empty() {
                return None;
            }
        }
        Some(self.pull())
    }

    /// Batch mode: the queue writes to a file ('f').
    pub fn is_debugfile(&self) -> bool {
        self.sh.main.lock().unwrap().serial_fd_type == SQT_DEBUGFILE
    }

    /// Batch mode (Rust only, no C counterpart): wait until every queued
    /// message has been written (no upcoming or ready bytes left), at most
    /// `timeout` s. In file mode the clock estimate runs at 1e12 Hz from
    /// connect, so every queued message is released within (its clock /
    /// 1e12) s of wall time. Returns false on timeout.
    /// The background thread signals `written_cond` after each write (its
    /// own timers wake it when a message is due, at most 1 s apart), so
    /// this sleeps until then instead of polling.
    pub fn wait_written(&self, timeout: f64) -> bool {
        let end = sys::monotonic() + timeout;
        self.sh.kick_bg_thread();
        let mut m = self.sh.main.lock().unwrap();
        loop {
            // lock order as check_upcoming_queues: main, then tr
            let pending = m.ready_bytes != 0 || self.sh.tr.lock().unwrap().upcoming_bytes != 0;
            if !pending {
                return true;
            }
            let now = sys::monotonic();
            if self.is_exit() || now > end {
                return false;
            }
            let wait = std::time::Duration::from_secs_f64(end - now);
            m = self.sh.written_cond.wait_timeout(m, wait).unwrap().0;
        }
    }

    /// `serialqueue_set_wire_frequency` (UART: 10 bits per byte)
    pub fn set_wire_frequency(&self, frequency: f64) {
        self.sh.main.lock().unwrap().bittime_adjust = 10. / frequency;
    }

    /// `serialqueue_set_receive_window`
    pub fn set_receive_window(&self, receive_window: i32) {
        self.sh.main.lock().unwrap().receive_window = receive_window;
    }

    /// `serialqueue_set_clock_est`
    pub fn set_clock_est(&self, est_freq: f64, conv_time: f64, conv_clock: u64) {
        self.sh.main.lock().unwrap().ce.fill(est_freq, conv_time, conv_clock);
    }

    /// `serialqueue_get_clock_est`
    pub fn get_clock_est(&self) -> ClockEstimate {
        self.sh.main.lock().unwrap().ce
    }

    /// `serialqueue_add_fastreader`
    pub fn add_fastreader(&self, fr: Arc<FastReader>) {
        self.sh.main.lock().unwrap().fast_readers.push(fr);
    }

    /// `serialqueue_rm_fastreader`
    pub fn rm_fastreader(&self, fr: &Arc<FastReader>) {
        self.sh.main.lock().unwrap().fast_readers.retain(|x| !Arc::ptr_eq(x, fr));
        drop(self.sh.fast_reader_dispatch_lock.lock().unwrap()); // XXX - goofy locking
    }

    /// Numbers of `serialqueue_get_stats`
    pub fn stats(&self) -> Stats {
        let m = self.sh.main.lock().unwrap();
        let tr = self.sh.tr.lock().unwrap();
        Stats {
            bytes_write: m.bytes_write,
            bytes_read: m.bytes_read,
            bytes_retransmit: m.bytes_retransmit,
            bytes_invalid: m.bytes_invalid,
            send_seq: m.send_seq as u32,
            receive_seq: m.receive_seq as u32,
            retransmit_seq: m.retransmit_seq as u32,
            srtt: m.srtt,
            rttvar: m.rttvar,
            rto: m.rto,
            ready_bytes: m.ready_bytes as u32,
            upcoming_bytes: tr.upcoming_bytes as u32,
        }
    }

    /// `serialqueue_get_stats`
    pub fn get_stats(&self) -> String {
        self.stats().text()
    }

    /// `serialqueue_extract_old`: the debug ring of sent blocks (sentq) or
    /// received messages, oldest first, emptied.
    pub fn extract_old(&self, sentq: bool) -> Vec<PullMessage> {
        let current: VecDeque<QueueMessage> = if sentq {
            let mut m = self.sh.main.lock().unwrap();
            std::mem::replace(&mut m.old_sent, debug_queue_new(DEBUG_QUEUE_SENT))
        } else {
            let mut r = self.sh.receiver.lock().unwrap();
            std::mem::replace(&mut r.old_receive, debug_queue_new(DEBUG_QUEUE_RECEIVE))
        };
        current
            .into_iter()
            .filter(|qm| qm.len != 0)
            .map(|qm| PullMessage {
                msg: qm.bytes().to_vec(),
                len: qm.len as i32,
                sent_time: qm.sent_time,
                receive_time: qm.receive_time,
                notify_id: 0,
            })
            .collect()
    }
}

impl Drop for SerialQueue {
    /// `serialqueue_free`
    fn drop(&mut self) {
        if !self.is_exit() || self.thread.lock().unwrap().is_some() {
            self.exit();
        }
        sys::close(self.pipe_r);
        sys::close(self.pipe_w);
    }
}

/// `background_thread` + pollreactor.c `pollreactor_run` with the fds and
/// timers of `serialqueue_alloc`.
fn background_thread(sh: Arc<Shared>, serial_fd: RawFd, pipe_r: RawFd) {
    let mut io = FdIo { fd: serial_fd };
    let mut t = Timers::default();
    let mut inp = Input::default();
    let fd_type = sh.main.lock().unwrap().serial_fd_type;
    let serial_events = libc::POLLHUP | if fd_type == SQT_DEBUGFILE { 0 } else { libc::POLLIN };
    let mut fds = [
        libc::pollfd { fd: serial_fd, events: serial_events, revents: 0 },
        libc::pollfd { fd: pipe_r, events: libc::POLLHUP | libc::POLLIN, revents: 0 },
    ];
    let mut eventtime = sys::monotonic();
    let mut busy = true;
    while !sh.must_exit.load(Ordering::SeqCst) {
        let timeout = sh.check_timers(&mut io, &mut t, eventtime, busy);
        busy = false;
        for f in fds.iter_mut() {
            f.revents = 0;
        }
        let ret = sys::poll(&mut fds, timeout);
        eventtime = sys::monotonic();
        if ret > 0 {
            busy = true;
            if fds[0].revents != 0 {
                input_event(&sh, &mut io, &mut t, &mut inp, serial_fd, eventtime);
            }
            if fds[1].revents != 0 {
                kick_event(&mut t, pipe_r);
            }
        } else if ret < 0 {
            // EINTR: a signal for the process landed on this thread; C
            // klippy blocks no signals either, but would exit here. Retry.
            if std::io::Error::last_os_error().raw_os_error() == Some(libc::EINTR) {
                continue;
            }
            log::error(&format!("poll: {}", sys::errno_str(ret as isize)));
            sh.must_exit.store(true, Ordering::SeqCst);
        }
    }

    // Wake any waiting receivers
    sh.receive_append_wake(Vec::new());
    let mut r = sh.receiver.lock().unwrap();
    r.waiting = false;
    drop(r);
    sh.receiver_cond.notify_all();
    // and wait_written's
    drop(sh.main.lock().unwrap());
    sh.written_cond.notify_all();
}

/// `input_event`: read the serial fd and frame what came in.
fn input_event(sh: &Shared, io: &mut FdIo, t: &mut Timers, inp: &mut Input, fd: RawFd, eventtime: f64) {
    let pos = inp.pos;
    let ret = sys::read(fd, &mut inp.buf[pos..]);
    if ret <= 0 {
        if ret < 0 {
            if std::io::Error::last_os_error().raw_os_error() == Some(libc::EAGAIN) {
                return;
            }
            log::error(&format!("read: {}", sys::errno_str(ret)));
        } else {
            log::error("Got EOF when reading from device");
        }
        sh.must_exit.store(true, Ordering::SeqCst);
        return;
    }
    inp.pos += ret as usize;
    sh.process_input(io, t, inp, eventtime);
}

/// `kick_event`: drain the pipe and run command_event now.
fn kick_event(t: &mut Timers, pipe_r: RawFd) {
    let mut dummy = [0u8; 4096];
    let ret = sys::read(pipe_r, &mut dummy);
    if ret < 0 && std::io::Error::last_os_error().raw_os_error() != Some(libc::EAGAIN) {
        log::error(&format!("pipe read: {}", sys::errno_str(ret)));
    }
    t.update_timer(SQPT_COMMAND, PR_NOW);
}
