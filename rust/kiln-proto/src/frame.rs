//! Message blocks: `<len><seq><payload...><crc_hi><crc_lo><0x7e>`.
//!
//! Port of msgproto.py (`crc16_ccitt`, `check_packet`, `encode_msgblock`),
//! msgblock.c (`msgblock_crc16_ccitt`, `msgblock_check`) and the ack/nak
//! rules of serialqueue.c `handle_message`.

pub const MESSAGE_MIN: usize = 5;
pub const MESSAGE_MAX: usize = 64;
pub const MESSAGE_HEADER_SIZE: usize = 2;
pub const MESSAGE_TRAILER_SIZE: usize = 3;
pub const MESSAGE_POS_LEN: usize = 0;
pub const MESSAGE_POS_SEQ: usize = 1;
pub const MESSAGE_TRAILER_CRC: usize = 3;
pub const MESSAGE_TRAILER_SYNC: usize = 1;
pub const MESSAGE_PAYLOAD_MAX: usize = MESSAGE_MAX - MESSAGE_MIN;
pub const MESSAGE_SEQ_MASK: u8 = 0x0f;
pub const MESSAGE_DEST: u8 = 0x10;
pub const MESSAGE_SYNC: u8 = 0x7e;

/// CRC16-CCITT as Klipper computes it (init 0xffff, reflected form).
pub fn crc16_ccitt(buf: &[u8]) -> u16 {
    let mut crc: u16 = 0xffff;
    for &b in buf {
        let mut data = b ^ (crc & 0xff) as u8;
        data ^= data << 4;
        let d = data as u16;
        crc = ((d << 8) | (crc >> 8)) ^ (data >> 4) as u16 ^ (d << 3);
    }
    crc
}

/// Result of looking at the start of a receive buffer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Check {
    /// Not enough bytes yet.
    NeedMore,
    /// A valid block of this many bytes starts the buffer.
    Block(usize),
    /// Discard this many bytes (bad data).
    Discard(usize),
}

/// msgproto.py `MessageParser.check_packet`: on bad data always discard 1
/// byte (what parsedump.py does).
pub fn check_packet(s: &[u8]) -> Check {
    if s.len() < MESSAGE_MIN {
        return Check::NeedMore;
    }
    let msglen = s[MESSAGE_POS_LEN] as usize;
    if !(MESSAGE_MIN..=MESSAGE_MAX).contains(&msglen) {
        return Check::Discard(1);
    }
    let msgseq = s[MESSAGE_POS_SEQ];
    if (msgseq & !MESSAGE_SEQ_MASK) != MESSAGE_DEST {
        return Check::Discard(1);
    }
    if s.len() < msglen {
        return Check::NeedMore;
    }
    if !trailer_ok(s, msglen) {
        return Check::Discard(1);
    }
    Check::Block(msglen)
}

fn trailer_ok(s: &[u8], msglen: usize) -> bool {
    if s[msglen - MESSAGE_TRAILER_SYNC] != MESSAGE_SYNC {
        return false;
    }
    let msgcrc = ((s[msglen - MESSAGE_TRAILER_CRC] as u16) << 8)
        | s[msglen - MESSAGE_TRAILER_CRC + 1] as u16;
    msgcrc == crc16_ccitt(&s[..msglen - MESSAGE_TRAILER_SIZE])
}

/// msgblock.c `msgblock_check` (what serialqueue.c uses): on bad data skip
/// to just after the next sync byte, or drop all and wait for one.
#[derive(Debug, Default, Clone)]
pub struct SyncChecker {
    pub need_sync: bool,
}

impl SyncChecker {
    pub fn check(&mut self, buf: &[u8]) -> Check {
        if buf.len() < MESSAGE_MIN {
            return Check::NeedMore;
        }
        if !self.need_sync {
            let msglen = buf[MESSAGE_POS_LEN] as usize;
            let seq = buf[MESSAGE_POS_SEQ];
            if (MESSAGE_MIN..=MESSAGE_MAX).contains(&msglen)
                && (seq & !MESSAGE_SEQ_MASK) == MESSAGE_DEST
            {
                if buf.len() < msglen {
                    return Check::NeedMore;
                }
                if trailer_ok(buf, msglen) {
                    return Check::Block(msglen);
                }
            }
        }
        match buf.iter().position(|&b| b == MESSAGE_SYNC) {
            Some(i) => {
                self.need_sync = false;
                Check::Discard(i + 1)
            }
            None => {
                self.need_sync = true;
                Check::Discard(buf.len())
            }
        }
    }
}

/// msgproto.py `encode_msgblock`: frame a payload (one or more encoded
/// messages) with sequence number `seq` (low 4 bits used).
pub fn encode_msgblock(seq: u64, payload: &[u8]) -> Vec<u8> {
    let msglen = MESSAGE_MIN + payload.len();
    let mut out = Vec::with_capacity(msglen);
    out.push(msglen as u8);
    out.push(((seq as u8) & MESSAGE_SEQ_MASK) | MESSAGE_DEST);
    out.extend_from_slice(payload);
    let crc = crc16_ccitt(&out);
    out.push((crc >> 8) as u8);
    out.push(crc as u8);
    out.push(MESSAGE_SYNC);
    out
}

/// Payload of a checked block (between header and trailer).
pub fn payload(block: &[u8]) -> &[u8] {
    &block[MESSAGE_HEADER_SIZE..block.len() - MESSAGE_TRAILER_SIZE]
}

/// The 4 bit sequence number of a block.
pub fn seq(block: &[u8]) -> u8 {
    block[MESSAGE_POS_SEQ] & MESSAGE_SEQ_MASK
}

/// A block with no payload is an ack, or a nak if it repeats the last ack.
pub fn is_ack_nak(block: &[u8]) -> bool {
    block.len() == MESSAGE_MIN
}

/// An empty block for `seq` (what an MCU sends as ack/nak; see command.c).
pub fn encode_ack(seq: u64) -> Vec<u8> {
    encode_msgblock(seq, &[])
}

/// What a received block means for the sender (serialqueue.c
/// `handle_message`, sequence part only; timing and queues are not here).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Received {
    /// Sequence number points past what was sent: counted as invalid.
    Invalid,
    /// New ack (`last_ack_seq` advanced).
    Ack,
    /// Repeated ack: Klipper's nak, triggers a fast retransmit.
    Nak,
    /// Repeated ack while naks are ignored or nothing is in flight.
    DuplicateAck,
    /// Data block (responses / output from the MCU).
    Data,
}

/// Host side sequence state, the counters of `struct serialqueue` that
/// `handle_message` and `build_and_send_command` use. The sent queue holds
/// the blocks `receive_seq .. send_seq` (oldest first); this struct only
/// counts them, the caller keeps the bytes for retransmits.
#[derive(Debug, Clone)]
pub struct SeqState {
    pub send_seq: u64,
    pub receive_seq: u64,
    pub last_ack_seq: u64,
    pub ignore_nak_seq: u64,
}

impl Default for SeqState {
    fn default() -> Self {
        // serialqueue_alloc for a serial port: send_seq = receive_seq = 1
        SeqState { send_seq: 1, receive_seq: 1, last_ack_seq: 0, ignore_nak_seq: 0 }
    }
}

impl SeqState {
    /// Frame `payload` with the next sequence number (and count it sent).
    pub fn send(&mut self, payload: &[u8]) -> Vec<u8> {
        let b = encode_msgblock(self.send_seq, payload);
        self.send_seq += 1;
        b
    }

    /// Blocks sent and not yet acked.
    pub fn in_flight(&self) -> u64 {
        self.send_seq.saturating_sub(self.receive_seq)
    }

    /// Process the sequence byte of a valid received block. On `Ack`/`Data`
    /// with a new sequence the caller drops `acked` blocks from its sent
    /// queue (C: `update_receive_seq`).
    pub fn receive(&mut self, block: &[u8]) -> (Received, u64) {
        let rseq_delta = (block[MESSAGE_POS_SEQ].wrapping_sub(self.receive_seq as u8)
            & MESSAGE_SEQ_MASK) as u64;
        let rseq = self.receive_seq + rseq_delta;
        let mut acked = 0;
        if rseq != self.receive_seq {
            if rseq > self.send_seq && self.receive_seq != 1 {
                return (Received::Invalid, 0);
            }
            acked = rseq.min(self.send_seq) - self.receive_seq;
            if rseq > self.send_seq {
                // ack for a block not sent: connection init
                self.send_seq = rseq;
            }
            self.receive_seq = rseq;
        }
        let r = if block.len() == MESSAGE_MIN {
            if self.last_ack_seq < rseq {
                self.last_ack_seq = rseq;
                Received::Ack
            } else if rseq > self.ignore_nak_seq && self.in_flight() > 0 {
                Received::Nak
            } else {
                Received::DuplicateAck
            }
        } else {
            Received::Data
        };
        (r, acked)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_matches_python_form() {
        // msgproto.py crc16_ccitt, literal port
        fn py(buf: &[u8]) -> u16 {
            let mut crc: u32 = 0xffff;
            for &b in buf {
                let mut data = b as u32;
                data ^= crc & 0xff;
                data ^= (data & 0x0f) << 4;
                crc = ((data << 8) | (crc >> 8)) ^ (data >> 4) ^ (data << 3);
            }
            crc as u16
        }
        let mut x = 1u32;
        for n in 0..300 {
            let buf: Vec<u8> = (0..n % 70)
                .map(|_| {
                    x = x.wrapping_mul(1103515245).wrapping_add(12345);
                    (x >> 16) as u8
                })
                .collect();
            assert_eq!(crc16_ccitt(&buf), py(&buf));
        }
    }

    #[test]
    fn block_round_trip_and_resync() {
        let b = encode_msgblock(0x13, &[1, 2, 3]);
        assert_eq!(b[0], 8);
        assert_eq!(b[1], 0x13);
        assert_eq!(check_packet(&b), Check::Block(8));
        assert_eq!(payload(&b), &[1, 2, 3]);
        let mut bad = vec![0x00, 0x7e, 0x99];
        bad.extend_from_slice(&b);
        assert_eq!(check_packet(&bad), Check::Discard(1));
        let mut sc = SyncChecker::default();
        assert_eq!(sc.check(&bad), Check::Discard(2));
        // C skips to after the next sync byte, here the end of the block
        assert_eq!(sc.check(&bad[2..]), Check::Discard(9));
        // a sync byte before a block (what retransmits send) resyncs
        let mut r = vec![0x42, 0x7e];
        r.extend_from_slice(&b);
        assert_eq!(sc.check(&r), Check::Discard(2));
        assert_eq!(sc.check(&r[2..]), Check::Block(8));
        let mut sc = SyncChecker::default();
        assert_eq!(sc.check(&[1, 2, 3, 4, 5, 6]), Check::Discard(6));
        assert!(sc.need_sync);
        // while waiting for sync even a good block is skipped up to its sync
        assert_eq!(sc.check(&b), Check::Discard(8));
        assert_eq!(check_packet(&b[..6]), Check::NeedMore);
        let mut c = b.clone();
        c[3] ^= 1;
        assert_eq!(check_packet(&c), Check::Discard(1));
    }

    #[test]
    fn ack_nak() {
        let mut st = SeqState::default();
        let b1 = st.send(&[1]);
        assert_eq!(b1[1], 0x11);
        st.send(&[2]);
        st.send(&[3]); // blocks 1, 2, 3 in flight
        assert_eq!(st.receive(&encode_ack(2)), (Received::Ack, 1));
        assert_eq!(st.receive(&encode_ack(2)), (Received::Nak, 0));
        st.ignore_nak_seq = 2;
        assert_eq!(st.receive(&encode_ack(2)), (Received::DuplicateAck, 0));
        assert_eq!(st.receive(&encode_msgblock(4, &[0])), (Received::Data, 2));
        assert_eq!(st.in_flight(), 0);
        assert_eq!(st.receive(&encode_ack(9)).0, Received::Invalid);
        // connection init: ack for a block never sent moves send_seq
        let mut st = SeqState::default();
        assert_eq!(st.receive(&encode_ack(7)), (Received::Ack, 0));
        assert_eq!((st.send_seq, st.receive_seq), (7, 7));
    }
}
