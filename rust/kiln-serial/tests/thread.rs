//! The real background thread on a socketpair, with a tiny fake MCU on
//! the other end that acks each block and answers with one data block:
//! pull order (response, then the notification), times, stats, exit.

use kiln_proto::frame::{SyncChecker, Check, encode_msgblock};
use kiln_serial::serialqueue::{CommandQueue, SerialQueue, SQT_UART};

fn socketpair() -> (i32, i32) {
    let mut fds = [0i32; 2];
    assert_eq!(unsafe { libc::socketpair(libc::AF_UNIX, libc::SOCK_STREAM, 0, fds.as_mut_ptr()) }, 0);
    (fds[0], fds[1])
}

#[test]
fn send_ack_response_pull_exit() {
    let (host, mcu) = socketpair();
    // UART type ('u'; the debug-file type does not read). A retransmit
    // would log a tcflush error on a socket; none happens here.
    let sq = SerialQueue::alloc(host, SQT_UART, "serialq test").unwrap();
    let fake = std::thread::spawn(move || {
        let mut buf = vec![];
        let mut sync = SyncChecker::default();
        let mut tmp = [0u8; 256];
        let mut next_seq = 1u64;
        let mut answered = 0;
        while answered < 3 {
            let n = unsafe { libc::read(mcu, tmp.as_mut_ptr() as *mut _, tmp.len()) };
            assert!(n > 0);
            buf.extend_from_slice(&tmp[..n as usize]);
            loop {
                match sync.check(&buf) {
                    Check::NeedMore => break,
                    Check::Discard(k) => { buf.drain(..k); }
                    Check::Block(k) => {
                        let blk: Vec<u8> = buf.drain(..k).collect();
                        assert_eq!((blk[1] & 0xf) as u64, next_seq & 0xf);
                        next_seq += 1;
                        // a response (echo of the payload), then the ack
                        let mut out = encode_msgblock(next_seq, &blk[2..blk.len() - 3]);
                        out.extend(encode_msgblock(next_seq, &[]));
                        unsafe { libc::write(mcu, out.as_ptr() as *const _, out.len()) };
                        answered += 1;
                    }
                }
            }
        }
        mcu
    });
    let cq = CommandQueue::alloc();
    for i in 0..3u8 {
        sq.send(&cq, &[0x10 + i], 0, 0, 100 + i as u64);
        let r = sq.pull();
        assert_eq!(&r.msg[2..r.msg.len() - 3], &[0x10 + i]);
        assert!(r.sent_time > 0. && r.receive_time >= r.sent_time);
        let n = sq.pull();
        assert_eq!((n.len, n.notify_id), (0, 100 + i as u64));
        assert_eq!(n.sent_time, r.sent_time);
    }
    let mcu = fake.join().unwrap();
    let st = sq.stats();
    assert_eq!((st.send_seq, st.receive_seq, st.bytes_invalid, st.bytes_retransmit), (4, 4, 0, 0));
    assert_eq!(st.bytes_write, 3 * 6);
    assert_eq!(st.bytes_read, 3 * (6 + 5));
    assert!(st.srtt > 0. && st.rto == 0.025);
    assert!(sq.get_stats().starts_with("bytes_write=18 bytes_read=33 "));
    sq.exit();
    assert_eq!(sq.pull().len, -1);
    unsafe {
        libc::close(host);
        libc::close(mcu);
    }
}
