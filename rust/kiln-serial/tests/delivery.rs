//! The link's waits and the delivery of responses to a reactor
//! (wait.rs, serialhdl.rs): Signal semantics and hooks, ThreadWait, the
//! DeliveryQueue (receive order, one wake per batch), and the real
//! dispatch thread on a socketpair against a fake MCU: a burst of
//! responses arrives as one batch, in order, with each one's 32-bit clock
//! extended on the dispatch thread at receive time.

use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};

use kiln_proto::frame::{Check, SyncChecker, encode_msgblock};
use kiln_proto::MessageParser;
use kiln_serial::serialhdl::{DeliveryQueue, Params, PreHook, SerialReader};
use kiln_serial::wait::{NEVER, Signal, ThreadWait, Wait};

#[test]
fn signal_first_value_and_hook() {
    let s: Arc<Signal<i32>> = Signal::new();
    assert!(!s.test());
    let hits = Arc::new(AtomicUsize::new(0));
    let h = hits.clone();
    assert!(s.set_hook(move || {
        h.fetch_add(1, Ordering::SeqCst);
    }));
    s.complete(7);
    // the hook runs once, the first value stays (reactor.py's complete)
    s.complete(8);
    assert_eq!((s.result(), hits.load(Ordering::SeqCst)), (Some(7), 1));
    // a hook set after completion is not stored (the waiter reads at once)
    assert!(!s.set_hook(|| panic!("hook after completion")));
}

#[test]
fn signal_from_another_thread_and_timeout() {
    let mut w = ThreadWait;
    let s: Arc<Signal<&'static str>> = Signal::new();
    let s2 = s.clone();
    let t = std::thread::spawn(move || {
        std::thread::sleep(std::time::Duration::from_millis(30));
        s2.complete("ack");
    });
    assert_eq!(w.wait(&s, NEVER), Some("ack"));
    t.join().unwrap();
    // a wait whose time comes first
    let s: Arc<Signal<i32>> = Signal::new();
    let t0 = w.monotonic();
    assert_eq!(w.wait(&s, t0 + 0.050), None);
    assert!(w.monotonic() - t0 >= 0.049);
    // pause returns when the time came
    let t0 = w.monotonic();
    assert!(w.pause(t0 + 0.020) >= t0 + 0.020);
}

fn mk_params(mp: &MessageParser, line: &str) -> Params {
    let cmd = mp.create_command(line).unwrap();
    let blk = encode_msgblock(1, &cmd);
    let msg = mp.parse(&blk).unwrap();
    Params { msg, sent_time: 0., receive_time: 1., ext_clock: None }
}

#[test]
fn delivery_queue_one_wake_per_batch_in_order() {
    let wakes = Arc::new(AtomicUsize::new(0));
    let w2 = wakes.clone();
    let q = DeliveryQueue::new(move || {
        w2.fetch_add(1, Ordering::SeqCst);
    });
    let mp = MessageParser::new("");
    let mut b: Vec<Params> = (0..5).map(|i| mk_params(&mp, &format!("identify_response offset={i} data=ab"))).collect();
    q.push_batch(&mut b);
    assert!(b.is_empty());
    // a second batch before the reactor took the first: no second wake
    let mut b2 = vec![mk_params(&mp, "identify_response offset=5 data=cd")];
    q.push_batch(&mut b2);
    assert_eq!(wakes.load(Ordering::SeqCst), 1);
    let got: Vec<i64> = q.take().iter().map(|p| p.int("offset").unwrap()).collect();
    assert_eq!(got, vec![0, 1, 2, 3, 4, 5]);
    // after a take, the next batch wakes again; an empty one never does
    q.push_batch(&mut Vec::new());
    assert_eq!(wakes.load(Ordering::SeqCst), 1);
    let mut b3 = vec![mk_params(&mp, "identify_response offset=6 data=ef")];
    q.push_batch(&mut b3);
    assert_eq!(wakes.load(Ordering::SeqCst), 2);
    assert_eq!(*q.counts.lock().unwrap(), (2, 7));
}

fn socketpair() -> (i32, i32) {
    let mut fds = [0i32; 2];
    assert_eq!(unsafe { libc::socketpair(libc::AF_UNIX, libc::SOCK_STREAM, 0, fds.as_mut_ptr()) }, 0);
    (fds[0], fds[1])
}

/// The fake MCU: acks every block; after the first, sends `burst` blocks
/// at once, each one message of `make(i)`
fn fake_mcu(fd: i32, mp: MessageParser, burst: usize, make: impl Fn(usize) -> String + Send + 'static) -> std::thread::JoinHandle<()> {
    std::thread::spawn(move || {
        let mut buf = vec![];
        let mut sync = SyncChecker::default();
        let mut tmp = [0u8; 256];
        let mut seq = 1u64;
        loop {
            let n = unsafe { libc::read(fd, tmp.as_mut_ptr() as *mut _, tmp.len()) };
            if n <= 0 {
                return;
            }
            buf.extend_from_slice(&tmp[..n as usize]);
            loop {
                match sync.check(&buf) {
                    Check::NeedMore => break,
                    Check::Discard(k) => {
                        buf.drain(..k);
                    }
                    Check::Block(k) => {
                        buf.drain(..k);
                        seq += 1;
                        let mut out = encode_msgblock(seq, &[]);
                        for i in 0..burst {
                            out.extend(encode_msgblock(seq, &mp.create_command(&make(i)).unwrap()));
                        }
                        unsafe { libc::write(fd, out.as_ptr() as *const _, out.len()) };
                    }
                }
            }
        }
    })
}

/// A burst of reports through the real dispatch thread: in order, as few
/// wakes as batches, each next_clock extended by the hook at receive time
/// (the wrong way, no hook, leaves the 32-bit value)
#[test]
fn dispatch_thread_delivers_a_burst() {
    for with_hook in [true, false] {
        let (host, mcu) = socketpair();
        // the default dictionary has identify_response (offset=%u data=%.*s)
        let mp = MessageParser::new("");
        let fake = fake_mcu(mcu, mp.clone(), 10, |i| format!("identify_response offset={} data=ab", 0xffff_fff0u32.wrapping_add(i as u32 * 4)));
        let sr = SerialReader::new("t");
        let wakes = Arc::new(AtomicUsize::new(0));
        let w2 = wakes.clone();
        let q = DeliveryQueue::new(move || {
            w2.fetch_add(1, Ordering::SeqCst);
        });
        sr.set_delivery_queue(Some(q.clone()));
        // the hook: the clock extension a clocksync would do (last clock
        // 0x1_ffff_ff00: the 32-bit values after 0xffffffff wrap)
        let last = Arc::new(Mutex::new(0x1_ffff_ff00u64));
        let l2 = last.clone();
        let pre: PreHook = Arc::new(move |p: &mut Params| {
            let c32 = p.int("offset").unwrap() as u32;
            let st = kiln_serial::clocksync::ClockState { last_clock: *l2.lock().unwrap(), ..Default::default() };
            p.ext_clock = Some(st.clock32_to_clock64(c32));
        });
        sr.register_delivery("identify_response", None, if with_hook { Some(pre) } else { None });
        sr.start_test_session(host);
        // one command: the board answers with ten reports
        let mut w = ThreadWait;
        let cmd = mp.create_command("identify offset=0 count=40").unwrap();
        sr.raw_send_wait_ack_w(&mut w, &cmd, 0, 0, sr.get_default_command_queue()).unwrap();
        let t0 = w.monotonic();
        let mut got: Vec<Params> = Vec::new();
        while got.len() < 10 && w.monotonic() < t0 + 2. {
            got.extend(q.take());
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        assert_eq!(got.len(), 10);
        let offs: Vec<u32> = got.iter().map(|p| p.int("offset").unwrap() as u32).collect();
        assert_eq!(offs, (0..10).map(|i| 0xffff_fff0u32.wrapping_add(i * 4)).collect::<Vec<_>>());
        // a burst read at once is one batch or a few, never one per message
        assert!(wakes.load(Ordering::SeqCst) <= 3, "{} wakes", wakes.load(Ordering::SeqCst));
        let ext: Vec<Option<u64>> = got.iter().map(|p| p.ext_clock).collect();
        if with_hook {
            // 0x1_fffffff0 .. then past the wrap: 0x2_0000000c
            assert_eq!(ext[0], Some(0x1_ffff_fff0));
            assert_eq!(ext[4], Some(0x2_0000_0000));
            assert_eq!(ext[9], Some(0x2_0000_0014));
        } else {
            // wrong on purpose (no extension): what a handler would see is
            // the bare 32-bit value, off by 2**33 from the board's clock
            assert!(ext.iter().all(|e| e.is_none()));
        }
        sr.disconnect();
        unsafe { libc::close(mcu) };
        fake.join().unwrap();
    }
}
