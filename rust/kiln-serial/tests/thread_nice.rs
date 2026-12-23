//! The serial threads' priority: "serialq NAME" (SerialQueue::alloc) and
//! the serialhdl dispatch thread run at the nice of the thread that
//! started them, as klippy's serialqueue and serialhdl threads inherit the
//! process nice (S61klipper starts the host at -10). Linux nice is per
//! thread and a new thread copies its creator's.
//!
//! A note for measuring on the printer: /proc/PID/task/TID/stat's second
//! field is "(comm)" and these names have a space, so splitting the line on
//! spaces (awk '{print $19}') shifts the fields by one and gives the
//! priority (20 + nice: 10 at nice -10) for these threads only. Parse after
//! the last ')' (as `ps -L -o tid,ni,comm` does).

use kiln_serial::serialhdl::SerialReader;
use kiln_serial::serialqueue::{SerialQueue, SQT_UART};
use std::collections::BTreeSet;

fn socketpair() -> (i32, i32) {
    let mut fds = [0i32; 2];
    assert_eq!(unsafe { libc::socketpair(libc::AF_UNIX, libc::SOCK_STREAM, 0, fds.as_mut_ptr()) }, 0);
    (fds[0], fds[1])
}

fn tids() -> BTreeSet<i32> {
    std::fs::read_dir("/proc/self/task").unwrap().map(|e| e.unwrap().file_name().to_str().unwrap().parse().unwrap()).collect()
}

/// (comm, nice) of a thread of this process, fields read after the last ')'
fn comm_nice(tid: i32) -> (String, i64) {
    let stat = std::fs::read_to_string(format!("/proc/self/task/{tid}/stat")).unwrap();
    let open = stat.find('(').unwrap();
    let close = stat.rfind(')').unwrap();
    let rest: Vec<&str> = stat[close + 2..].split(' ').collect();
    // fields 3.. after the comm: state is field 3, nice field 19
    (stat[open + 1..close].to_string(), rest[19 - 3].parse().unwrap())
}

/// awk '{print $19}' on the same line (the misreading)
fn naive_field19(tid: i32) -> i64 {
    let stat = std::fs::read_to_string(format!("/proc/self/task/{tid}/stat")).unwrap();
    stat.split(' ').nth(18).unwrap().parse().unwrap()
}

/// Wait until one of the threads has the name `want`: a new thread starts
/// with its creator's comm and sets its own as its first step, so a reader
/// right after the start may still see the creator's (7 in 300 runs on one
/// CPU). A name that never comes is the caller's assert
fn wait_named(tids: &[i32], want: &str) {
    let end = std::time::Instant::now() + std::time::Duration::from_secs(10);
    while !tids.iter().any(|t| comm_nice(*t).0 == want) && std::time::Instant::now() < end {
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
}

fn gettid() -> i32 {
    unsafe { libc::syscall(libc::SYS_gettid) as i32 }
}

#[test]
fn serial_threads_inherit_the_creators_nice() {
    // a thread of its own, niced up by 3 (always allowed), so the test
    // harness's threads keep theirs
    std::thread::spawn(|| {
        let me = gettid();
        unsafe {
            let cur = libc::getpriority(libc::PRIO_PROCESS, me as libc::id_t);
            assert_eq!(libc::setpriority(libc::PRIO_PROCESS, me as libc::id_t, (cur + 3).min(19)), 0);
        }
        let want = comm_nice(me).1;
        let before = tids();
        let (a, _a_peer) = socketpair();
        let sq = SerialQueue::alloc(a, SQT_UART, "serialq nice").unwrap();
        let (b, _b_peer) = socketpair();
        let sr = SerialReader::new("nice");
        sr.start_test_session(b);
        let new: Vec<i32> = tids().difference(&before).copied().collect();
        // the serialq thread, and the reader's own serialqueue + dispatch
        assert!(new.len() >= 3, "{new:?}");
        wait_named(&new, "serialq nice");
        let mut named = false;
        for t in &new {
            let (comm, nice) = comm_nice(*t);
            assert_eq!(nice, want, "thread {t} ({comm}) at nice {nice}, its creator at {want}");
            if comm == "serialq nice" {
                named = true;
                // the misreading the printer measurement fell into
                assert_eq!(naive_field19(*t), 20 + want, "a space in the name shifts awk's fields");
            }
        }
        assert!(named, "no thread named 'serialq nice'");
        sr.disconnect();
        sq.exit();
    })
    .join()
    .unwrap();
}
