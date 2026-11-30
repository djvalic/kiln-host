//! The live clock: CLOCK_MONOTONIC_RAW, a real poll() with its timeout,
//! the async pipe written from another thread, an fd made readable by
//! another thread.

use std::cell::RefCell;
use std::rc::Rc;

use kiln_reactor::{Reactor, Root, NEVER};

struct T {
    reactor: Reactor<T>,
    log: Rc<RefCell<Vec<String>>>,
}

impl Root for T {
    fn reactor(&self) -> &Reactor<T> {
        &self.reactor
    }
}

#[test]
fn live_poll_pipe_and_timer() {
    let mut t = T { reactor: Reactor::live(), log: Rc::new(RefCell::new(Vec::new())) };
    let start = t.reactor.monotonic();
    // an fd another thread writes to after 20 ms
    let mut p = [0i32; 2];
    // SAFETY: a pipe
    assert_eq!(unsafe { libc::pipe(p.as_mut_ptr()) }, 0);
    let (rd, wr) = (p[0], p[1]);
    t.reactor.register_fd(
        "rd",
        rd,
        Rc::new(move |c: &mut T, e| {
            let mut b = [0u8; 16];
            // SAFETY: our pipe
            unsafe { libc::read(rd, b.as_mut_ptr() as *mut libc::c_void, b.len()) };
            c.log.borrow_mut().push(format!("fd {:.2}", e - start));
        }),
        None,
    );
    // a timer 60 ms on: the end
    t.reactor.register_timer(
        "end",
        Rc::new(|c: &mut T, _| {
            c.log.borrow_mut().push("end".into());
            c.reactor.end();
            NEVER
        }),
        start + 0.060,
    );
    t.reactor.setup_async_callbacks();
    let h = t.reactor.async_handle();
    let th = std::thread::spawn(move || {
        std::thread::sleep(std::time::Duration::from_millis(5));
        h.register_async_callback(
            "async",
            |c: &mut T, _| {
                c.log.borrow_mut().push("async".into());
            },
            kiln_reactor::NOW,
        );
        std::thread::sleep(std::time::Duration::from_millis(15));
        // SAFETY: our pipe
        unsafe { libc::write(wr, b"x".as_ptr() as *const libc::c_void, 1) };
    });
    Reactor::run(&mut t);
    th.join().unwrap();
    let el = t.reactor.monotonic() - start;
    t.reactor.finalize();
    let log = t.log.borrow().clone();
    assert_eq!(log.len(), 3, "{log:?}");
    assert_eq!(log[0], "async");
    assert!(log[1].starts_with("fd 0.0") || log[1].starts_with("fd 0.1"), "{log:?}");
    assert_eq!(log[2], "end");
    assert!(el >= 0.060 && el < 1.0, "{el}");
}
