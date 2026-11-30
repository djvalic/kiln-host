//! Hooks (the live replay's observers): registration counts and uses
//! (plain timer, register_callback, a pause's resume timer), the run hook
//! before each callback with underlying_callback's name, the step hook
//! after `_check_timers` (with the eventtime it was called with), the
//! returned hook, and a scripted `_check_fd_activity` with the root at
//! hand, on a script clock.

use std::cell::{Cell, RefCell};
use std::rc::Rc;

use kiln_reactor::{Clock, Gid, Hooks, NEVER, NOW, Reactor, Root, ScriptClock, TimerUse};

thread_local! {
    static NOW_T: Cell<f64> = const { Cell::new(100.) };
}

struct T {
    reactor: Reactor<T>,
    log: Rc<RefCell<Vec<String>>>,
}

impl Root for T {
    fn reactor(&self) -> &Reactor<T> {
        &self.reactor
    }
}

struct C;

impl ScriptClock for C {
    fn monotonic(&mut self) -> f64 {
        NOW_T.with(|n| n.get())
    }
    fn check_fd_activity(&mut self, _: f64, _: &[(i32, i16)], _: Gid) -> Vec<(i32, i16)> {
        unreachable!("the poll hook replaces it")
    }
    fn sys_pause(&mut self, w: f64) -> f64 {
        NOW_T.with(|n| n.set(n.get().max(w)));
        NOW_T.with(|n| n.get())
    }
}

#[test]
fn registration_run_step_and_poll() {
    NOW_T.with(|n| n.set(100.));
    let log: Rc<RefCell<Vec<String>>> = Rc::new(RefCell::new(Vec::new()));
    let mut t = T { reactor: Reactor::new(Clock::Script(Box::new(C))), log: log.clone() };
    let (l1, l2, l3, l4) = (log.clone(), log.clone(), log.clone(), log.clone());
    let use_s = |u: TimerUse| match u {
        TimerUse::Plain => "plain",
        TimerUse::Callback => "callback",
        TimerUse::Resume => "resume",
    };
    t.reactor.set_hooks(Hooks {
        registered: Some(Rc::new(move |seq, u, name: &str| l1.borrow_mut().push(format!("reg #{seq} {} {name}", use_s(u))))),
        run: Some(Rc::new(move |_c: &mut T, seq, u, name: &str| l2.borrow_mut().push(format!("run #{seq} {} {name}", use_s(u))))),
        // the plain timer's 0.5 s period one ulp later
        returned: Some(Rc::new(|_seq, name: &str, w: f64| if name == "tick" && w < NEVER { w.next_up() } else { w })),
        step: Some(Rc::new(move |_c: &mut T, e| l3.borrow_mut().push(format!("step {e}")))),
        // _check_fd_activity: sleep to the next timer (no fds)
        poll: Some(Rc::new(move |_c: &mut T, timeout, next_timer, fds: &[(i32, i16)]| {
            let now = NOW_T.with(|n| n.get());
            let to = if timeout != 0. { next_timer.max(now + 0.001).min(now + 1.) } else { now + 0.00001 };
            NOW_T.with(|n| n.set(to));
            l4.borrow_mut().push(format!("poll {timeout} fds {}", fds.len()));
            Vec::new()
        })),
    });
    t.reactor.setup_async_callbacks();
    // #1: a plain timer at 100.25, every 0.5 s
    let ticks = Rc::new(Cell::new(0));
    let tk = ticks.clone();
    t.reactor.register_timer(
        "tick",
        Rc::new(move |c: &mut T, e| {
            tk.set(tk.get() + 1);
            c.log.borrow_mut().push(format!("tick {e}"));
            e + 0.5
        }),
        100.25,
    );
    // #2: a callback that pauses (its resume timer #3 is named after it)
    t.reactor.register_callback(
        "waiter",
        |c: &mut T, _| {
            let r = c.reactor.clone();
            let w = r.monotonic() + 0.9;
            Reactor::pause(c, w).unwrap();
            c.log.borrow_mut().push("woke".into());
            r.end();
        },
        NOW,
    );
    Reactor::run(&mut t);
    t.reactor.finalize();
    let log = log.borrow().clone();
    let pos = |s: &str| log.iter().position(|l| l == s).unwrap_or_else(|| panic!("no {s:?} in {log:#?}"));
    // the pipe's fd counts in the poll's fds; registrations in order
    assert_eq!(log[0], "reg #1 plain tick");
    assert_eq!(log[1], "reg #2 callback waiter");
    // the first pass is busy (timeout 0), the callback runs, pauses
    assert_eq!(log[2], "poll 0 fds 1");
    assert_eq!(log[3], "run #2 callback waiter");
    assert_eq!(log[4], "reg #3 resume switch");
    // the step hook after _check_timers returns, with its eventtime: the
    // paused callback's _check_timers (100.00001) never returned (its
    // greenlet ended the reactor), the new dispatcher's did
    assert!(pos("step 100.00002") > 4);
    assert!(!log.iter().any(|l| l == "step 100.00001"));
    // the tick at 100.25, then one ulp later than 100.75
    assert!(pos("run #1 plain tick") < pos("tick 100.25"));
    assert!(log.iter().any(|l| l == &format!("tick {}", 100.75f64.next_up())), "{log:#?}");
    // the resume timer is named after the paused callback
    let r = pos("run #3 resume waiter");
    assert!(r < pos("woke"));
    assert_eq!(ticks.get(), 2);
}

/// move_timer (the live replay's place for _connect's resume timer): the
/// list order changes, nothing else; a seq not registered is no change
#[test]
fn move_timer_order() {
    let t = T { reactor: Reactor::new(Clock::Script(Box::new(C))), log: Rc::new(RefCell::new(Vec::new())) };
    let f = |_c: &mut T, _e: f64| NEVER;
    let a = t.reactor.register_timer("a", Rc::new(f), NEVER);
    let _b = t.reactor.register_timer("b", Rc::new(f), 5.);
    let c = t.reactor.register_timer("c", Rc::new(f), NOW);
    let names = |r: &Reactor<T>| r.timers().iter().map(|x| x.name()).collect::<Vec<_>>().join(" ");
    assert_eq!(names(&t.reactor), "a b c");
    t.reactor.move_timer(c.seq(), 1);
    assert_eq!(names(&t.reactor), "a c b");
    t.reactor.move_timer(a.seq(), 9);
    assert_eq!(names(&t.reactor), "c b a");
    t.reactor.move_timer(999, 0);
    assert_eq!(names(&t.reactor), "c b a");
    assert_eq!((c.waketime(), a.seq() < c.seq()), (NOW, true));
}
