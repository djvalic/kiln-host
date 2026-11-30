//! A small timer reactor in the spirit of klippy/reactor.py: timers run one
//! at a time on one thread, each returns its next wake time (NEVER drops
//! it). Callbacks from other threads (`register_async_callback`) run there
//! too. Times are CLOCK_MONOTONIC_RAW seconds (`sys::monotonic`), as in
//! klippy.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

use crate::sys;

pub const NOW: f64 = 0.;
pub const NEVER: f64 = 9999999999999999.;

type TimerFn = Box<dyn FnMut(f64) -> f64 + Send>;

struct Timer {
    waketime: f64,
    func: Option<TimerFn>,
}

pub struct Reactor {
    timers: Mutex<Vec<Timer>>,
    cond: Condvar,
    stop: AtomicBool,
}

impl Reactor {
    pub fn new() -> Arc<Reactor> {
        Arc::new(Reactor { timers: Mutex::new(Vec::new()), cond: Condvar::new(), stop: AtomicBool::new(false) })
    }

    pub fn monotonic(&self) -> f64 {
        sys::monotonic()
    }

    /// `register_timer(callback, waketime)`
    pub fn register_timer(&self, waketime: f64, func: impl FnMut(f64) -> f64 + Send + 'static) {
        self.timers.lock().unwrap().push(Timer { waketime, func: Some(Box::new(func)) });
        self.cond.notify_all();
    }

    /// `register_async_callback`: run once, soon, on the reactor thread.
    pub fn register_async_callback(&self, func: impl FnOnce(f64) + Send + 'static) {
        let mut f = Some(func);
        self.register_timer(NOW, move |t| {
            if let Some(f) = f.take() {
                f(t);
            }
            NEVER
        });
    }

    /// `end`
    pub fn end(&self) {
        self.stop.store(true, Ordering::SeqCst);
        self.cond.notify_all();
    }

    pub fn is_stopped(&self) -> bool {
        self.stop.load(Ordering::SeqCst)
    }

    /// `run`: until `end`.
    pub fn run(&self) {
        let mut g = self.timers.lock().unwrap();
        while !self.stop.load(Ordering::SeqCst) {
            let now = sys::monotonic();
            let mut next = NEVER;
            let mut due = None;
            for (i, t) in g.iter().enumerate() {
                if t.func.is_none() {
                    continue;
                }
                if t.waketime <= now {
                    due = Some(i);
                    break;
                }
                if t.waketime < next {
                    next = t.waketime;
                }
            }
            match due {
                Some(i) => {
                    let mut f = g[i].func.take().unwrap();
                    drop(g);
                    let w = f(now);
                    g = self.timers.lock().unwrap();
                    if w >= NEVER {
                        g.remove(i);
                    } else {
                        g[i].waketime = w;
                        g[i].func = Some(f);
                    }
                }
                None => {
                    let wait = (next - now).clamp(0.0005, 1.0);
                    g = self.cond.wait_timeout(g, Duration::from_secs_f64(wait)).unwrap().0;
                }
            }
        }
    }
}
