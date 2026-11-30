//! What a caller of the link waits with: klippy's reactor (`reactor.pause`,
//! `completion.wait`), or, for kiln-link and batch mode, the calling
//! thread (a sleep, a condvar).
//!
//! The link's waits (serialhdl.py `_start_session`'s identify,
//! `raw_send_wait_ack`, `SerialRetryCommand`'s retries, `connect_uart`'s
//! 5 s between tries, clocksync.py's `connect`) take a `&mut impl Wait`.
//! The serial dispatch thread completes a `Signal` (as klippy's
//! `_bg_thread` calls `reactor.async_complete`); the waiter learns of it
//! through the hook it set (kiln-host: an async_complete into its
//! reactor) or the condvar (ThreadWait).

use std::sync::{Arc, Condvar, Mutex};
use std::time::Duration;

use crate::sys;

/// reactor.py NEVER
pub const NEVER: f64 = 9999999999999999.;

/// The waits the link needs from its caller
pub trait Wait {
    /// reactor.monotonic()
    fn monotonic(&mut self) -> f64;
    /// reactor.pause(waketime): returns the time it woke
    fn pause(&mut self, waketime: f64) -> f64;
    /// completion.wait(waketime) on a signal another thread completes:
    /// None when the time came first
    fn wait<T: Clone + Send + 'static>(&mut self, sig: &Arc<Signal<T>>, waketime: f64) -> Option<T>;
}

type Hook = Box<dyn FnOnce() + Send>;

struct SigInner<T> {
    v: Option<T>,
    hook: Option<Hook>,
}

/// reactor.completion() that another thread completes: one value (the
/// first complete wins), one waiter
pub struct Signal<T> {
    inner: Mutex<SigInner<T>>,
    cond: Condvar,
}

impl<T: Clone> Signal<T> {
    pub fn new() -> Arc<Self> {
        Arc::new(Signal { inner: Mutex::new(SigInner { v: None, hook: None }), cond: Condvar::new() })
    }

    /// completion.complete(v) (later values are dropped, as reactor.py's)
    pub fn complete(&self, v: T) {
        let hook = {
            let mut g = self.inner.lock().unwrap();
            if g.v.is_some() {
                return;
            }
            g.v = Some(v);
            g.hook.take()
        };
        self.cond.notify_all();
        if let Some(h) = hook {
            h();
        }
    }

    /// completion.test()
    pub fn test(&self) -> bool {
        self.inner.lock().unwrap().v.is_some()
    }

    /// The value, if complete
    pub fn result(&self) -> Option<T> {
        self.inner.lock().unwrap().v.clone()
    }

    /// Run `hook` (once, on the completing thread) when the signal
    /// completes. Returns false, and drops the hook, if it already is.
    pub fn set_hook(&self, hook: impl FnOnce() + Send + 'static) -> bool {
        let mut g = self.inner.lock().unwrap();
        if g.v.is_some() {
            return false;
        }
        g.hook = Some(Box::new(hook));
        true
    }

    /// Drop the hook (the waiter gave up)
    pub fn clear_hook(&self) {
        self.inner.lock().unwrap().hook = None;
    }

    /// Block this thread until complete or `waketime` (monotonic s)
    pub fn wait_blocking(&self, waketime: f64) -> Option<T> {
        let mut g = self.inner.lock().unwrap();
        loop {
            if let Some(v) = &g.v {
                return Some(v.clone());
            }
            if waketime >= NEVER {
                g = self.cond.wait(g).unwrap();
                continue;
            }
            let left = waketime - sys::monotonic();
            if left <= 0. {
                return None;
            }
            g = self.cond.wait_timeout(g, Duration::from_secs_f64(left)).unwrap().0;
        }
    }
}

/// Waits on the calling thread (kiln-link, batch mode, tests)
pub struct ThreadWait;

impl Wait for ThreadWait {
    fn monotonic(&mut self) -> f64 {
        sys::monotonic()
    }
    fn pause(&mut self, waketime: f64) -> f64 {
        let delay = waketime - sys::monotonic();
        if delay > 0. {
            std::thread::sleep(Duration::from_secs_f64(delay));
        }
        sys::monotonic()
    }
    fn wait<T: Clone + Send + 'static>(&mut self, sig: &Arc<Signal<T>>, waketime: f64) -> Option<T> {
        sig.wait_blocking(waketime)
    }
}
