//! extras/aio_executor.py: `Executor`, a thread per module that makes its
//! blocking calls one after the other, while the greenlet that submitted
//! a call waits on a reactor completion (async_complete from the thread).
//!
//! Only live runs use the thread. Batch mode and the live replay make the
//! call in the reactor thread and then wait for the completion as before
//! (`Host::executor_wait`): their outputs depend on the completion
//! arriving a fixed number of dispatch iterations later, which a real
//! thread can't give.
//!
//! `Executor::spawn`: a call nobody waits for, for file writes klippy
//! makes on the reactor without a pause (ad5x_log's mode file): queued to
//! the thread, in order, so the reactor neither blocks nor pauses.

use std::collections::VecDeque;
use std::sync::{Arc, Condvar, Mutex};

use kiln_reactor::{Root, NEVER};

use crate::printer::Host;

pub type Job = Box<dyn FnOnce() + Send>;

/// Executor._queue: the calls waiting, and join() asked
#[derive(Default)]
pub struct Queue {
    jobs: Mutex<(VecDeque<Job>, bool)>,
    cv: Condvar,
}

pub type Sender = Arc<Queue>;

impl Queue {
    /// put_nowait(item); Err(job) once join() was asked
    fn put(&self, job: Job) -> Result<(), Job> {
        let mut g = self.jobs.lock().unwrap();
        if g.1 {
            return Err(job);
        }
        g.0.push_back(job);
        self.cv.notify_one();
        Ok(())
    }

    /// get(): the next call, None once join() was asked and none is left
    fn get(&self) -> Option<Job> {
        let mut g = self.jobs.lock().unwrap();
        loop {
            if let Some(j) = g.0.pop_front() {
                return Some(j);
            }
            if g.1 {
                return None;
            }
            g = self.cv.wait(g).unwrap();
        }
    }
}

/// `class Executor` (its thread started at the first call)
pub struct Executor {
    name: &'static str,
    queue: Option<Sender>,
    thread: Option<std::thread::JoinHandle<()>>,
    /// no thread could be started: calls run in the caller
    failed: bool,
}

impl Executor {
    pub fn new(name: &'static str) -> Executor {
        Executor { name, queue: None, thread: None, failed: false }
    }

    /// The queue to the thread (started now if needed); None: run here
    pub fn sender(&mut self) -> Option<Sender> {
        if self.failed {
            return None;
        }
        if self.queue.is_none() {
            let q: Sender = Arc::default();
            let q2 = q.clone();
            // Executor._main: one call after the other until join(). A
            // small stack: file calls only (glibc raises it to its minimum)
            let r = std::thread::Builder::new().name(self.name.into()).stack_size(64 * 1024).spawn(move || {
                while let Some(job) = q2.get() {
                    job();
                }
            });
            match r {
                Ok(t) => {
                    self.queue = Some(q);
                    self.thread = Some(t);
                }
                Err(e) => {
                    kiln_serial::log::error(&format!("{}: no executor thread ({e})", self.name));
                    self.failed = true;
                    return None;
                }
            }
        }
        self.queue.clone()
    }

    /// A call nobody waits for (klippy makes it on the reactor and goes
    /// on): queued to the thread, made in the order queued; no thread:
    /// made here
    pub fn spawn(&mut self, job: Job) {
        let job = match self.sender() {
            Some(tx) => match tx.put(job) {
                Ok(()) => return,
                Err(j) => j,
            },
            None => job,
        };
        job()
    }

    /// join(): the calls already queued are made, then the thread ends
    pub fn join(&mut self) {
        if let Some(q) = self.queue.take() {
            q.jobs.lock().unwrap().1 = true;
            q.cv.notify_all();
        }
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

impl Drop for Executor {
    fn drop(&mut self) {
        self.join();
    }
}

/// Executor.submit(fn): `job` in the executor's thread, the caller's
/// greenlet paused until its completion comes back. No queue (a failed
/// thread): made here, without a pause, as submit() after join()
pub fn submit<C: Root, T: Send + 'static>(c: &mut C, tx: Option<Sender>, job: impl FnOnce() -> T + Send + 'static) -> T {
    let Some(tx) = tx else { return job() };
    let r = c.reactor().clone();
    let comp = r.completion::<()>();
    let tok = r.async_token(&comp);
    let ah = r.async_handle();
    let slot: Arc<Mutex<Option<T>>> = Arc::new(Mutex::new(None));
    let slot2 = slot.clone();
    let wrapped: Job = Box::new(move || {
        let v = job();
        *slot2.lock().unwrap() = Some(v);
        ah.async_complete(&tok, ());
    });
    if let Err(j) = tx.put(wrapped) {
        // the thread is ending: the call here
        j();
        return slot.lock().unwrap().take().expect("the executor's result");
    }
    if let Err(e) = comp.wait(c, NEVER) {
        panic!("kiln-host: an aio_executor wait while pauses are disabled ({e})");
    }
    slot.lock().unwrap().take().expect("the executor's result")
}

impl Host {
    /// Blocking file calls may go to a thread: a live run, not its replay
    /// (batch mode and the replay keep klippy's calls where they are)
    pub fn io_in_thread(&self) -> bool {
        super::live_m::is_live(self) && !crate::live::replay::active()
    }

    /// One aio_executor call with blocking I/O in it: in a live run in the
    /// module's thread (`tx`); in batch mode and the live replay made here,
    /// then the completion wait (executor_wait), as before
    pub fn executor_run<T: Send + 'static>(&mut self, tx: impl FnOnce(&mut Host) -> Option<Sender>, job: impl FnOnce() -> T + Send + 'static) -> T {
        if !self.io_in_thread() {
            let v = job();
            self.executor_wait();
            return v;
        }
        let tx = tx(self);
        submit(self, tx, job)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::rc::Rc;

    struct Ctx {
        reactor: kiln_reactor::Reactor<Ctx>,
        ex: Executor,
        got: Vec<u32>,
        /// how long the reactor thread spent in submit() before it paused
        timer_late: f64,
    }

    impl Root for Ctx {
        fn reactor(&self) -> &kiln_reactor::Reactor<Ctx> {
            &self.reactor
        }
    }

    // Calls that take 0.3 s each in the thread: a timer due 20 ms later
    // runs while the first one is still made (on the reactor it would run
    // 0.28 s late or more); the caller gets the call's result; calls run
    // in order. (The limit leaves room for a loaded host under qemu)
    #[test]
    fn slow_call_does_not_block_the_reactor() {
        let reactor = kiln_reactor::Reactor::new(kiln_reactor::Clock::Live);
        let mut c = Ctx { reactor, ex: Executor::new("aio-test"), got: Vec::new(), timer_late: f64::NAN };
        let t0 = c.reactor.monotonic();
        c.reactor.register_timer(
            "work",
            Rc::new(|c: &mut Ctx, _| {
                for i in 0..3u32 {
                    let tx = c.ex.sender();
                    let v = submit(c, tx, move || {
                        std::thread::sleep(std::time::Duration::from_millis(300));
                        i * 10
                    });
                    c.got.push(v);
                }
                c.reactor.end();
                NEVER
            }),
            kiln_reactor::NOW,
        );
        c.reactor.register_timer(
            "next",
            Rc::new(move |c: &mut Ctx, _| {
                c.timer_late = c.reactor.monotonic() - (t0 + 0.02);
                NEVER
            }),
            t0 + 0.02,
        );
        kiln_reactor::Reactor::run(&mut c);
        assert_eq!(c.got, vec![0, 10, 20]);
        assert!(c.timer_late < 0.2, "the timer ran {} s late", c.timer_late);
        c.ex.join();
    }

    // join() makes the calls already queued, and later calls run inline
    #[test]
    fn no_thread_runs_inline() {
        let reactor = kiln_reactor::Reactor::new(kiln_reactor::Clock::Live);
        let mut c = Ctx { reactor, ex: Executor::new("aio-test2"), got: Vec::new(), timer_late: 0. };
        let v = submit(&mut c, None, || 7u32);
        assert_eq!(v, 7);
        c.ex.join();
    }

    /// spawn(): the caller goes on at once, the calls are made in the
    /// thread in the order queued, join() makes those still queued; with
    /// no thread a call is made here
    #[test]
    fn spawned_calls_keep_their_order() {
        let mut ex = Executor::new("aio-test3");
        let got: Arc<Mutex<Vec<(u32, bool)>>> = Arc::default();
        let gate = Arc::new((Mutex::new(false), Condvar::new()));
        let main = std::thread::current().id();
        let t0 = std::time::Instant::now();
        for i in 0..5u32 {
            let (got, gate) = (got.clone(), gate.clone());
            ex.spawn(Box::new(move || {
                if i == 0 {
                    // the first call waits until the caller queued them all
                    // (at most 2 s: made in the caller, it would hang)
                    let g = gate.0.lock().unwrap();
                    let _ = gate.1.wait_timeout_while(g, std::time::Duration::from_secs(2), |open| !*open).unwrap();
                }
                got.lock().unwrap().push((i, std::thread::current().id() == main));
            }));
        }
        assert!(t0.elapsed().as_secs_f64() < 0.5);
        assert!(got.lock().unwrap().is_empty());
        *gate.0.lock().unwrap() = true;
        gate.1.notify_all();
        ex.join();
        let order: Vec<(u32, bool)> = got.lock().unwrap().clone();
        assert_eq!(order, (0..5).map(|i| (i, false)).collect::<Vec<_>>());
        let got2 = got.clone();
        ex.failed = true;
        ex.spawn(Box::new(move || got2.lock().unwrap().push((9, std::thread::current().id() == main))));
        assert_eq!(got.lock().unwrap().last(), Some(&(9, true)));
    }
}
