//! klippy's reactor.py (`SelectReactor` / `PollReactor`) with real stackful
//! greenlets, one port for batch and live mode.
//!
//! Ported (each item names its Python):
//! - timers: `register_timer`, `unregister_timer`, `update_timer` (ignored
//!   while the timer runs), the timer list replaced on every change (a
//!   pass goes on over the list it started with), `_check_timers` with its
//!   dispatcher-switch return; `ReactorTimer.underlying_callback`
//! - `register_callback` (`ReactorCallback`), `completion`
//!   (`ReactorCompletion` with Kiln's try/finally around the pause),
//!   `mutex` (`ReactorMutex`: the lock handed to the first waiter),
//!   `assert_no_pause` / `verify_can_pause`, the idle and latency
//!   notifiers
//! - fds as `PollReactor`: poll() in registration order, timeout
//!   `int(math.ceil(timeout * 1000.))` ms, the dummy handler for an fd
//!   unregistered by an earlier event of the same poll, `set_fd_wake`,
//!   the rest of the events skipped after a switch
//! - the async queue (`register_async_callback`, `async_complete`) over a
//!   non-blocking pipe, usable from other threads ([`AsyncHandle`])
//! - greenlets as reactor.py makes them: `pause` (`_sys_pause` when the
//!   reactor is not running), a new dispatch greenlet per pause of the
//!   dispatcher or a cached one, `_end_greenlet`, `run`, `end`, `finalize`
//!   (abandoned greenlets' stacks are unmapped, their frames never run)
//!
//! The root handle. Every callback gets `&mut C`, the program's root
//! object (kiln-host's Host), and every pause takes it: a pause gives the
//! root to the greenlet that runs next and gets it back when it resumes.
//! The contract (docs/bleeding-edge.md, "Stage 6 R0"): no `&mut` to module
//! state and no RefCell borrow is held across a pause; [`guard`] counts the
//! borrows that must not be held, and a pause with one held panics.
//!
//! Clocks ([`Clock`]): live (CLOCK_MONOTONIC_RAW as chelper's
//! get_monotonic, poll() for real), batch (kiln-host's virtual clock:
//! [`VNOW`], [`ITER_TIME`] per dispatch iteration, a jump to the next
//! timer instead of a sleep, [`COMPLETION_ITERS`] iterations before an
//! async result is seen) and a scripted one for the oracle
//! (tools/edge-oracle/reactor-py).

pub mod greenlet;
pub mod guard;
pub mod scenario;
pub mod selftest;

use std::any::Any;
use std::cell::{Cell, RefCell};
use std::collections::VecDeque;
use std::rc::{Rc, Weak};
use std::sync::{Arc, Mutex as StdMutex};

use greenlet::{Context, Stack};

/// reactor.py `_NOW`
pub const NOW: f64 = 0.;
/// reactor.py `_NEVER`
pub const NEVER: f64 = 9999999999999999.;

/// Batch clock: the clock at the start (kiln-host's klippy:ready)
pub const VNOW: f64 = 1000.;
/// Batch clock: time one dispatch iteration takes
pub const ITER_TIME: f64 = 1e-6;
/// Batch clock: iterations before an async result is seen (0: the next)
pub const COMPLETION_ITERS: u32 = 1;

/// poll.h
pub const POLLIN: i16 = 0x001;
pub const POLLOUT: i16 = 0x004;
pub const POLLHUP: i16 = 0x010;
/// PollReactor `_READ` and `_WRITE`
const READ: i16 = POLLIN | POLLHUP;
const WRITE: i16 = POLLOUT;

/// reactor.py `ReactorError`
#[derive(Clone, Debug, PartialEq)]
pub struct ReactorError(pub String);

impl std::fmt::Display for ReactorError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

/// The program's root object: it owns the reactor handle.
pub trait Root: Sized + 'static {
    fn reactor(&self) -> &Reactor<Self>;
}

/// A greenlet (an index in the reactor's table; 0 is the main greenlet)
pub type Gid = usize;
pub const MAIN: Gid = 0;

/// How a timer is used, for a trace (live_replay.py's timer lines)
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TimerUse {
    /// register_timer
    Plain,
    /// register_callback's ReactorCallback timer
    Callback,
    /// a paused greenlet's resume timer (g.switch)
    Resume,
}

/// Observers of the dispatch loop (the live replay's trace; none in
/// normal runs)
pub struct Hooks<C> {
    /// a timer was registered: (registration count from 1, its use, the
    /// callback's name)
    pub registered: Option<Rc<dyn Fn(u64, TimerUse, &str)>>,
    /// a timer's callback is about to run: (its registration count, use,
    /// underlying_callback's name)
    pub run: Option<Rc<dyn Fn(&mut C, u64, TimerUse, &str)>>,
    /// a register_timer callback returned: (its registration count, name,
    /// the waketime) -> the waketime the timer gets (the replay's test of
    /// the tests: one ulp later)
    pub returned: Option<Rc<dyn Fn(u64, &str, f64) -> f64>>,
    /// after `_check_timers` and after `_dispatch_fd_events` returned (the
    /// eventtime they were called with)
    pub step: Option<Rc<dyn Fn(&mut C, f64)>>,
    /// replaces `_check_fd_activity(timeout)` with the root at hand: gets
    /// the timeout, `_next_timer` and the fds (registration order, poll
    /// flags); returns (fd, revents)
    pub poll: Option<ScriptPollFn<C>>,
}

/// A scripted `_check_fd_activity` (see Hooks::poll)
pub type ScriptPollFn<C> = Rc<dyn Fn(&mut C, f64, f64, &[(i32, i16)]) -> Vec<(i32, i16)>>;

impl<C> Default for Hooks<C> {
    fn default() -> Self {
        Hooks { registered: None, run: None, returned: None, step: None, poll: None }
    }
}

/// A timer callback: gets the root and the eventtime, returns the next
/// waketime
pub type TimerFn<C> = Rc<dyn Fn(&mut C, f64) -> f64>;
/// An fd callback
pub type FdFn<C> = Rc<dyn Fn(&mut C, f64)>;
/// set_idle_notifier's callback: (eventtime, start_busy_time) -> busy
pub type IdleFn<C> = Rc<dyn Fn(&mut C, f64, f64) -> bool>;
/// set_latency_notifier's callback: (eventtime, prev_eventtime, the
/// previous iteration's callbacks)
pub type LatencyFn<C> = Rc<dyn Fn(&mut C, f64, f64, &[Rc<str>])>;

enum TimerKind<C> {
    Call(TimerFn<C>),
    /// `g.switch` (a paused greenlet's wake timer)
    Switch(Gid),
}

/// reactor.py `ReactorTimer`
pub struct TimerObj<C> {
    waketime: Rc<Cell<f64>>,
    running: Cell<bool>,
    kind: TimerKind<C>,
    /// underlying_callback, as a name (the latency notifier's list)
    underlying: RefCell<Rc<str>>,
    /// its waketime is also written by its owner (see register_timer_cell)
    shared: bool,
    /// registration count (from 1) and use, for Hooks
    seq: Cell<u64>,
    usage: Cell<TimerUse>,
}

/// A timer handle (the ReactorTimer object klippy code keeps)
pub struct Timer<C>(Rc<TimerObj<C>>);

impl<C> Clone for Timer<C> {
    fn clone(&self) -> Self {
        Timer(self.0.clone())
    }
}

impl<C> PartialEq for Timer<C> {
    fn eq(&self, o: &Self) -> bool {
        Rc::ptr_eq(&self.0, &o.0)
    }
}

impl<C> Timer<C> {
    pub fn waketime(&self) -> f64 {
        self.0.waketime.get()
    }
    pub fn is_running(&self) -> bool {
        self.0.running.get()
    }
    /// The registration count (from 1)
    pub fn seq(&self) -> u64 {
        self.0.seq.get()
    }
    /// underlying_callback's name
    pub fn name(&self) -> String {
        self.0.underlying.borrow().to_string()
    }
}

/// reactor.py `ReactorFileHandler`
pub struct FdObj<C> {
    pub fd: i32,
    read_callback: FdFn<C>,
    write_callback: Option<FdFn<C>>,
    name: Rc<str>,
    /// the poll flags (PollReactor keeps them in its poll object)
    flags: Cell<i16>,
}

pub struct FdHandle<C>(Rc<FdObj<C>>);

impl<C> Clone for FdHandle<C> {
    fn clone(&self) -> Self {
        FdHandle(self.0.clone())
    }
}

impl<C> FdHandle<C> {
    pub fn fd(&self) -> i32 {
        self.0.fd
    }
}

/// What travels with a switch
#[derive(Clone, Copy, Debug, PartialEq)]
enum Val {
    None,
    Time(f64),
}

impl Val {
    fn time(self) -> f64 {
        match self {
            Val::Time(t) => t,
            // a greenlet resumed by a switch without a value (main's
            // g_next.switch()): reactor.py would get None
            Val::None => panic!("kiln-reactor: a switch without a time where one was expected"),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum GState {
    Fresh,
    Running,
    Suspended,
    Dead,
}

struct GSlot<C> {
    ctx: Context,
    stack: Option<Stack>,
    state: GState,
    /// ReactorGreenlet.timer
    timer: Option<Timer<C>>,
}

/// An item of the async queue: made by another thread, run by the reactor
enum AsyncItem<C> {
    /// register_async_callback: a ReactorCallback is made from it
    Callback(&'static str, Box<dyn FnOnce(&mut C, f64) + Send>, f64),
    /// async_complete: completion.complete(result)
    Complete(u64, Box<dyn Any + Send>),
}

struct AsyncShared<C> {
    /// (item, batch iterations left before it is seen)
    queue: StdMutex<VecDeque<(AsyncItem<C>, u32)>>,
    /// the pipe's write end (live and script clocks), -1 in batch
    pipe_w: std::sync::atomic::AtomicI32,
    /// batch: the countdown each item starts with
    delay: u32,
}

/// A handle other threads use: register_async_callback, async_complete
pub struct AsyncHandle<C>(Arc<AsyncShared<C>>);

// SAFETY: the queue's items are Send, the rest is atomics and a Mutex
unsafe impl<C> Send for AsyncHandle<C> {}
// SAFETY: as above
unsafe impl<C> Sync for AsyncHandle<C> {}

impl<C> Clone for AsyncHandle<C> {
    fn clone(&self) -> Self {
        AsyncHandle(self.0.clone())
    }
}

impl<C> AsyncHandle<C> {
    fn push(&self, item: AsyncItem<C>) {
        let d = self.0.delay;
        self.0.queue.lock().unwrap().push_back((item, d));
        let w = self.0.pipe_w.load(std::sync::atomic::Ordering::SeqCst);
        if w >= 0 {
            // os.write(self._pipe_fds[1], b'.'), errors ignored
            // SAFETY: a byte to our own pipe
            unsafe { libc::write(w, b".".as_ptr() as *const libc::c_void, 1) };
        }
    }

    /// register_async_callback(callback, waketime)
    pub fn register_async_callback(&self, name: &'static str, callback: impl FnOnce(&mut C, f64) + Send + 'static, waketime: f64) {
        self.push(AsyncItem::Callback(name, Box::new(callback), waketime));
    }

    /// async_complete(completion, result)
    pub fn async_complete<T: Send + 'static>(&self, token: &AsyncToken<T>, result: T) {
        self.push(AsyncItem::Complete(token.id, Box::new(result)));
    }
}

/// A completion other threads can complete (async_complete)
pub struct AsyncToken<T> {
    id: u64,
    _t: std::marker::PhantomData<fn(T)>,
}

impl<T> Clone for AsyncToken<T> {
    fn clone(&self) -> Self {
        AsyncToken { id: self.id, _t: std::marker::PhantomData }
    }
}

/// What the dispatch loop's fd and time come from
pub enum Clock {
    Live,
    Batch(BatchClock),
    Script(Box<dyn ScriptClock>),
}

/// The batch clock's state
pub struct BatchClock {
    pub now: f64,
    pub iter_time: f64,
    /// a batch run that would sleep with nothing set: klippy would wait
    /// forever
    pub stuck: bool,
}

/// A scripted clock (the oracle): monotonic and _check_fd_activity
/// replaced, as reactor_ref.py replaces them on klippy's reactor
pub trait ScriptClock {
    fn monotonic(&mut self) -> f64;
    /// `_check_fd_activity(timeout)`: fds in registration order with
    /// their poll flags; returns (fd, revents)
    fn check_fd_activity(&mut self, timeout: f64, fds: &[(i32, i16)], current: Gid) -> Vec<(i32, i16)>;
    /// `_sys_pause(waketime)`
    fn sys_pause(&mut self, waketime: f64) -> f64;
}

/// chelper's get_monotonic(): CLOCK_MONOTONIC_RAW in seconds
pub fn get_monotonic() -> f64 {
    let mut ts = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    // SAFETY: a valid timespec
    unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC_RAW, &mut ts) };
    ts.tv_sec as f64 + ts.tv_nsec as f64 * 0.000000001
}

/// PollReactor's poll timeout: int(math.ceil(timeout * 1000.))
pub fn poll_ms(timeout: f64) -> i32 {
    (timeout * 1000.).ceil() as i32
}

/// Counters (--stats)
#[derive(Clone, Copy, Debug, Default)]
pub struct Stats {
    pub iterations: u64,
    pub switches: u64,
    pub pauses: u64,
    pub timers_run: u64,
    pub fd_events: u64,
    pub greenlets: u64,
    pub batch_sleeps: u64,
}

struct Core<C> {
    process: bool,
    clock: Clock,
    // Timers
    timers: Rc<Vec<Timer<C>>>,
    next_timer: f64,
    /// waketimes of the shared-cell timers (written by their owners)
    cells: Vec<Rc<Cell<f64>>>,
    // Idle notifier
    start_busy_time: f64,
    idle_callback: Option<IdleFn<C>>,
    // Callbacks
    pipe_fds: Option<(i32, i32)>,
    /// batch: the async pipe is a virtual fd
    pipe_virtual: bool,
    asyncq: Arc<AsyncShared<C>>,
    /// completions async_complete can reach (by token id)
    async_completions: Vec<(u64, Rc<dyn AnyCompletion>)>,
    next_token: u64,
    // File descriptors (registration order, as the poll object's dict)
    fds: Vec<FdHandle<C>>,
    dummy: FdHandle<C>,
    // Greenlets
    g_dispatch: Option<Gid>,
    cached: Vec<Gid>,
    all: Vec<Gid>,
    prevent_pause_count: u32,
    greenlets: Vec<GSlot<C>>,
    current: Gid,
    transfer: Val,
    stack_size: usize,
    panic: Option<Box<dyn Any + Send>>,
    // Tracking of high latency
    latency_warning: f64,
    latency_callback: Option<LatencyFn<C>>,
    recent_eventtime: f64,
    recent_callbacks: Vec<Rc<str>>,
    // the oracle's wrong build: resumes forced to nest
    force_nesting: bool,
    paused_stack: Vec<Gid>,
    /// called after each _check_fd_activity (the script clock's r.end())
    poll_hook: Option<Rc<dyn Fn()>>,
    hooks: Rc<Hooks<C>>,
    timer_seq: u64,
    stats: Stats,
}

/// The reactor handle (cheap to clone; every clone is the same reactor)
pub struct Reactor<C: 'static>(Rc<RefCell<Core<C>>>);

impl<C> Clone for Reactor<C> {
    fn clone(&self) -> Self {
        Reactor(self.0.clone())
    }
}

/// reactor.py `ReactorCompletion`
pub struct Completion<T> {
    inner: Rc<CompInner<T>>,
}

impl<T> Clone for Completion<T> {
    fn clone(&self) -> Self {
        Completion { inner: self.inner.clone() }
    }
}

struct CompInner<T> {
    result: RefCell<Option<T>>,
    waiting: RefCell<Vec<Gid>>,
    /// update_timer(wait.timer, NOW) for a waiter
    wake: Rc<dyn Fn(Gid)>,
}

trait AnyCompletion {
    fn complete_any(&self, v: Box<dyn Any>);
}

impl<T: 'static> AnyCompletion for CompInner<T> {
    fn complete_any(&self, v: Box<dyn Any>) {
        let v = *v.downcast::<T>().expect("kiln-reactor: async_complete with another result type");
        complete_inner(self, v);
    }
}

fn complete_inner<T>(c: &CompInner<T>, result: T) {
    *c.result.borrow_mut() = Some(result);
    let waiting = c.waiting.borrow().clone();
    for g in waiting {
        (c.wake)(g);
    }
}

impl<T: Clone + 'static> Completion<T> {
    /// test()
    pub fn test(&self) -> bool {
        self.inner.result.borrow().is_some()
    }

    /// complete(result)
    pub fn complete(&self, result: T) {
        complete_inner(&self.inner, result);
    }

    /// The result, if complete
    pub fn result(&self) -> Option<T> {
        self.inner.result.borrow().clone()
    }

    /// wait(waketime) for code that reaches the root only through a pause
    /// function (kiln-motion's toolhead: drip_completion.wait): the same
    /// waiter list and pause as `wait`; None when the pause ended without
    /// a result
    pub fn wait_pausing<C: Root>(&self, r: &Reactor<C>, waketime: f64, pause: &mut dyn FnMut(f64) -> f64) -> Option<T> {
        if self.inner.result.borrow().is_none() {
            let g = r.current();
            self.inner.waiting.borrow_mut().push(g);
            pause(waketime);
            let mut w = self.inner.waiting.borrow_mut();
            if let Some(i) = w.iter().position(|&x| x == g) {
                w.remove(i);
            }
        }
        self.inner.result.borrow().clone()
    }

    /// wait(waketime, waketime_result): None is waketime_result (the
    /// pause ended without a result)
    pub fn wait<C: Root>(&self, c: &mut C, waketime: f64) -> Result<Option<T>, ReactorError> {
        if self.inner.result.borrow().is_none() {
            let r = c.reactor().clone();
            let g = r.current();
            self.inner.waiting.borrow_mut().push(g);
            // Kiln OS: removed also when pause() raises
            let res = pause(c, waketime);
            {
                let mut w = self.inner.waiting.borrow_mut();
                if let Some(i) = w.iter().position(|&x| x == g) {
                    w.remove(i);
                }
            }
            res?;
            if self.inner.result.borrow().is_none() {
                return Ok(None);
            }
        }
        Ok(self.inner.result.borrow().clone())
    }
}

/// reactor.py `ReactorMutex`
pub struct Mutex {
    inner: Rc<MutexInner>,
}

impl Clone for Mutex {
    fn clone(&self) -> Self {
        Mutex { inner: self.inner.clone() }
    }
}

struct MutexInner {
    is_locked: Cell<bool>,
    next_pending: Cell<bool>,
    queue: RefCell<VecDeque<Gid>>,
    wake: Rc<dyn Fn(Gid)>,
}

impl Mutex {
    /// test()
    pub fn test(&self) -> bool {
        self.inner.is_locked.get()
    }

    /// __enter__ (lock)
    pub fn lock<C: Root>(&self, c: &mut C) -> Result<(), ReactorError> {
        let m = &self.inner;
        if !m.is_locked.get() {
            m.is_locked.set(true);
            return Ok(());
        }
        let g = c.reactor().current();
        m.queue.borrow_mut().push_back(g);
        loop {
            // (an error leaves g queued, as reactor.py does)
            pause(c, NEVER)?;
            if m.next_pending.get() && m.queue.borrow().front() == Some(&g) {
                m.next_pending.set(false);
                m.queue.borrow_mut().pop_front();
                return Ok(());
            }
        }
    }

    /// __exit__ (unlock)
    pub fn unlock(&self) {
        let m = &self.inner;
        let first = m.queue.borrow().front().copied();
        match first {
            None => m.is_locked.set(false),
            Some(g) => {
                m.next_pending.set(true);
                (m.wake)(g);
            }
        }
    }

    /// The waiters, first first
    pub fn queue_len(&self) -> usize {
        self.inner.queue.borrow().len()
    }
}

/// assert_no_pause(): a guard that disables pauses while it lives
pub struct PreventPause<C: 'static>(Reactor<C>);

impl<C> Drop for PreventPause<C> {
    fn drop(&mut self) {
        self.0.0.borrow_mut().prevent_pause_count -= 1;
    }
}

impl<C: Root> Reactor<C> {
    /// SelectReactor.__init__ with the given clock
    pub fn new(clock: Clock) -> Reactor<C> {
        let pipe_virtual = matches!(clock, Clock::Batch(_));
        let dummy = FdHandle(Rc::new(FdObj {
            fd: -1,
            read_callback: Rc::new(|_: &mut C, _| {}),
            write_callback: Some(Rc::new(|_: &mut C, _| {})),
            name: "dummy".into(),
            flags: Cell::new(0),
        }));
        let main = GSlot { ctx: Context::new(), stack: None, state: GState::Running, timer: None };
        greenlet::install_guard_handler();
        let force_nesting = false;
        Reactor(Rc::new(RefCell::new(Core {
            process: false,
            clock,
            timers: Rc::new(Vec::new()),
            next_timer: NEVER,
            cells: Vec::new(),
            start_busy_time: 0.,
            idle_callback: None,
            pipe_fds: None,
            pipe_virtual,
            asyncq: Arc::new(AsyncShared {
                queue: StdMutex::new(VecDeque::new()),
                pipe_w: std::sync::atomic::AtomicI32::new(-1),
                delay: if pipe_virtual { COMPLETION_ITERS } else { 0 },
            }),
            async_completions: Vec::new(),
            next_token: 1,
            fds: Vec::new(),
            dummy,
            g_dispatch: None,
            cached: Vec::new(),
            all: Vec::new(),
            prevent_pause_count: 0,
            greenlets: vec![main],
            current: MAIN,
            transfer: Val::None,
            stack_size: greenlet::DEFAULT_STACK,
            panic: None,
            latency_warning: NEVER,
            latency_callback: None,
            recent_eventtime: 0.,
            recent_callbacks: Vec::new(),
            force_nesting,
            paused_stack: Vec::new(),
            poll_hook: None,
            hooks: Rc::new(Hooks::default()),
            timer_seq: 0,
            stats: Stats::default(),
        })))
    }

    /// A batch clock at VNOW
    pub fn batch() -> Reactor<C> {
        Self::new(Clock::Batch(BatchClock { now: VNOW, iter_time: ITER_TIME, stuck: false }))
    }

    /// The live clock
    pub fn live() -> Reactor<C> {
        Self::new(Clock::Live)
    }

    /// Stack size of the greenlets made from now on (default 512 KiB)
    pub fn set_stack_size(&self, size: usize) {
        self.0.borrow_mut().stack_size = size;
    }

    /// The oracle's wrong build: a paused greenlet resumes only when it is
    /// the last one paused (resumes nest, as kiln-host's old model)
    pub fn set_force_nesting(&self, on: bool) {
        self.0.borrow_mut().force_nesting = on;
    }

    /// A function called after every _check_fd_activity
    pub fn set_poll_hook(&self, f: Rc<dyn Fn()>) {
        self.0.borrow_mut().poll_hook = Some(f);
    }

    /// The registered fds and their poll flags now, in registration order
    /// (a scripted poll whose events register an fd: select() sees it in
    /// the same pass)
    pub fn fds_now(&self) -> Vec<(i32, i16)> {
        self.0.borrow().fds.iter().map(|h| (h.0.fd, h.0.flags.get())).collect()
    }

    /// Observers of the dispatch loop (the live replay)
    pub fn set_hooks(&self, hooks: Hooks<C>) {
        self.0.borrow_mut().hooks = Rc::new(hooks);
    }

    /// The async pipe's read end (None: not made yet, or virtual)
    pub fn pipe_read_fd(&self) -> Option<i32> {
        self.0.borrow().pipe_fds.map(|p| p.0).filter(|&fd| fd >= 0)
    }

    /// The most stack a greenlet has used (bytes: pages touched, mincore)
    pub fn stack_high_water(&self) -> usize {
        let core = self.0.borrow();
        core.greenlets.iter().filter_map(|g| g.stack.as_ref()).map(Stack::touched).max().unwrap_or(0)
    }

    pub fn stats(&self) -> Stats {
        self.0.borrow().stats
    }

    pub fn is_batch(&self) -> bool {
        matches!(self.0.borrow().clock, Clock::Batch(_))
    }

    /// The batch run would have slept forever (nothing set, nothing to
    /// read): the reactor ended
    pub fn batch_stuck(&self) -> bool {
        matches!(&self.0.borrow().clock, Clock::Batch(b) if b.stuck)
    }

    /// greenlet.getcurrent()
    pub fn current(&self) -> Gid {
        self.0.borrow().current
    }

    /// The dispatch greenlet (None while the reactor is not running)
    pub fn dispatch_greenlet(&self) -> Option<Gid> {
        self.0.borrow().g_dispatch
    }

    /// Greenlets made (reactor.py `_all_greenlets`, in order)
    pub fn all_greenlets(&self) -> Vec<Gid> {
        self.0.borrow().all.clone()
    }

    /// reactor.monotonic()
    pub fn monotonic(&self) -> f64 {
        let mut core = self.0.borrow_mut();
        match &mut core.clock {
            Clock::Live => get_monotonic(),
            Clock::Batch(b) => b.now,
            Clock::Script(s) => s.monotonic(),
        }
    }

    // ---- Timers ----

    /// update_timer(timer_handler, waketime)
    pub fn update_timer(&self, t: &Timer<C>, waketime: f64) {
        if t.0.running.get() {
            return;
        }
        t.0.waketime.set(waketime);
        let mut core = self.0.borrow_mut();
        core.next_timer = core.next_timer.min(waketime);
    }

    fn add_timer(&self, t: Timer<C>) {
        let hook = {
            let mut core = self.0.borrow_mut();
            let mut timers = (*core.timers).clone();
            timers.push(t.clone());
            core.timers = Rc::new(timers);
            let w = t.0.waketime.get();
            core.next_timer = core.next_timer.min(w);
            if t.0.shared {
                core.cells.push(t.0.waketime.clone());
            }
            core.timer_seq += 1;
            t.0.seq.set(core.timer_seq);
            core.hooks.registered.clone()
        };
        if let Some(f) = hook {
            f(t.0.seq.get(), t.0.usage.get(), &t.0.underlying.borrow());
        }
    }

    /// register_timer(callback, waketime); `name` is the callback's name
    /// (underlying_callback)
    pub fn register_timer(&self, name: &str, callback: TimerFn<C>, waketime: f64) -> Timer<C> {
        let t = Timer(Rc::new(TimerObj {
            waketime: Rc::new(Cell::new(waketime)),
            running: Cell::new(false),
            kind: TimerKind::Call(callback),
            underlying: RefCell::new(name.into()),
            shared: false,
            seq: Cell::new(0),
            usage: Cell::new(TimerUse::Plain),
        }));
        self.add_timer(t.clone());
        t
    }

    /// register_timer with the waketime in `cell`, which its owner also
    /// writes directly: every write is an update_timer (the reactor reads
    /// the cell where reactor.py reads `_next_timer`). For the planner's
    /// timers, whose wake times kiln-motion keeps.
    pub fn register_timer_cell(&self, name: &str, callback: TimerFn<C>, cell: Rc<Cell<f64>>) -> Timer<C> {
        let t = Timer(Rc::new(TimerObj {
            waketime: cell,
            running: Cell::new(false),
            kind: TimerKind::Call(callback),
            underlying: RefCell::new(name.into()),
            shared: true,
            seq: Cell::new(0),
            usage: Cell::new(TimerUse::Plain),
        }));
        self.add_timer(t.clone());
        t
    }

    fn register_switch_timer(&self, g: Gid, waketime: f64) -> Timer<C> {
        let t = Timer(Rc::new(TimerObj {
            waketime: Rc::new(Cell::new(waketime)),
            running: Cell::new(false),
            kind: TimerKind::Switch(g),
            underlying: RefCell::new("switch".into()),
            shared: false,
            seq: Cell::new(0),
            usage: Cell::new(TimerUse::Resume),
        }));
        self.add_timer(t.clone());
        t
    }

    /// unregister_timer(timer_handler)
    pub fn unregister_timer(&self, t: &Timer<C>) {
        t.0.waketime.set(NEVER);
        let mut core = self.0.borrow_mut();
        let mut timers = (*core.timers).clone();
        let i = timers
            .iter()
            .position(|x| x == t)
            .unwrap_or_else(|| panic!("kiln-reactor: unregister_timer of a timer not registered (ValueError)"));
        timers.remove(i);
        core.timers = Rc::new(timers);
        if t.0.shared {
            let cell = t.0.waketime.clone();
            core.cells.retain(|c| !Rc::ptr_eq(c, &cell));
        }
    }

    /// Move the timer `seq` to list index `index` (after it is removed
    /// from its place). For the live replay only: a timer klippy
    /// registered at a point kiln-host can't reproduce (the config load's
    /// pause) gets the list place klippy's has; the list order decides
    /// which due timers run in one pass.
    pub fn move_timer(&self, seq: u64, index: usize) {
        let mut core = self.0.borrow_mut();
        let mut timers = (*core.timers).clone();
        let Some(i) = timers.iter().position(|t| t.0.seq.get() == seq) else { return };
        let t = timers.remove(i);
        timers.insert(index.min(timers.len()), t);
        core.timers = Rc::new(timers);
    }

    /// The registered timers, in list order
    pub fn timers(&self) -> Vec<Timer<C>> {
        (*self.0.borrow().timers).clone()
    }

    /// `_next_timer` with the shared cells' waketimes
    fn next_timer(core: &Core<C>) -> f64 {
        core.cells.iter().fold(core.next_timer, |a, c| a.min(c.get()))
    }

    // ---- Idle notifier ----

    /// set_idle_notifier(callback)
    pub fn set_idle_notifier(&self, callback: IdleFn<C>) {
        self.0.borrow_mut().idle_callback = Some(callback);
    }

    // ---- Callbacks and completions ----

    fn wake_fn(&self) -> Rc<dyn Fn(Gid)> {
        let weak: Weak<RefCell<Core<C>>> = Rc::downgrade(&self.0);
        Rc::new(move |g: Gid| {
            let Some(core) = weak.upgrade() else { return };
            let timer = core.borrow().greenlets.get(g).and_then(|s| s.timer.clone());
            if let Some(t) = timer {
                Reactor(core).update_timer(&t, NOW);
            }
        })
    }

    /// completion()
    pub fn completion<T: Clone + 'static>(&self) -> Completion<T> {
        Completion {
            inner: Rc::new(CompInner { result: RefCell::new(None), waiting: RefCell::new(Vec::new()), wake: self.wake_fn() }),
        }
    }

    /// A token other threads can complete this completion with
    pub fn async_token<T: Clone + 'static>(&self, comp: &Completion<T>) -> AsyncToken<T> {
        let mut core = self.0.borrow_mut();
        let id = core.next_token;
        core.next_token += 1;
        core.async_completions.push((id, comp.inner.clone() as Rc<dyn AnyCompletion>));
        AsyncToken { id, _t: std::marker::PhantomData }
    }

    /// register_callback(callback, waketime): a ReactorCallback (its own
    /// timer, unregistered when it runs; the result completes the
    /// completion returned)
    pub fn register_callback<T: Clone + 'static>(
        &self,
        name: &str,
        callback: impl FnOnce(&mut C, f64) -> T + 'static,
        waketime: f64,
    ) -> Completion<T> {
        let completion = self.completion::<T>();
        let cb: RefCell<Option<Box<dyn FnOnce(&mut C, f64) -> T>>> = RefCell::new(Some(Box::new(callback)));
        let comp2 = completion.clone();
        let me: Rc<RefCell<Option<Timer<C>>>> = Rc::new(RefCell::new(None));
        let me2 = me.clone();
        // ReactorCallback.invoke
        let invoke: TimerFn<C> = Rc::new(move |c: &mut C, eventtime: f64| {
            let r = c.reactor().clone();
            let t = me2.borrow_mut().take().expect("ReactorCallback invoked twice");
            r.unregister_timer(&t);
            let f = cb.borrow_mut().take().expect("ReactorCallback invoked twice");
            let res = f(c, eventtime);
            comp2.complete(res);
            NEVER
        });
        let t = Timer(Rc::new(TimerObj {
            waketime: Rc::new(Cell::new(waketime)),
            running: Cell::new(false),
            kind: TimerKind::Call(invoke),
            underlying: RefCell::new(name.into()),
            shared: false,
            seq: Cell::new(0),
            usage: Cell::new(TimerUse::Callback),
        }));
        self.add_timer(t.clone());
        *me.borrow_mut() = Some(t);
        completion
    }

    /// The handle for other threads (register_async_callback,
    /// async_complete)
    pub fn async_handle(&self) -> AsyncHandle<C> {
        AsyncHandle(self.0.borrow().asyncq.clone())
    }

    /// register_async_callback(callback, waketime) from the reactor's own
    /// thread (the batch model's aio executor)
    pub fn register_async_callback(&self, name: &'static str, callback: impl FnOnce(&mut C, f64) + Send + 'static, waketime: f64) {
        self.async_handle().register_async_callback(name, callback, waketime);
    }

    /// async_complete(completion, result) from the reactor's own thread
    pub fn async_complete<T: Clone + Send + 'static>(&self, comp: &Completion<T>, result: T) {
        let tok = self.async_token(comp);
        self.async_handle().async_complete(&tok, result);
    }

    /// _got_pipe_signal(eventtime)
    fn got_pipe_signal(c: &mut C, _eventtime: f64) {
        let r = c.reactor().clone();
        let (pipe_r, virt, q) = {
            let core = r.0.borrow();
            (core.pipe_fds.map(|p| p.0), core.pipe_virtual, core.asyncq.clone())
        };
        if let Some(fd) = pipe_r
            && !virt
        {
            let mut buf = [0u8; 4096];
            // os.read(self._pipe_fds[0], 4096), errors ignored
            // SAFETY: our non-blocking pipe, a stack buffer
            unsafe { libc::read(fd, buf.as_mut_ptr() as *mut libc::c_void, buf.len()) };
        }
        loop {
            let item = {
                let mut qq = q.queue.lock().unwrap();
                // batch: only the items whose time has come
                if virt && qq.front().is_some_and(|(_, n)| *n > 0) {
                    None
                } else {
                    qq.pop_front().map(|(i, _)| i)
                }
            };
            let Some(item) = item else { break };
            match item {
                AsyncItem::Callback(name, f, waketime) => {
                    r.register_callback(name, f, waketime);
                }
                AsyncItem::Complete(id, v) => {
                    let comp = {
                        let core = r.0.borrow();
                        core.async_completions.iter().find(|(i, _)| *i == id).map(|(_, c)| c.clone())
                    };
                    {
                        let mut core = r.0.borrow_mut();
                        core.async_completions.retain(|(i, _)| *i != id);
                    }
                    if let Some(comp) = comp {
                        comp.complete_any(v);
                    }
                }
            }
        }
    }

    /// _setup_async_callbacks() (reactor.py does it in run(); a host that
    /// registers fds before run() calls it first, so the pipe comes first
    /// in the poll order as in klippy)
    pub fn setup_async_callbacks(&self) {
        if self.0.borrow().pipe_fds.is_some() {
            return;
        }
        let virt = self.0.borrow().pipe_virtual;
        let fds = if virt {
            (-2, -3)
        } else {
            let mut p = [0i32; 2];
            // SAFETY: a pipe, both ends non-blocking (util.set_nonblock)
            unsafe {
                if libc::pipe2(p.as_mut_ptr(), libc::O_CLOEXEC) != 0 {
                    panic!("kiln-reactor: pipe: {}", std::io::Error::last_os_error());
                }
                for fd in p {
                    let fl = libc::fcntl(fd, libc::F_GETFL);
                    libc::fcntl(fd, libc::F_SETFL, fl | libc::O_NONBLOCK);
                }
            }
            (p[0], p[1])
        };
        {
            let core = self.0.borrow();
            core.asyncq.pipe_w.store(if virt { -1 } else { fds.1 }, std::sync::atomic::Ordering::SeqCst);
        }
        self.0.borrow_mut().pipe_fds = Some(fds);
        self.register_fd("_got_pipe_signal", fds.0, Rc::new(Self::got_pipe_signal), None);
    }

    // ---- Greenlets ----

    /// pause(waketime): Err when pauses are disabled (assert_no_pause)
    pub fn pause(c: &mut C, waketime: f64) -> Result<f64, ReactorError> {
        pause(c, waketime)
    }

    /// _sys_pause(waketime)
    fn sys_pause(&self, waketime: f64) -> f64 {
        let mut core = self.0.borrow_mut();
        match &mut core.clock {
            Clock::Live => {
                let delay = waketime - get_monotonic();
                if delay > 0. {
                    std::thread::sleep(std::time::Duration::from_secs_f64(delay));
                }
                get_monotonic()
            }
            Clock::Batch(b) => {
                if waketime >= NEVER {
                    panic!("kiln-reactor: a pause until NEVER while the reactor is not running");
                }
                if waketime > b.now {
                    b.now = waketime;
                }
                b.now
            }
            Clock::Script(s) => s.sys_pause(waketime),
        }
    }

    /// _end_greenlet(g_old)
    fn end_greenlet(c: &mut C, g_old: Gid) {
        let r = c.reactor().clone();
        let t = r.0.borrow_mut().greenlets[g_old].timer.take();
        if let Some(t) = t {
            r.unregister_timer(&t);
        }
        // Cache this greenlet for later use
        let g_dispatch = {
            let mut core = r.0.borrow_mut();
            core.cached.push(g_old);
            core.g_dispatch.expect("a dispatch greenlet")
        };
        // Switch to _check_timers (via g_old.timer.callback return)
        switch(c, g_dispatch, Val::Time(NEVER));
        // This greenlet reactivated from pause() - return to main dispatch
        // loop
        r.0.borrow_mut().g_dispatch = Some(g_old);
    }

    /// assert_no_pause()
    pub fn assert_no_pause(&self) -> PreventPause<C> {
        self.0.borrow_mut().prevent_pause_count += 1;
        PreventPause(self.clone())
    }

    /// verify_can_pause()
    pub fn verify_can_pause(&self) -> Result<(), ReactorError> {
        if self.0.borrow().prevent_pause_count != 0 {
            return Err(ReactorError("Internal error - reactor pause disabled".into()));
        }
        Ok(())
    }

    // ---- Mutexes ----

    /// mutex(is_locked)
    pub fn mutex(&self, is_locked: bool) -> Mutex {
        Mutex {
            inner: Rc::new(MutexInner {
                is_locked: Cell::new(is_locked),
                next_pending: Cell::new(false),
                queue: RefCell::new(VecDeque::new()),
                wake: self.wake_fn(),
            }),
        }
    }

    // ---- File descriptors (PollReactor) ----

    /// register_fd(fd, read_callback, write_callback)
    pub fn register_fd(&self, name: &str, fd: i32, read_callback: FdFn<C>, write_callback: Option<FdFn<C>>) -> FdHandle<C> {
        let h = FdHandle(Rc::new(FdObj { fd, read_callback, write_callback, name: name.into(), flags: Cell::new(POLLIN | POLLHUP) }));
        let mut core = self.0.borrow_mut();
        // self._fds[fd] = file_handler: an fd already there keeps its place
        match core.fds.iter().position(|x| x.0.fd == fd) {
            Some(i) => core.fds[i] = h.clone(),
            None => core.fds.push(h.clone()),
        }
        h
    }

    /// unregister_fd(file_handler)
    pub fn unregister_fd(&self, h: &FdHandle<C>) {
        let mut core = self.0.borrow_mut();
        let i = core
            .fds
            .iter()
            .position(|x| x.0.fd == h.0.fd)
            .unwrap_or_else(|| panic!("kiln-reactor: unregister_fd of fd {} not registered (KeyError)", h.0.fd));
        core.fds.remove(i);
    }

    /// set_fd_wake(file_handler, is_readable, is_writeable)
    pub fn set_fd_wake(&self, h: &FdHandle<C>, is_readable: bool, is_writeable: bool) {
        let mut flags = POLLHUP;
        if is_readable {
            flags |= POLLIN;
        }
        if is_writeable {
            flags |= POLLOUT;
        }
        let core = self.0.borrow();
        match core.fds.iter().find(|x| x.0.fd == h.0.fd) {
            Some(x) => x.0.flags.set(flags),
            None => panic!("kiln-reactor: set_fd_wake of fd {} not registered", h.0.fd),
        }
    }

    /// _check_fd_activity(timeout)
    fn check_fd_activity(&self, timeout: f64) -> Vec<(i32, i16)> {
        let mut core = self.0.borrow_mut();
        let fds: Vec<(i32, i16)> = core.fds.iter().map(|h| (h.0.fd, h.0.flags.get())).collect();
        let next_timer = Self::next_timer(&core);
        let (pipe_virtual, pipe_r, q) = (core.pipe_virtual, core.pipe_fds.map(|p| p.0), core.asyncq.clone());
        core.stats.iterations += 1;
        let g = core.current;
        match &mut core.clock {
            Clock::Live => return poll_fds(&fds, poll_ms(timeout)),
            Clock::Script(s) => return s.check_fd_activity(timeout, &fds, g),
            Clock::Batch(_) => {}
        }
        // batch: the real fds (a G-code file: always readable), no wait
        let real: Vec<(i32, i16)> = fds.iter().copied().filter(|(fd, _)| *fd >= 0).collect();
        let got = if real.is_empty() { Vec::new() } else { poll_fds(&real, 0) };
        // the async pipe: ready when an item's countdown ran out
        let (pipe_ready, pending) = if pipe_virtual {
            let mut qq = q.queue.lock().unwrap();
            let ready = qq.iter().any(|(_, n)| *n == 0);
            for (_, n) in qq.iter_mut() {
                if *n > 0 {
                    *n -= 1;
                }
            }
            (ready, !qq.is_empty())
        } else {
            (false, false)
        };
        let mut out = Vec::new();
        for &(fd, flags) in &fds {
            if pipe_virtual && Some(fd) == pipe_r {
                if pipe_ready && flags & POLLIN != 0 {
                    out.push((fd, POLLIN));
                }
            } else if let Some(&(_, ev)) = got.iter().find(|(f, _)| *f == fd) {
                out.push((fd, ev));
            }
        }
        // the reactor would sleep: the clock jumps to the next timer
        let sleep = out.is_empty() && timeout > 0. && !pending;
        if sleep {
            core.stats.batch_sleeps += 1;
        }
        let Clock::Batch(b) = &mut core.clock else { unreachable!() };
        if sleep {
            if next_timer >= NEVER {
                b.stuck = true;
            } else if next_timer > b.now {
                b.now = next_timer;
            }
        }
        b.now += b.iter_time;
        if b.stuck {
            core.process = false;
        }
        out
    }

    // ---- Main loop ----

    /// run()
    pub fn run(c: &mut C) {
        let r = c.reactor().clone();
        r.setup_async_callbacks();
        {
            let now = r.monotonic();
            let mut core = r.0.borrow_mut();
            core.process = true;
            core.prevent_pause_count = 0;
            core.recent_eventtime = now;
            core.start_busy_time = now;
            core.recent_callbacks.clear();
        }
        loop {
            if !r.0.borrow().process {
                break;
            }
            // Create new greenlet to dispatch timers and events
            let g_next = r.new_greenlet();
            {
                let mut core = r.0.borrow_mut();
                core.all.push(g_next);
                core.g_dispatch = Some(g_next);
            }
            switch(c, g_next, Val::None);
            // Control returns here on end() request or switch from pause()
            let p = r.0.borrow_mut().panic.take();
            if let Some(p) = p {
                r.0.borrow_mut().g_dispatch = None;
                std::panic::resume_unwind(p);
            }
        }
        let mut core = r.0.borrow_mut();
        core.g_dispatch = None;
        core.recent_callbacks.clear();
    }

    /// end()
    pub fn end(&self) {
        self.0.borrow_mut().process = false;
    }

    /// The reactor runs (run() and no end() yet)
    pub fn is_running(&self) -> bool {
        self.0.borrow().process
    }

    /// finalize(): the greenlets are dropped without running their frames
    /// (reactor.py throws GreenletExit into them; nothing in klippy's
    /// batch or live paths catches it); the pipe is closed
    pub fn finalize(&self) {
        let mut core = self.0.borrow_mut();
        core.g_dispatch = None;
        core.cached.clear();
        let all = std::mem::take(&mut core.all);
        for g in all {
            let slot = &mut core.greenlets[g];
            assert!(slot.state != GState::Running, "finalize from a greenlet");
            slot.state = GState::Dead;
            slot.timer = None;
            slot.stack = None;
        }
        if let Some((a, b)) = core.pipe_fds.take()
            && a >= 0
        {
            // SAFETY: our pipe
            unsafe {
                libc::close(a);
                libc::close(b);
            }
            core.asyncq.pipe_w.store(-1, std::sync::atomic::Ordering::SeqCst);
        }
    }

    fn new_greenlet(&self) -> Gid {
        let mut core = self.0.borrow_mut();
        let size = core.stack_size;
        let stack = Stack::new(size).unwrap_or_else(|e| panic!("kiln-reactor: greenlet stack ({size} bytes): {e}"));
        let ctx = Context::new();
        // SAFETY: a fresh context on our own stack
        unsafe { greenlet::prepare(&ctx, &stack) }.unwrap_or_else(|e| panic!("kiln-reactor: makecontext: {e}"));
        core.greenlets.push(GSlot { ctx, stack: Some(stack), state: GState::Fresh, timer: None });
        core.stats.greenlets += 1;
        core.greenlets.len() - 1
    }

    /// set_latency_notifier(latency, callback)
    pub fn set_latency_notifier(&self, latency: f64, callback: LatencyFn<C>) {
        let mut core = self.0.borrow_mut();
        core.latency_warning = latency;
        core.latency_callback = Some(callback);
    }
}

/// reactor.pause(waketime) for the root `c`
pub fn pause<C: Root>(c: &mut C, waketime: f64) -> Result<f64, ReactorError> {
    let r = c.reactor().clone();
    let (g_dispatch, prevent, g) = {
        let core = r.0.borrow();
        (core.g_dispatch, core.prevent_pause_count, core.current)
    };
    let Some(g_dispatch) = g_dispatch else {
        // The reactor is not running - use a system pause instead
        return Ok(r.sys_pause(waketime));
    };
    if prevent != 0 {
        r.verify_can_pause()?;
    }
    guard::check_pause();
    {
        let mut core = r.0.borrow_mut();
        core.stats.pauses += 1;
        if core.force_nesting {
            core.paused_stack.push(g);
        }
    }
    // Determine if this greenlet is the main dispatch greenlet
    if g != g_dispatch {
        // This greenlet has called pause() before and has a timer setup,
        // so switch to _check_timers (via g.timer.callback return)
        let v = switch(c, g_dispatch, Val::Time(waketime));
        return Ok(v.time());
    }
    // Pausing the dispatch greenlet - setup timer to resume this greenlet
    let t = r.register_switch_timer(g, waketime);
    let next = {
        let mut core = r.0.borrow_mut();
        if let Some(last) = core.recent_callbacks.last().cloned() {
            *t.0.underlying.borrow_mut() = last;
        }
        core.greenlets[g].timer = Some(t);
        core.next_timer = NOW;
        core.cached.pop()
    };
    let v = match next {
        // Switch to _end_greenlet to activate cached dispatch greenlet
        Some(g_next) => switch(c, g_next, Val::None),
        // No cached greenlets, switch to run() to create new dispatcher
        None => switch(c, MAIN, Val::None),
    };
    // This greenlet activated from g.timer.callback (via _check_timers)
    Ok(v.time())
}

/// assert_no_pause() for the root's reactor
pub fn assert_no_pause<C: Root>(c: &C) -> PreventPause<C> {
    c.reactor().assert_no_pause()
}

fn poll_fds(fds: &[(i32, i16)], ms: i32) -> Vec<(i32, i16)> {
    let mut p: Vec<libc::pollfd> = fds.iter().map(|&(fd, ev)| libc::pollfd { fd, events: ev, revents: 0 }).collect();
    // SAFETY: a valid pollfd array
    let n = unsafe { libc::poll(p.as_mut_ptr(), p.len() as libc::nfds_t, ms) };
    if n <= 0 {
        return Vec::new();
    }
    p.iter().filter(|x| x.revents != 0).map(|x| (x.fd, x.revents)).collect()
}

/// greenlet.switch: run `target` (start it if fresh), give it `val`;
/// returns the value of the switch that resumes the caller
fn switch<C: Root>(c: &mut C, target: Gid, val: Val) -> Val {
    let r = c.reactor().clone();
    let (from_ctx, to_ctx, fresh) = {
        let mut core = r.0.borrow_mut();
        let from = core.current;
        assert_ne!(from, target, "kiln-reactor: a greenlet switched to itself");
        let st = core.greenlets[target].state;
        assert!(
            st == GState::Fresh || st == GState::Suspended,
            "kiln-reactor: switch to greenlet {target} in state {st:?}"
        );
        if core.greenlets[from].state == GState::Running {
            core.greenlets[from].state = GState::Suspended;
        }
        core.greenlets[target].state = GState::Running;
        core.current = target;
        core.transfer = val;
        core.stats.switches += 1;
        if core.force_nesting {
            core.paused_stack.retain(|&x| x != target);
        }
        (core.greenlets[from].ctx.ptr(), core.greenlets[target].ctx.ptr(), st == GState::Fresh)
    };
    if fresh {
        greenlet::set_start(greenlet_entry::<C>, c as *mut C as *mut ());
    }
    // SAFETY: both contexts are the reactor's; the target's stack stays
    // mapped until finalize, which never runs on a greenlet
    unsafe { greenlet::swap(from_ctx, to_ctx) };
    // resumed by someone's switch to us
    let mut core = r.0.borrow_mut();
    std::mem::replace(&mut core.transfer, Val::None)
}

/// A dispatch greenlet's function (ReactorGreenlet(run=_dispatch_loop)):
/// on its end (or a panic) it switches to main for good.
unsafe fn greenlet_entry<C: Root>(arg: *mut ()) {
    // SAFETY: the root passed by the first switch to this greenlet; the
    // switching greenlet is suspended in switch() and does not touch it
    // until it resumes
    let c = unsafe { &mut *(arg as *mut C) };
    let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| dispatch_loop(c)));
    let r = c.reactor().clone();
    {
        let mut core = r.0.borrow_mut();
        let me = core.current;
        core.greenlets[me].state = GState::Dead;
        if let Err(p) = res {
            core.panic = Some(p);
            core.process = false;
        }
    }
    // greenlet.py: the parent (main, which made every dispatcher) gets
    // control when run returns
    switch(c, MAIN, Val::None);
    unreachable!("kiln-reactor: a finished greenlet resumed");
}

/// _check_timers(eventtime)
fn check_timers<C: Root>(c: &mut C, r: &Reactor<C>, eventtime: f64) {
    let (timers, g_dispatch, force_nesting) = {
        let mut core = r.0.borrow_mut();
        core.next_timer = NEVER;
        (core.timers.clone(), core.g_dispatch, core.force_nesting)
    };
    for t in timers.iter() {
        let mut waketime = t.0.waketime.get();
        if eventtime >= waketime {
            if force_nesting
                && let TimerKind::Switch(g) = t.0.kind
            {
                let last = r.0.borrow().paused_stack.last().copied();
                if last.is_some() && last != Some(g) {
                    // the wrong build: only the last paused greenlet may
                    // resume
                    let mut core = r.0.borrow_mut();
                    core.next_timer = core.next_timer.min(waketime);
                    continue;
                }
            }
            t.0.waketime.set(NEVER);
            t.0.running.set(true);
            let hook = {
                let mut core = r.0.borrow_mut();
                let u = t.0.underlying.borrow().clone();
                core.recent_callbacks.push(u);
                core.stats.timers_run += 1;
                core.hooks.run.clone()
            };
            if let Some(f) = hook {
                let u = t.0.underlying.borrow().clone();
                f(c, t.0.seq.get(), t.0.usage.get(), &u);
            }
            waketime = match &t.0.kind {
                TimerKind::Call(f) => {
                    let f = f.clone();
                    let w = f(c, eventtime);
                    let ret = r.0.borrow().hooks.returned.clone();
                    match ret {
                        Some(h) if t.0.usage.get() == TimerUse::Plain => h(t.0.seq.get(), &t.0.underlying.borrow(), w),
                        _ => w,
                    }
                }
                TimerKind::Switch(g) => switch(c, *g, Val::Time(eventtime)).time(),
            };
            t.0.waketime.set(waketime);
            t.0.running.set(false);
            let now_dispatch = r.0.borrow().g_dispatch;
            if g_dispatch != now_dispatch {
                {
                    let mut core = r.0.borrow_mut();
                    core.next_timer = core.next_timer.min(waketime);
                }
                Reactor::end_greenlet(c, g_dispatch.expect("dispatch greenlet"));
                return;
            }
        }
        let mut core = r.0.borrow_mut();
        core.next_timer = core.next_timer.min(waketime);
    }
}

/// _calc_sleep_time(eventtime)
fn calc_sleep_time<C: Root>(c: &mut C, r: &Reactor<C>, eventtime: f64) -> f64 {
    let (cb, sbt) = {
        let mut core = r.0.borrow_mut();
        core.recent_callbacks.push("idle".into());
        core.prevent_pause_count += 1;
        (core.idle_callback.clone(), core.start_busy_time)
    };
    let busy = match cb {
        Some(f) => f(c, eventtime, sbt),
        None => false,
    };
    let mut core = r.0.borrow_mut();
    core.prevent_pause_count -= 1;
    if busy {
        return 0.;
    }
    let next = Reactor::next_timer(&core);
    py_min(1., py_max(0.001, next - eventtime))
}

/// Python's min/max of two floats (the first unless the second is
/// strictly smaller/greater)
fn py_min(a: f64, b: f64) -> f64 {
    if b < a { b } else { a }
}
fn py_max(a: f64, b: f64) -> f64 {
    if b > a { b } else { a }
}

/// _dispatch_fd_events(eventtime, hdls): true if a handler switched
fn dispatch_fd_events<C: Root>(c: &mut C, r: &Reactor<C>, eventtime: f64, hdls: &[(i32, i16)]) -> bool {
    let g_dispatch = r.0.borrow().g_dispatch;
    for &(fd, event) in hdls {
        let hdl = {
            let mut core = r.0.borrow_mut();
            core.stats.fd_events += 1;
            core.fds.iter().find(|h| h.0.fd == fd).cloned().unwrap_or_else(|| core.dummy.clone())
        };
        if event & READ != 0 {
            r.0.borrow_mut().recent_callbacks.push(hdl.0.name.clone());
            let f = hdl.0.read_callback.clone();
            f(c, eventtime);
            if g_dispatch != r.0.borrow().g_dispatch {
                Reactor::end_greenlet(c, g_dispatch.expect("dispatch greenlet"));
                return true;
            }
        }
        if event & WRITE != 0 {
            r.0.borrow_mut().recent_callbacks.push(hdl.0.name.clone());
            let f = hdl.0.write_callback.clone().unwrap_or_else(|| panic!("kiln-reactor: fd {fd} writable without a write callback (TypeError)"));
            f(c, eventtime);
            if g_dispatch != r.0.borrow().g_dispatch {
                Reactor::end_greenlet(c, g_dispatch.expect("dispatch greenlet"));
                return true;
            }
        }
    }
    false
}

/// _dispatch_latency_callback(eventtime, prev_eventtime)
fn dispatch_latency_callback<C: Root>(c: &mut C, r: &Reactor<C>, eventtime: f64, prev_eventtime: f64) {
    let (cb, prev_cbs) = {
        let mut core = r.0.borrow_mut();
        let prev = std::mem::replace(&mut core.recent_callbacks, vec!["latency".into()]);
        core.prevent_pause_count += 1;
        (core.latency_callback.clone(), prev)
    };
    if let Some(f) = cb {
        f(c, eventtime, prev_eventtime, &prev_cbs);
    }
    r.0.borrow_mut().prevent_pause_count -= 1;
}

/// Hooks::step
fn step_hook<C: Root>(c: &mut C, r: &Reactor<C>, eventtime: f64) {
    let f = r.0.borrow().hooks.step.clone();
    if let Some(f) = f {
        f(c, eventtime);
    }
}

/// _dispatch_loop()
fn dispatch_loop<C: Root>(c: &mut C) {
    let r = c.reactor().clone();
    let mut eventtime = 0.;
    let mut busy = true;
    while r.0.borrow().process {
        // Check if can sleep
        let mut timeout = 0.;
        if !busy {
            timeout = calc_sleep_time(c, &r, eventtime);
        }
        // Check for file activity
        let script = r.0.borrow().hooks.poll.clone();
        let hdls = match script {
            Some(f) => {
                let (fds, next) = {
                    let mut core = r.0.borrow_mut();
                    core.stats.iterations += 1;
                    let fds: Vec<(i32, i16)> = core.fds.iter().map(|h| (h.0.fd, h.0.flags.get())).collect();
                    (fds, Reactor::next_timer(&core))
                };
                f(c, timeout, next, &fds)
            }
            None => r.check_fd_activity(timeout),
        };
        let hook = r.0.borrow().poll_hook.clone();
        if let Some(h) = hook {
            h();
        }
        eventtime = r.monotonic();
        let (latency_warning, prev_etime) = {
            let mut core = r.0.borrow_mut();
            if timeout != 0. {
                core.start_busy_time = eventtime;
            }
            let prev = core.recent_eventtime;
            core.recent_eventtime = eventtime;
            (core.latency_warning, prev)
        };
        busy = false;
        // Check for high latency
        if timeout == 0. && eventtime - prev_etime >= latency_warning {
            busy = true;
            dispatch_latency_callback(c, &r, eventtime, prev_etime);
        } else {
            r.0.borrow_mut().recent_callbacks.clear();
        }
        // Dispatch file events
        if !hdls.is_empty() {
            busy = true;
            let switched = dispatch_fd_events(c, &r, eventtime, &hdls);
            step_hook(c, &r, eventtime);
            if switched {
                continue;
            }
        }
        // Dispatch pending timers
        let next = Reactor::next_timer(&r.0.borrow());
        if eventtime >= next {
            busy = true;
            check_timers(c, &r, eventtime);
            step_hook(c, &r, eventtime);
        }
    }
}
