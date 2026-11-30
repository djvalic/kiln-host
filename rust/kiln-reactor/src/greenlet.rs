//! Stackful greenlets: one glibc ucontext per greenlet (csrc/kiln_greenlet.c),
//! stacks mmap'd with a guard page below them.
//!
//! What greenlet.py gives reactor.py: a greenlet runs a function on its own
//! stack, `switch` saves the running one and resumes another (a fresh one
//! starts its function), a value travels with each switch. The reactor
//! (lib.rs) keeps the table of greenlets and the values; this module only
//! has the contexts, the stacks and the guard-page check.
//!
//! Stacks: `MAP_PRIVATE | MAP_ANONYMOUS | MAP_NORESERVE | MAP_STACK`, the
//! lowest page `PROT_NONE`. Untouched pages cost nothing, so a large stack
//! is cheap. A stack overflow hits the guard page: the SIGSEGV handler
//! ([`install_guard_handler`]) names it ("kiln-reactor: greenlet stack
//! overflow") and lets the signal kill the process; other faults go to the
//! handler that was there before (Rust's).

use std::cell::Cell;
use std::io;
use std::sync::atomic::{AtomicUsize, Ordering};

unsafe extern "C" {
    fn kiln_gl_ctx_size() -> usize;
    fn kiln_gl_ctx_align() -> usize;
    fn kiln_gl_make(ctx: *mut u8, stack: *mut u8, size: usize, entry: extern "C" fn()) -> i32;
    fn kiln_gl_swap(from: *mut u8, to: *mut u8) -> i32;
}

/// Default greenlet stack size (without the guard page)
pub const DEFAULT_STACK: usize = 512 * 1024;

/// A saved context (a ucontext_t), at a fixed heap address
pub struct Context {
    buf: *mut u8,
    layout: std::alloc::Layout,
}

impl Context {
    pub fn new() -> Context {
        // SAFETY: plain size/alignment queries
        let (size, align) = unsafe { (kiln_gl_ctx_size(), kiln_gl_ctx_align()) };
        let layout = std::alloc::Layout::from_size_align(size, align.max(16)).expect("ucontext layout");
        // SAFETY: layout has a non-zero size
        let buf = unsafe { std::alloc::alloc_zeroed(layout) };
        if buf.is_null() {
            std::alloc::handle_alloc_error(layout);
        }
        Context { buf, layout }
    }

    pub fn ptr(&self) -> *mut u8 {
        self.buf
    }
}

impl Default for Context {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for Context {
    fn drop(&mut self) {
        // SAFETY: allocated in new with this layout
        unsafe { std::alloc::dealloc(self.buf, self.layout) }
    }
}

fn page_size() -> usize {
    // SAFETY: sysconf has no preconditions
    let p = unsafe { libc::sysconf(libc::_SC_PAGESIZE) };
    if p > 0 { p as usize } else { 4096 }
}

/// A greenlet stack: `size` bytes above one guard page
pub struct Stack {
    map: *mut u8,
    len: usize,
    guard: usize,
}

impl Stack {
    pub fn new(size: usize) -> io::Result<Stack> {
        let page = page_size();
        let size = size.div_ceil(page) * page;
        let len = size + page;
        // SAFETY: an anonymous mapping, checked below
        let map = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                len,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_PRIVATE | libc::MAP_ANONYMOUS | libc::MAP_NORESERVE | libc::MAP_STACK,
                -1,
                0,
            )
        };
        if map == libc::MAP_FAILED {
            return Err(io::Error::last_os_error());
        }
        let map = map as *mut u8;
        if UNGUARDED.load(Ordering::SeqCst) {
            return Ok(Stack { map, len, guard: page });
        }
        // SAFETY: the first page of our own mapping
        if unsafe { libc::mprotect(map as *mut libc::c_void, page, libc::PROT_NONE) } != 0 {
            let e = io::Error::last_os_error();
            // SAFETY: our mapping
            unsafe { libc::munmap(map as *mut libc::c_void, len) };
            return Err(e);
        }
        guard_add(map as usize, page);
        Ok(Stack { map, len, guard: page })
    }

    /// The usable part: (lowest address, size)
    pub fn usable(&self) -> (*mut u8, usize) {
        // SAFETY: inside the mapping
        (unsafe { self.map.add(self.guard) }, self.len - self.guard)
    }

    pub fn guard_range(&self) -> (usize, usize) {
        (self.map as usize, self.guard)
    }

    /// Bytes of the stack used so far: from its top down to the lowest
    /// page ever touched (resident: mincore)
    pub fn touched(&self) -> usize {
        let page = self.guard;
        let (lo, size) = self.usable();
        let n = size / page;
        let mut vec = vec![0u8; n];
        // SAFETY: our mapping, a vector of one byte per page
        if unsafe { libc::mincore(lo as *mut libc::c_void, size, vec.as_mut_ptr()) } != 0 {
            return 0;
        }
        match vec.iter().position(|v| v & 1 != 0) {
            Some(i) => (n - i) * page,
            None => 0,
        }
    }
}

impl Drop for Stack {
    fn drop(&mut self) {
        guard_remove(self.map as usize);
        // SAFETY: our mapping; nothing runs on it any more (the reactor
        // drops a stack only when its greenlet is not running)
        unsafe { libc::munmap(self.map as *mut libc::c_void, self.len) };
    }
}

/// The selftest's wrong build: stacks without a guard page
static UNGUARDED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);

/// Stacks made from now on have no guard page (only `--selftest
/// --wrong-guard`, which must then fail)
pub fn selftest_unguarded(on: bool) {
    UNGUARDED.store(on, Ordering::SeqCst);
}

thread_local! {
    /// The function a fresh greenlet runs and its argument
    static START: Cell<Option<(unsafe fn(*mut ()), *mut ())>> = const { Cell::new(None) };
}

extern "C" fn trampoline() {
    let (f, arg) = START.with(|s| s.take()).expect("kiln-reactor: a greenlet started without a function");
    // SAFETY: set by `prepare` for this start; f never returns (it
    // switches away for good)
    unsafe { f(arg) };
    // f must not return: uc_link is NULL, the thread would exit
    std::process::abort();
}

/// Make `ctx` start `f(arg)` on `stack` at its first switch. `f` must
/// never return.
///
/// # Safety
/// `arg` must stay valid until `f` reads it; `stack` must outlive the
/// greenlet's last switch.
pub unsafe fn prepare(ctx: &Context, stack: &Stack) -> io::Result<()> {
    let (lo, size) = stack.usable();
    // SAFETY: ctx is a ucontext_t buffer, the stack is ours
    if unsafe { kiln_gl_make(ctx.ptr(), lo, size, trampoline) } != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

/// The function and argument the next fresh greenlet starts with
pub fn set_start(f: unsafe fn(*mut ()), arg: *mut ()) {
    START.with(|s| s.set(Some((f, arg))));
}

/// Save the running context in `from`, resume `to`.
///
/// # Safety
/// Both are valid contexts; `to` was prepared or saved by an earlier swap
/// and its stack is still mapped.
pub unsafe fn swap(from: *mut u8, to: *mut u8) {
    // SAFETY: as documented
    if unsafe { kiln_gl_swap(from, to) } != 0 {
        panic!("kiln-reactor: swapcontext failed: {}", io::Error::last_os_error());
    }
}

// ---- guard pages (read in the SIGSEGV handler: lock-free slots) ----

const GUARD_SLOTS: usize = 256;
static GUARD_LO: [AtomicUsize; GUARD_SLOTS] = [const { AtomicUsize::new(0) }; GUARD_SLOTS];
static GUARD_LEN: [AtomicUsize; GUARD_SLOTS] = [const { AtomicUsize::new(0) }; GUARD_SLOTS];

fn guard_add(lo: usize, len: usize) {
    for i in 0..GUARD_SLOTS {
        if GUARD_LO[i].compare_exchange(0, lo, Ordering::SeqCst, Ordering::SeqCst).is_ok() {
            GUARD_LEN[i].store(len, Ordering::SeqCst);
            return;
        }
    }
    // more stacks than slots: they still have a guard page, the handler
    // just can't name it
}

fn guard_remove(lo: usize) {
    for i in 0..GUARD_SLOTS {
        if GUARD_LO[i].load(Ordering::SeqCst) == lo {
            GUARD_LEN[i].store(0, Ordering::SeqCst);
            GUARD_LO[i].store(0, Ordering::SeqCst);
            return;
        }
    }
}

fn in_guard(addr: usize) -> bool {
    for i in 0..GUARD_SLOTS {
        let lo = GUARD_LO[i].load(Ordering::Relaxed);
        if lo != 0 {
            let len = GUARD_LEN[i].load(Ordering::Relaxed);
            if addr >= lo && addr < lo + len {
                return true;
            }
        }
    }
    false
}

static PREV_SEGV: AtomicUsize = AtomicUsize::new(0);
static PREV_SEGV_FLAGS: AtomicUsize = AtomicUsize::new(0);

extern "C" fn segv_handler(sig: libc::c_int, info: *mut libc::siginfo_t, ctx: *mut libc::c_void) {
    // SAFETY: the kernel's siginfo for SIGSEGV
    let addr = unsafe { (*info).si_addr() } as usize;
    if in_guard(addr) {
        let msg = b"kiln-reactor: greenlet stack overflow (guard page hit)\n";
        // SAFETY: async-signal-safe calls only
        unsafe {
            libc::write(2, msg.as_ptr() as *const libc::c_void, msg.len());
            // default action, then return: the access faults again and the
            // signal kills the process (exit status: SIGSEGV)
            libc::signal(libc::SIGSEGV, libc::SIG_DFL);
        }
        return;
    }
    let prev = PREV_SEGV.load(Ordering::SeqCst);
    let flags = PREV_SEGV_FLAGS.load(Ordering::SeqCst) as libc::c_int;
    if prev == libc::SIG_DFL || prev == libc::SIG_IGN {
        // SAFETY: async-signal-safe
        unsafe { libc::signal(libc::SIGSEGV, libc::SIG_DFL) };
        return;
    }
    // SAFETY: the previous handler, called as the kernel would
    unsafe {
        if flags & libc::SA_SIGINFO != 0 {
            let f: extern "C" fn(libc::c_int, *mut libc::siginfo_t, *mut libc::c_void) = std::mem::transmute(prev);
            f(sig, info, ctx);
        } else {
            let f: extern "C" fn(libc::c_int) = std::mem::transmute(prev);
            f(sig);
        }
    }
}

/// Name guard-page hits: a SIGSEGV handler on an alternate stack (once per
/// process; the main thread's alternate stack is Rust's, or a new one).
pub fn install_guard_handler() {
    static DONE: AtomicUsize = AtomicUsize::new(0);
    if DONE.swap(1, Ordering::SeqCst) != 0 {
        return;
    }
    // SAFETY: plain libc signal setup on this thread
    unsafe {
        let mut old: libc::stack_t = std::mem::zeroed();
        libc::sigaltstack(std::ptr::null(), &mut old);
        if old.ss_flags & libc::SS_DISABLE != 0 || old.ss_sp.is_null() {
            let size = 64 * 1024;
            let p = libc::mmap(
                std::ptr::null_mut(),
                size,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_PRIVATE | libc::MAP_ANONYMOUS,
                -1,
                0,
            );
            if p != libc::MAP_FAILED {
                let ss = libc::stack_t { ss_sp: p, ss_flags: 0, ss_size: size };
                libc::sigaltstack(&ss, std::ptr::null_mut());
            }
        }
        let mut sa: libc::sigaction = std::mem::zeroed();
        sa.sa_sigaction = segv_handler as *const () as usize;
        sa.sa_flags = libc::SA_SIGINFO | libc::SA_ONSTACK;
        libc::sigemptyset(&mut sa.sa_mask);
        let mut prev: libc::sigaction = std::mem::zeroed();
        if libc::sigaction(libc::SIGSEGV, &sa, &mut prev) == 0 {
            PREV_SEGV.store(prev.sa_sigaction, Ordering::SeqCst);
            PREV_SEGV_FLAGS.store(prev.sa_flags as usize, Ordering::SeqCst);
        }
    }
}
