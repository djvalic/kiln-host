//! `kiln-reactor --selftest`: what the greenlets must keep on this CPU.
//!
//! - f64 work in 8 greenlets across 10^5 switches: each greenlet keeps 14
//!   doubles live across every pause (more than the 6 callee-saved FP
//!   registers of MIPS o32 FP64, $f20-$f30 even, so some live in those
//!   registers and some on the stack); the results must be the bits of the
//!   same work done without switching. Checks that glibc's swapcontext
//!   keeps the FP64 registers.
//! - a stack overflow in a greenlet hits the guard page: a forked child
//!   overflows, it must die of SIGSEGV with the reactor's message.
//! - the switch cost: swapcontext ping-pong (user and system CPU: glibc
//!   makes one rt_sigprocmask syscall per switch), and a reactor pause and
//!   resume (two switches and a dispatch iteration).

use std::cell::Cell;
use std::rc::Rc;
use std::time::Instant;

use crate::greenlet::{self, Context, Stack};
use crate::{Reactor, Root, NOW};

struct T {
    reactor: Reactor<T>,
}

impl Root for T {
    fn reactor(&self) -> &Reactor<T> {
        &self.reactor
    }
}

const NG: usize = 8;

/// One step of greenlet k's f64 work over its 14 values
#[inline(never)]
fn step(v: &mut [f64; 14], i: u64) {
    let x = i as f64;
    for j in 0..14 {
        let a = v[j];
        let b = v[(j + 5) % 14];
        v[j] = (a * 1.0000001 + b * 0.4999999) / (1.0 + (x + j as f64).sqrt() * 1e-9) - b * 0.25;
    }
}

fn init(k: usize) -> [f64; 14] {
    let mut v = [0.; 14];
    for (j, x) in v.iter_mut().enumerate() {
        *x = (k as f64 + 1.) * 1.1 + j as f64 * 0.37;
    }
    v
}

/// The greenlet's loop: the values are locals, live across each pause
#[inline(never)]
fn fp_worker(c: &mut T, k: usize, iters: u64, out: &Cell<[u64; 14]>) {
    let mut v = init(k);
    let (mut a0, mut a1, mut a2, mut a3, mut a4, mut a5, mut a6) = (v[0], v[1], v[2], v[3], v[4], v[5], v[6]);
    let (mut b0, mut b1, mut b2, mut b3, mut b4, mut b5, mut b6) = (v[7], v[8], v[9], v[10], v[11], v[12], v[13]);
    for i in 0..iters {
        v = [a0, a1, a2, a3, a4, a5, a6, b0, b1, b2, b3, b4, b5, b6];
        step(&mut v, i);
        [a0, a1, a2, a3, a4, a5, a6, b0, b1, b2, b3, b4, b5, b6] = v;
        // the 14 values stay live across the switch
        crate::pause(c, NOW).expect("pause");
        a0 = std::hint::black_box(a0);
    }
    v = [a0, a1, a2, a3, a4, a5, a6, b0, b1, b2, b3, b4, b5, b6];
    let mut bits = [0u64; 14];
    for j in 0..14 {
        bits[j] = v[j].to_bits();
    }
    out.set(bits);
}

fn reference(k: usize, iters: u64) -> [u64; 14] {
    let mut v = init(k);
    for i in 0..iters {
        step(&mut v, i);
    }
    let mut bits = [0u64; 14];
    for j in 0..14 {
        bits[j] = v[j].to_bits();
    }
    bits
}

/// 8 greenlets, `switches` switches in all: (equal, switches made, seconds)
pub fn fp64(switches: u64) -> (bool, u64, f64) {
    // each iteration of a greenlet: a switch out and a switch back
    let iters = switches / (2 * NG as u64);
    let mut t = T { reactor: Reactor::batch() };
    let outs: Rc<Vec<Cell<[u64; 14]>>> = Rc::new((0..NG).map(|_| Cell::new([0; 14])).collect());
    let left = Rc::new(Cell::new(NG));
    for k in 0..NG {
        let outs = outs.clone();
        let left = left.clone();
        t.reactor.register_timer(
            "fp",
            Rc::new(move |c: &mut T, _| {
                fp_worker(c, k, iters, &outs[k]);
                left.set(left.get() - 1);
                if left.get() == 0 {
                    c.reactor.end();
                }
                crate::NEVER
            }),
            NOW,
        );
    }
    let s0 = t.reactor.stats().switches;
    let t0 = Instant::now();
    Reactor::run(&mut t);
    let dt = t0.elapsed().as_secs_f64();
    let n = t.reactor.stats().switches - s0;
    t.reactor.finalize();
    let ok = (0..NG).all(|k| outs[k].get() == reference(k, iters));
    (ok, n, dt)
}

/// Raw swapcontext ping-pong: (ns per switch, user s, sys s)
pub fn raw_switch(n: u64) -> (f64, f64, f64) {
    struct P {
        main: Context,
        other: Context,
        left: Cell<u64>,
    }
    thread_local! {
        static PP: Cell<*const P> = const { Cell::new(std::ptr::null()) };
    }
    unsafe fn other_fn(_: *mut ()) {
        loop {
            let p = PP.with(|x| x.get());
            // SAFETY: set before the first switch, lives in raw_switch
            let p = unsafe { &*p };
            p.left.set(p.left.get().saturating_sub(1));
            // SAFETY: both contexts are live
            unsafe { greenlet::swap(p.other.ptr(), p.main.ptr()) };
        }
    }
    let stack = Stack::new(64 * 1024).expect("stack");
    let p = P { main: Context::new(), other: Context::new(), left: Cell::new(n) };
    // SAFETY: a fresh context on our stack
    unsafe { greenlet::prepare(&p.other, &stack) }.expect("makecontext");
    PP.with(|x| x.set(&p));
    greenlet::set_start(other_fn, std::ptr::null_mut());
    let (u0, s0) = cpu_times();
    let t0 = Instant::now();
    while p.left.get() > 0 {
        // SAFETY: both contexts are live
        unsafe { greenlet::swap(p.main.ptr(), p.other.ptr()) };
    }
    let dt = t0.elapsed().as_secs_f64();
    let (u1, s1) = cpu_times();
    // the stack is dropped while `other` is suspended: it never runs again
    (dt / (2 * n) as f64 * 1e9, u1 - u0, s1 - s0)
}

/// getrusage(RUSAGE_SELF): (user s, system s)
pub fn cpu_times() -> (f64, f64) {
    // SAFETY: a zeroed rusage filled by the kernel
    let mut ru: libc::rusage = unsafe { std::mem::zeroed() };
    // SAFETY: as above
    unsafe { libc::getrusage(libc::RUSAGE_SELF, &mut ru) };
    let tv = |t: libc::timeval| t.tv_sec as f64 + t.tv_usec as f64 * 1e-6;
    (tv(ru.ru_utime), tv(ru.ru_stime))
}

/// A reactor pause and resume (NOW), in µs
pub fn pause_cost(n: u64) -> f64 {
    let mut t = T { reactor: Reactor::batch() };
    t.reactor.register_timer(
        "bench",
        Rc::new(move |c: &mut T, _| {
            for _ in 0..n {
                crate::pause(c, NOW).expect("pause");
            }
            c.reactor.end();
            crate::NEVER
        }),
        NOW,
    );
    let t0 = Instant::now();
    Reactor::run(&mut t);
    let dt = t0.elapsed().as_secs_f64();
    t.reactor.finalize();
    dt / n as f64 * 1e6
}

#[inline(never)]
fn recurse(depth: u64) -> u64 {
    let buf = std::hint::black_box([depth as u8; 512]);
    if depth == u64::MAX {
        return 0;
    }
    recurse(depth + 1).wrapping_add(buf[(depth % 512) as usize] as u64)
}

/// A child process overflows a 64 KiB greenlet stack: (killed by SIGSEGV,
/// stderr)
pub fn guard_hit(unguarded: bool) -> (bool, String) {
    let mut fds = [0i32; 2];
    // SAFETY: a pipe for the child's stderr
    unsafe { libc::pipe(fds.as_mut_ptr()) };
    // SAFETY: single-threaded here; the child only runs this test
    let pid = unsafe { libc::fork() };
    if pid == 0 {
        // SAFETY: the child's stderr is the pipe; no core file (qemu
        // writes qemu_*.core in the working dir)
        unsafe {
            libc::close(fds[0]);
            libc::dup2(fds[1], 2);
            let rl = libc::rlimit { rlim_cur: 0, rlim_max: 0 };
            libc::setrlimit(libc::RLIMIT_CORE, &rl);
        }
        let mut t = T { reactor: Reactor::batch() };
        t.reactor.set_stack_size(64 * 1024);
        if unguarded {
            crate::greenlet::selftest_unguarded(true);
        }
        t.reactor.register_timer(
            "overflow",
            Rc::new(|_: &mut T, _| {
                std::hint::black_box(recurse(0));
                crate::NEVER
            }),
            NOW,
        );
        Reactor::run(&mut t);
        // SAFETY: the child ends here
        unsafe { libc::_exit(0) };
    }
    // SAFETY: the parent's end of the pipe
    unsafe { libc::close(fds[1]) };
    let mut out = Vec::new();
    let mut buf = [0u8; 4096];
    loop {
        // SAFETY: our pipe
        let n = unsafe { libc::read(fds[0], buf.as_mut_ptr() as *mut libc::c_void, buf.len()) };
        if n <= 0 {
            break;
        }
        out.extend_from_slice(&buf[..n as usize]);
    }
    let mut status = 0;
    // SAFETY: our child
    unsafe { libc::waitpid(pid, &mut status, 0) };
    let segv = libc::WIFSIGNALED(status) && libc::WTERMSIG(status) == libc::SIGSEGV;
    (segv, String::from_utf8_lossy(&out).into_owned())
}

/// The whole selftest; true if it passed
pub fn main(switches: u64, wrong_guard: bool) -> bool {
    let mut ok = true;
    let (eq, n, dt) = fp64(switches);
    println!(
        "selftest fp64: {NG} greenlets, {n} switches, 14 live doubles each: {} ({:.3} s)",
        if eq { "equal to the work without switches" } else { "DIFFERENT" },
        dt
    );
    ok &= eq;
    let (segv, err) = guard_hit(wrong_guard);
    let named = err.contains("kiln-reactor: greenlet stack overflow");
    println!(
        "selftest guard: child {} the guard page message {}",
        if segv { "killed by SIGSEGV," } else { "NOT killed by SIGSEGV," },
        if named { "seen" } else { "MISSING" }
    );
    ok &= segv && named;
    let (ns, user, sys) = raw_switch(200_000);
    println!("selftest switch: swapcontext {ns:.0} ns per switch (400000 switches: user {user:.3} s, sys {sys:.3} s)");
    let us = pause_cost(100_000);
    println!("selftest pause: reactor pause + resume {us:.2} us (2 switches and a dispatch iteration)");
    println!("selftest: {}", if ok { "ok" } else { "FAILED" });
    ok
}
