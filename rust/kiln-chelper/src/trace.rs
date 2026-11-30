//! Float trace: every chelper call that carries the host's motion floats,
//! one line per call, each float as the 16 hex digits of its IEEE-754 bits,
//! in tools/edge-oracle/float_trace.py's format (klippy's calls through
//! cffi, recorded by the oracle). check-host.sh compares the two, so a
//! 1-ulp change in the host's float code shows even where the step
//! streams round it away. Objects are named by kind and first use (`q0`
//! for the first trapq seen, `k0` for the first stepper kinematics), NULL
//! as `-`. Off unless [`start`] was called; one thread, as chelper's
//! callers.

use std::cell::RefCell;
use std::fmt::Write as _;
use std::io::Write;

struct Tracer {
    out: Box<dyn Write>,
    /// (kind, address, number) in order of first use
    ids: Vec<(char, usize, usize)>,
    line: String,
}

thread_local! {
    static TRACER: RefCell<Option<Tracer>> = const { RefCell::new(None) };
}

/// Record every traced call into `out` from now on.
pub fn start(out: Box<dyn Write>) {
    TRACER.with(|t| {
        *t.borrow_mut() = Some(Tracer { out, ids: Vec::new(), line: String::with_capacity(256) });
    });
}

/// Stop tracing and flush the output.
pub fn finish() -> std::io::Result<()> {
    match TRACER.with(|t| t.borrow_mut().take()) {
        Some(mut tr) => tr.out.flush(),
        None => Ok(()),
    }
}

/// One line under construction.
pub struct Line<'a> {
    tr: &'a mut Tracer,
}

impl Line<'_> {
    pub fn tag(&mut self, c: char) -> &mut Self {
        self.tr.line.push(c);
        self
    }
    pub fn word(&mut self, w: &str) -> &mut Self {
        self.tr.line.push(' ');
        self.tr.line.push_str(w);
        self
    }
    /// A chelper object: `kind` and its number by first use.
    pub fn obj<T>(&mut self, kind: char, p: *mut T) -> &mut Self {
        if p.is_null() {
            return self.word("-");
        }
        let a = p as usize;
        let n = match self.tr.ids.iter().find(|&&(k, x, _)| k == kind && x == a) {
            Some(&(_, _, n)) => n,
            None => {
                let n = self.tr.ids.iter().filter(|&&(k, _, _)| k == kind).count();
                self.tr.ids.push((kind, a, n));
                n
            }
        };
        let _ = write!(self.tr.line, " {kind}{n}");
        self
    }
    /// Floats as their bits.
    pub fn f(&mut self, v: &[f64]) -> &mut Self {
        for x in v {
            let _ = write!(self.tr.line, " {:016x}", x.to_bits());
        }
        self
    }
}

/// Build and write one line, if tracing.
#[inline]
pub(crate) fn rec(build: impl FnOnce(&mut Line)) {
    TRACER.with(|t| {
        let mut g = t.borrow_mut();
        let Some(tr) = g.as_mut() else { return };
        tr.line.clear();
        build(&mut Line { tr: &mut *tr });
        tr.line.push('\n');
        if let Err(e) = tr.out.write_all(tr.line.as_bytes()) {
            panic!("float trace: {e}");
        }
    });
}
