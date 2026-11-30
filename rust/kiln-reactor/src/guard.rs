//! The pause contract's check: borrows that must not live across a pause.
//!
//! While a greenlet is paused, other greenlets run with the same root and
//! may read or change any module's state. So a pause must not happen while
//! the pausing code holds a `&mut` into module state or a RefCell borrow:
//! the borrow checker enforces the first for code that pauses through the
//! root (`pause(c, ..)` needs `&mut C`), this module counts the second.
//!
//! [`Guarded<T>`] is a RefCell whose borrows are counted; [`Hold`] marks
//! any other region that must not pause (e.g. code that holds a `&mut` it
//! got around the root). A pause while the count is not zero panics:
//! "kiln-reactor: pause while a guarded borrow is held (N)".

use std::cell::{Cell, Ref, RefCell, RefMut};
use std::ops::{Deref, DerefMut};

thread_local! {
    static HELD: Cell<u32> = const { Cell::new(0) };
}

/// The number of guarded borrows held on this thread
pub fn held() -> u32 {
    HELD.with(|h| h.get())
}

/// Called by every pause
pub fn check_pause() {
    let n = held();
    if n != 0 {
        panic!("kiln-reactor: pause while a guarded borrow is held ({n})");
    }
}

fn inc() {
    HELD.with(|h| h.set(h.get() + 1));
}

fn dec() {
    HELD.with(|h| h.set(h.get() - 1));
}

/// A region that must not pause
pub struct Hold(());

impl Hold {
    pub fn new() -> Hold {
        inc();
        Hold(())
    }
}

impl Default for Hold {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for Hold {
    fn drop(&mut self) {
        dec();
    }
}

/// A RefCell whose borrows a pause checks
#[derive(Default)]
pub struct Guarded<T>(RefCell<T>);

pub struct GRef<'a, T>(Ref<'a, T>, Hold);
pub struct GRefMut<'a, T>(RefMut<'a, T>, Hold);

impl<T> Guarded<T> {
    pub fn new(v: T) -> Guarded<T> {
        Guarded(RefCell::new(v))
    }
    pub fn borrow(&self) -> GRef<'_, T> {
        GRef(self.0.borrow(), Hold::new())
    }
    pub fn borrow_mut(&self) -> GRefMut<'_, T> {
        GRefMut(self.0.borrow_mut(), Hold::new())
    }
}

impl<T> Deref for GRef<'_, T> {
    type Target = T;
    fn deref(&self) -> &T {
        &self.0
    }
}

impl<T> Deref for GRefMut<'_, T> {
    type Target = T;
    fn deref(&self) -> &T {
        &self.0
    }
}

impl<T> DerefMut for GRefMut<'_, T> {
    fn deref_mut(&mut self) -> &mut T {
        &mut self.0
    }
}
