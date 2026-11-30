//! The pause contract's runtime check (guard.rs): a pause with a guarded
//! borrow held panics; without one it runs. And the stack high water.

use std::rc::Rc;

use kiln_reactor::guard::{Guarded, Hold};
use kiln_reactor::{Reactor, Root, NEVER, NOW};

struct T {
    reactor: Reactor<T>,
    state: Rc<Guarded<u32>>,
}

impl Root for T {
    fn reactor(&self) -> &Reactor<T> {
        &self.reactor
    }
}

fn run(hold_borrow: bool) {
    let mut t = T { reactor: Reactor::batch(), state: Rc::new(Guarded::new(0)) };
    t.reactor.register_timer(
        "cb",
        Rc::new(move |c: &mut T, _| {
            let st = c.state.clone();
            if hold_borrow {
                let mut b = st.borrow_mut();
                *b += 1;
                // the borrow lives across this pause: the contract's breach
                kiln_reactor::pause(c, NOW).unwrap();
                *b += 1;
            } else {
                *st.borrow_mut() += 1;
                kiln_reactor::pause(c, NOW).unwrap();
                *st.borrow_mut() += 1;
            }
            c.reactor.end();
            NEVER
        }),
        NOW,
    );
    Reactor::run(&mut t);
    assert_eq!(*t.state.borrow(), 2);
}

#[test]
fn pause_without_borrow() {
    run(false);
}

#[test]
#[should_panic(expected = "pause while a guarded borrow is held")]
fn pause_with_borrow_held() {
    run(true);
}

#[test]
#[should_panic(expected = "pause while a guarded borrow is held")]
fn pause_inside_hold() {
    let mut t = T { reactor: Reactor::batch(), state: Rc::new(Guarded::new(0)) };
    t.reactor.register_timer(
        "cb",
        Rc::new(|c: &mut T, _| {
            let _h = Hold::new();
            kiln_reactor::pause(c, NOW).unwrap();
            NEVER
        }),
        NOW,
    );
    Reactor::run(&mut t);
}

#[inline(never)]
fn deep(n: u32) -> u32 {
    let b = std::hint::black_box([n as u8; 1024]);
    if n == 0 { b[0] as u32 } else { deep(n - 1).wrapping_add(b[(n % 1024) as usize] as u32) }
}

#[test]
fn stack_high_water() {
    let mut t = T { reactor: Reactor::batch(), state: Rc::new(Guarded::new(0)) };
    t.reactor.register_timer(
        "deep",
        Rc::new(|c: &mut T, _| {
            std::hint::black_box(deep(100));
            c.reactor.end();
            NEVER
        }),
        NOW,
    );
    Reactor::run(&mut t);
    let hw = t.reactor.stack_high_water();
    assert!(hw >= 100 * 1024 && hw < 512 * 1024, "{hw}");
}
