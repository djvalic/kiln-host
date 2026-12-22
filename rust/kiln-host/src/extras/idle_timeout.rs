//! extras/idle_timeout.py: the state, SET_IDLE_TIMEOUT and the status.
//!
//! Batch mode: "Ready" is never reached (estimated_print_time is 0, so the
//! toolhead always looks busy): the state goes to "Printing" on the
//! toolhead's sync_print_time event (world.rs HostObserver) and stays; the
//! timer is not run and the idle `gcode` never renders.
//!
//! Live mode (package M): IdleTimeout's timer (`timeout_handler`, on the
//! reactor from klippy:ready), the "Idle" / "Printing" / "Ready" states,
//! the idle G-code run from the timer (its greenlet, the G-code mutex
//! test before it), printing_time from the sync_print_time's curtime.

use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::py;

use std::cell::{Cell, RefCell};
use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::misc;
use kiln_config::printer::{Object, Printer};

use crate::gcode::CResult;
use crate::load;
use crate::printer::Host;
use crate::pyval::PyVal;
use crate::world::HostReactor;

/// idle_timeout.PIN_MIN_TIME, READY_TIMEOUT
pub const PIN_MIN_TIME: f64 = 0.100;
pub const READY_TIMEOUT: f64 = 0.500;

/// The live state (shared with the sync_print_time handler, which the
/// planner calls without a context)
#[derive(Default)]
pub struct IdleLive {
    /// self.state
    pub state: &'static str,
    pub last_print_start_systime: f64,
    pub timeout_timer: Option<kiln_reactor::Timer<Host>>,
    pub reactor: Option<HostReactor>,
    /// the handlers of idle_timeout:printing (update_timer NOW) and of
    /// :ready and :idle (update_timer NEVER): filament_motion_sensor's
    /// timers (hw_filament.rs), with the reactor they run on
    pub event_timers: Vec<kiln_reactor::Timer<Host>>,
    pub event_reactor: Option<HostReactor>,
}

impl IdleLive {
    /// printer.send_event("idle_timeout:printing" or ":ready"/":idle")
    pub fn send_event(&self, printing: bool) {
        if let Some(r) = &self.event_reactor {
            for t in &self.event_timers {
                r.update_timer(t, if printing { kiln_reactor::NOW } else { kiln_reactor::NEVER });
            }
        }
    }
}

/// `class IdleTimeout`
pub struct IdleTimeout {
    pub idle_timeout: f64,
    /// the `gcode` option (a template: stage 5)
    pub idle_gcode: String,
    /// batch mode: "Printing" since this reactor time (never back to
    /// "Ready"); set by the toolhead:sync_print_time handler
    pub printing_since: Rc<Cell<Option<f64>>>,
    /// live mode (handle_ready registered the timer)
    pub live: Rc<RefCell<IdleLive>>,
}

// idle_timeout.IdleTimeout.__init__
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = misc::idle_timeout_config(p, config)?;
    load::ported(p, &["SET_IDLE_TIMEOUT"])?;
    let since: Rc<Cell<Option<f64>>> = Rc::new(Cell::new(None));
    let live = Rc::new(RefCell::new(IdleLive { state: "Idle", ..Default::default() }));
    super::modules(p).borrow_mut().x.idle = Some(IdleTimeout {
        idle_timeout: c.idle_timeout,
        idle_gcode: c.idle_gcode.script.clone(),
        printing_since: since.clone(),
        live: live.clone(),
    });
    // handle_sync_print_time (sent from inside the planner: no context)
    p.register_ctx_event_handler(
        "toolhead:sync_print_time",
        Rc::new(move |_cx, args| {
            let f = |i: usize| match args.get(i) {
                Some(kiln_config::printer::EventArg::Val(kiln_config::PyVal::Float(v))) => *v,
                _ => 0.,
            };
            // send_event(curtime, est_print_time, self.print_time) into
            // handle_sync_print_time(curtime, print_time, est_print_time)
            let (curtime, print_time, est_print_time) = (f(0), f(1), f(2));
            let mut l = live.borrow_mut();
            if let (Some(t), Some(r)) = (l.timeout_timer.clone(), l.reactor.clone()) {
                if l.state == "Printing" {
                    return Ok(None);
                }
                // Transition to "printing" state
                l.state = "Printing";
                l.last_print_start_systime = curtime;
                let check_time = READY_TIMEOUT + print_time - est_print_time;
                r.update_timer(&t, curtime + check_time);
                l.send_event(true);
                return Ok(None);
            }
            if since.get().is_none() {
                // Transition to "printing" state
                since.set(Some(curtime));
                l.send_event(true);
            }
            Ok(None)
        }),
    );
    // handle_ready: the timer (live mode; batch mode doesn't model it)
    load::on(p, "klippy:ready", |h, _| {
        if !super::live_m::is_live(h) {
            return Ok(());
        }
        let t = h.reactor.register_timer("timeout_handler", Rc::new(|h: &mut Host, eventtime| h.idle_timeout_handler(eventtime)), kiln_reactor::NEVER);
        let r = h.reactor.clone();
        let mut l = h.idle.as_ref().unwrap().live.borrow_mut();
        l.timeout_timer = Some(t);
        l.reactor = Some(r);
        Ok(())
    });
    Ok(Rc::new(c))
}

/// What IdleTimeout's timer does next
#[derive(Debug, PartialEq)]
pub enum Step {
    /// return this waketime (no state change)
    Wait(f64),
    /// state "Ready", then this waketime (timeout_handler's transition)
    Ready(f64),
    /// the idle timeout elapsed: transition_idle_state
    RunIdleGcode,
}

/// timeout_handler's decision outside "Ready" (check_busy's values, the
/// G-code mutex's test())
pub fn ready_step(eventtime: f64, print_time: f64, est_print_time: f64, lookahead_empty: bool, mutex_busy: bool, idle_timeout: f64) -> Step {
    // Check if need to transition to "ready" state
    let buffer_time = py::min2(2., print_time - est_print_time);
    if !lookahead_empty {
        // Toolhead is busy
        return Step::Wait(eventtime + READY_TIMEOUT + py::max2(0., buffer_time));
    }
    if buffer_time > -READY_TIMEOUT {
        // Wait for ready timeout
        return Step::Wait(eventtime + READY_TIMEOUT + buffer_time);
    }
    if mutex_busy {
        // Gcode class busy
        return Step::Wait(eventtime + READY_TIMEOUT);
    }
    // Transition to "ready" state
    Step::Ready(eventtime + idle_timeout)
}

/// check_idle_timeout's decision in "Ready"
pub fn idle_step(eventtime: f64, print_time: f64, est_print_time: f64, lookahead_empty: bool, mutex_busy: bool, idle_timeout: f64) -> Step {
    // Make sure toolhead class isn't busy
    let idle_time = est_print_time - print_time;
    if !lookahead_empty || idle_time < 1. {
        // Toolhead is busy
        return Step::Wait(eventtime + idle_timeout);
    }
    if idle_time < idle_timeout {
        // Wait for idle timeout
        return Step::Wait(eventtime + idle_timeout - idle_time);
    }
    if mutex_busy {
        // Gcode class busy
        return Step::Wait(eventtime + 1.);
    }
    // Idle timeout has elapsed
    Step::RunIdleGcode
}

/// get_status's printing_time
pub fn printing_time(state: &str, eventtime: f64, last_print_start_systime: f64) -> f64 {
    if state == "Printing" {
        return eventtime - last_print_start_systime;
    }
    0.
}

impl Host {
    fn idle_is_live(&self) -> bool {
        self.idle.as_ref().is_some_and(|i| i.live.borrow().timeout_timer.is_some())
    }

    /// self.state
    pub fn idle_timeout_state(&self, _eventtime: f64) -> &'static str {
        let Some(idle) = self.idle.as_ref() else { return "Idle" };
        if self.idle_is_live() {
            return idle.live.borrow().state;
        }
        if idle.printing_since.get().is_some() { "Printing" } else { "Idle" }
    }

    /// get_status(eventtime)
    pub fn idle_timeout_status(&mut self, eventtime: f64) -> PyVal {
        let state = self.idle_timeout_state(eventtime);
        let idle = self.idle.as_ref().unwrap();
        let start = if self.idle_is_live() { idle.live.borrow().last_print_start_systime } else { idle.printing_since.get().unwrap_or(0.) };
        let printing_time = printing_time(state, eventtime, start);
        PyVal::dict(vec![
            ("state", PyVal::str(state)),
            ("printing_time", PyVal::Float(printing_time)),
            ("idle_timeout", PyVal::Float(self.idle.as_ref().unwrap().idle_timeout)),
        ])
    }

    /// cmd_SET_IDLE_TIMEOUT
    pub fn cmd_set_idle_timeout(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let cur = self.idle.as_ref().unwrap().idle_timeout;
        let timeout = gcmd.get_float("TIMEOUT", Some(Some(cur)), Check::above(0.))?.unwrap();
        self.idle.as_mut().unwrap().idle_timeout = timeout;
        self.respond_info(&format!("idle_timeout: Timeout set to {} s", py::fmt_f(timeout, 2)), true);
        if self.idle_is_live() && self.idle_timeout_state(0.) == "Ready" {
            let checktime = self.monotonic() + timeout;
            let t = self.idle.as_ref().unwrap().live.borrow().timeout_timer.clone().unwrap();
            self.reactor.update_timer(&t, checktime);
        }
        Ok(())
    }

    fn idle_set_state(&mut self, state: &'static str) {
        self.idle.as_ref().unwrap().live.borrow_mut().state = state;
    }

    // ---- live mode: the timer ----

    /// IdleTimeout.transition_idle_state
    fn idle_transition_idle_state(&mut self, eventtime: f64) -> f64 {
        self.idle_set_state("Printing");
        let script = self.idle.as_ref().unwrap().idle_gcode.clone();
        let r = super::pkg_j::render(self, "idle_timeout:gcode", &script, super::pkg_j::Ctx::Plain).and_then(|s| self.run_script(&s));
        if let Err(e) = r {
            super::pkg_j::log_exception("idle timeout gcode execution", &e.0);
            self.idle_set_state("Ready");
            return eventtime + 1.;
        }
        let _print_time = self.mh.th.get_last_move_time();
        self.idle_set_state("Idle");
        self.idle.as_ref().unwrap().live.borrow().send_event(false);
        kiln_reactor::NEVER
    }

    /// IdleTimeout.check_idle_timeout
    fn idle_check_idle_timeout(&mut self, eventtime: f64) -> f64 {
        let (print_time, est_print_time, lookahead_empty) = self.mh.th.check_busy(eventtime);
        let idle_timeout = self.idle.as_ref().unwrap().idle_timeout;
        match idle_step(eventtime, print_time, est_print_time, lookahead_empty, self.gcode_mutex.test(), idle_timeout) {
            Step::Wait(t) | Step::Ready(t) => t,
            Step::RunIdleGcode => self.idle_transition_idle_state(eventtime),
        }
    }

    /// IdleTimeout.timeout_handler
    pub fn idle_timeout_handler(&mut self, eventtime: f64) -> f64 {
        if self.is_shutdown() {
            return kiln_reactor::NEVER;
        }
        if self.idle_timeout_state(eventtime) == "Ready" {
            return self.idle_check_idle_timeout(eventtime);
        }
        let (print_time, est_print_time, lookahead_empty) = self.mh.th.check_busy(eventtime);
        let idle_timeout = self.idle.as_ref().unwrap().idle_timeout;
        match ready_step(eventtime, print_time, est_print_time, lookahead_empty, self.gcode_mutex.test(), idle_timeout) {
            Step::Wait(t) => t,
            Step::Ready(t) => {
                self.idle_set_state("Ready");
                self.idle.as_ref().unwrap().live.borrow().send_event(false);
                t
            }
            Step::RunIdleGcode => unreachable!(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // timeout_handler's order: busy (lookahead), the ready timeout, the
    // G-code mutex, then "Ready"; in "Ready": busy, the idle time, the
    // mutex, then the idle G-code
    #[test]
    fn state_order() {
        let t = 100.;
        assert_eq!(ready_step(t, 10.5, 10., false, false, 600.), Step::Wait(t + 0.5 + 0.5));
        assert_eq!(ready_step(t, 10.25, 10., true, false, 600.), Step::Wait(t + 0.5 + 0.25));
        assert_eq!(ready_step(t, 9., 10., true, true, 600.), Step::Wait(t + 0.5));
        // the ready timeout before the mutex, the busy toolhead before both
        assert_eq!(ready_step(t, 10.25, 10., true, true, 600.), Step::Wait(t + 0.5 + 0.25));
        assert_eq!(ready_step(t, 10.25, 10., false, true, 600.), Step::Wait(t + 0.5 + 0.25));
        assert_eq!(ready_step(t, 9., 10., true, false, 600.), Step::Ready(t + 600.));
        assert_eq!(ready_step(t, 30., 10., false, false, 600.), Step::Wait(t + 0.5 + 2.));
        assert_eq!(idle_step(t, 9.5, 10., true, false, 5.), Step::Wait(t + 5.));
        assert_eq!(idle_step(t, 9., 10., false, false, 5.), Step::Wait(t + 5.));
        assert_eq!(idle_step(t, 7., 10., true, false, 5.), Step::Wait(t + 5. - 3.));
        assert_eq!(idle_step(t, 4., 10., true, true, 5.), Step::Wait(t + 1.));
        // the idle time before the mutex
        assert_eq!(idle_step(t, 7., 10., true, true, 5.), Step::Wait(t + 5. - 3.));
        assert_eq!(idle_step(t, 4., 10., true, false, 5.), Step::RunIdleGcode);
    }

    #[test]
    fn printing_time_only_while_printing() {
        assert_eq!(printing_time("Printing", 107.25, 100.), 7.25);
        assert_eq!(printing_time("Ready", 107.25, 100.), 0.);
        assert_eq!(printing_time("Idle", 107.25, 100.), 0.);
    }
}
