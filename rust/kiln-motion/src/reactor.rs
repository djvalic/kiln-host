//! What the planner needs from klippy's reactor and the primary MCU.

use std::cell::Cell;
use std::rc::Rc;

/// reactor.py `NOW`.
pub const NOW: f64 = 0.;
/// reactor.py `NEVER`.
pub const NEVER: f64 = 9999999999999999.;

/// The reactor calls the planner makes (reactor.py). Timers the planner
/// owns (motion_queuing's flush timer, toolhead's priming timer) are kept
/// as wake times in [`crate::toolhead::ToolHead`] ([`TimerCell`]): run by
/// the caller through `ToolHead::run_due_timers`, or by a host reactor
/// that registers them (kiln-host). `pause` is the ToolHead's own pause
/// (kiln-motion's replay); a host with real greenlets pauses through its
/// root instead (`toolhead::ThHost`) and never calls it.
pub trait Reactor {
    /// `reactor.monotonic()`.
    fn monotonic(&mut self) -> f64;
    /// `reactor.pause(waketime)`: returns the time it woke up.
    fn pause(&mut self, waketime: f64) -> f64;
    /// toolhead's `reactor.register_timer(self._priming_handler)`: a host
    /// whose reactor runs the planner's timers registers one with this
    /// waketime cell (its callback: ToolHead::priming_timer_callback).
    /// Default: the toolhead runs it itself (run_due_timers).
    fn register_priming_timer(&mut self, _waketime: TimerCell) {}
    /// `reactor.unregister_timer(self.priming_timer)`
    fn unregister_priming_timer(&mut self) {}
}

/// A reactor timer's waketime the planner keeps (motion_queuing's flush
/// timer, toolhead's priming timer): every `set` is an update_timer. A
/// host with a real reactor registers the timer with the same cell
/// (kiln-reactor's register_timer_cell).
#[derive(Clone)]
pub struct TimerCell(pub Rc<Cell<f64>>);

impl TimerCell {
    pub fn new(waketime: f64) -> TimerCell {
        TimerCell(Rc::new(Cell::new(waketime)))
    }
    pub fn get(&self) -> f64 {
        self.0.get()
    }
    pub fn set(&self, waketime: f64) {
        self.0.set(waketime)
    }
}

impl std::fmt::Debug for TimerCell {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "TimerCell({})", self.get())
    }
}

/// The primary MCU as toolhead.py and motion_queuing.py use it.
pub trait McuClock {
    /// `mcu.estimated_print_time(eventtime)`.
    fn estimated_print_time(&self, eventtime: f64) -> f64;
    /// `mcu.is_fileoutput()`: batch mode (`klippy.py -o`), never pauses.
    fn is_fileoutput(&self) -> bool;
}

/// A homing/probing "drip" completion (reactor.completion() as
/// motion_queuing.drip_update_time uses it).
pub trait DripCompletion {
    /// `completion.test()`: true once the endstop triggered.
    fn test(&mut self) -> bool;
    /// `completion.wait(waketime)`: wait until waketime or completion;
    /// `pause` is the root's reactor.pause
    fn wait(&mut self, waketime: f64, pause: &mut dyn FnMut(f64) -> f64);
}

/// A completion that never completes; `wait` is a reactor pause.
pub struct NeverComplete;

impl DripCompletion for NeverComplete {
    fn test(&mut self) -> bool {
        false
    }
    fn wait(&mut self, waketime: f64, pause: &mut dyn FnMut(f64) -> f64) {
        pause(waketime);
    }
}
