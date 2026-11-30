//! extras/motion_queuing.py, the Python part: flush and step generation
//! times, the background flush timer's arithmetic, drip timing. The C
//! calls go to the [`crate::sink::MoveSink`]. The methods that call the
//! flush callbacks (`_advance_flush_time` and its callers) live on
//! [`crate::toolhead::ToolHead`], since the toolhead's `_handle_step_flush`
//! is the callback.

use std::cell::RefCell;
use std::rc::Rc;

use crate::py;
use crate::reactor::{TimerCell, NEVER};
use crate::sink::TrapqId;

pub const BGFLUSH_LOW_TIME: f64 = 0.200;
pub const BGFLUSH_HIGH_TIME: f64 = 0.400;
pub const BGFLUSH_SG_LOW_TIME: f64 = 0.450;
pub const BGFLUSH_SG_HIGH_TIME: f64 = 0.700;
pub const BGFLUSH_EXTRA_TIME: f64 = 0.250;

pub const MOVE_HISTORY_EXPIRE: f64 = 30.;
pub const MIN_KIN_TIME: f64 = 0.100;
pub const STEPCOMPRESS_FLUSH_TIME: f64 = 0.050;
/// step+dir+step filter in stepcompress.c
pub const SDS_CHECK_TIME: f64 = 0.001;

pub const DRIP_SEGMENT_TIME: f64 = 0.050;
/// Kiln: the AD5X host can stall up to ~0.3 s after a large upload
/// (issue #40); upstream 0.100
pub const DRIP_TIME: f64 = 0.300;

/// `note_mcu_movequeue_activity(mq_time, is_step_gen=False)` from code the
/// planner calls back without a `&mut MotionQueuing` (output_pin.py
/// GCodeRequestQueue's flush and lookahead callbacks): the callback leaves
/// its calls here, and the planner makes them in order as soon as the
/// callback returns, before anything reads the flush times again.
#[derive(Clone, Debug, Default)]
pub struct ActivityNotes(Rc<RefCell<Vec<f64>>>);

impl ActivityNotes {
    /// motion_queuing.note_mcu_movequeue_activity(mq_time, is_step_gen=False)
    pub fn note(&self, mq_time: f64) {
        self.0.borrow_mut().push(mq_time);
    }
}

/// `PrinterMotionQueuing` state.
#[derive(Clone, Debug)]
pub struct MotionQueuing {
    /// allocate_trapq() order
    pub trapqs: Vec<TrapqId>,
    pub clear_history_time: f64,
    pub kin_flush_delay: f64,
    pub can_pause: bool,
    /// flush_timer's wake time (reactor timer)
    pub flush_timer: TimerCell,
    pub do_kick_flush_timer: bool,
    pub last_flush_time: f64,
    pub last_step_gen_time: f64,
    pub need_flush_time: f64,
    pub need_step_gen_time: f64,
    pub drip_start_times: Vec<f64>,
    /// the callbacks' notes (made by `take_notes`)
    pub notes: ActivityNotes,
}

impl MotionQueuing {
    /// PrinterMotionQueuing.__init__; `is_fileoutput` of the primary MCU
    pub fn new(is_fileoutput: bool) -> Self {
        MotionQueuing {
            trapqs: Vec::new(),
            clear_history_time: 0.,
            kin_flush_delay: SDS_CHECK_TIME,
            can_pause: !is_fileoutput,
            flush_timer: TimerCell::new(NEVER),
            do_kick_flush_timer: true,
            last_flush_time: 0.,
            last_step_gen_time: 0.,
            need_flush_time: 0.,
            need_step_gen_time: 0.,
            drip_start_times: Vec::new(),
            notes: ActivityNotes::default(),
        }
    }

    /// allocate_trapq()
    pub fn allocate_trapq(&mut self) -> TrapqId {
        let id = TrapqId(self.trapqs.len());
        self.trapqs.push(id);
        id
    }

    /// allocate_trapq() for a trapq that klippy's list has at `pos`: a host
    /// that makes the toolhead (and its extruder) before the config
    /// sections' modules puts those modules' trapqs in front, as klippy
    /// (sections first, toolhead last) has them. Only the order of
    /// `_flush_handler`'s trapq_finalize_moves calls depends on it.
    pub fn allocate_trapq_at(&mut self, pos: usize) -> TrapqId {
        let id = TrapqId(self.trapqs.len());
        self.trapqs.insert(pos, id);
        id
    }

    /// get_kin_flush_delay()
    pub fn get_kin_flush_delay(&self) -> f64 {
        self.kin_flush_delay
    }

    /// check_step_generation_scan_windows(): `windows` from
    /// MoveSink::scan_windows
    pub fn check_step_generation_scan_windows(&mut self, windows: &[(f64, f64)]) {
        let mut kin_flush_delay = SDS_CHECK_TIME;
        for &(pre_active, post_active) in windows {
            kin_flush_delay = py::max_of(&[kin_flush_delay, pre_active, post_active]);
        }
        self.kin_flush_delay = kin_flush_delay;
    }

    /// stats(eventtime), history part (`est_print_time` of the primary
    /// MCU at eventtime); the clock calibration is chelper's
    /// steppersync_set_time.
    pub fn stats(&mut self, est_print_time: f64) {
        self.clear_history_time = py::max2(0., est_print_time - MOVE_HISTORY_EXPIRE);
    }

    /// _handle_shutdown()
    pub fn handle_shutdown(&mut self) {
        self.can_pause = false;
    }

    /// calc_step_gen_restart(est_print_time)
    pub fn calc_step_gen_restart(&self, est_print_time: f64) -> f64 {
        let kin_time = py::max2(est_print_time + MIN_KIN_TIME, self.last_step_gen_time);
        kin_time + self.kin_flush_delay
    }

    /// note_mcu_movequeue_activity(mq_time, is_step_gen)
    pub fn note_mcu_movequeue_activity(&mut self, mut mq_time: f64, is_step_gen: bool) {
        if is_step_gen {
            mq_time += self.kin_flush_delay;
            self.need_step_gen_time = py::max2(self.need_step_gen_time, mq_time);
        }
        self.need_flush_time = py::max2(self.need_flush_time, mq_time);
        if self.do_kick_flush_timer {
            self.do_kick_flush_timer = false;
            // reactor.update_timer(self.flush_timer, NOW)
            self.flush_timer.set(crate::reactor::NOW);
        }
    }

    /// The notes a callback left (ActivityNotes), in order
    pub fn take_notes(&mut self) {
        let notes = self.notes.0.clone();
        let mut v = notes.borrow_mut();
        for &t in v.iter() {
            self.note_mcu_movequeue_activity(t, false);
        }
        v.clear();
    }

    /// check_drip_timing()
    pub fn check_drip_timing(&self) -> Option<f64> {
        if self.drip_start_times.is_empty() {
            return None;
        }
        Some(py::min_of(&self.drip_start_times))
    }
}
