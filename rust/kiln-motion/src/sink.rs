//! The boundary between the planner and the C motion code (chelper).
//!
//! klippy's planning code calls exactly these chelper functions; the
//! FFI side (rust/kiln-chelper: trapq.c, itersolve.c, stepcompress.c,
//! steppersync) implements [`MoveSink`], and the tests implement it with
//! a recorder. Every call names the trapq it is for; the planner allocates
//! them in klippy's order (the toolhead's first, then each extruder's), and
//! [`MoveSink::trapq_alloc`] is called once per trapq in that order.

/// A trapq handle: index in allocation order (0 = toolhead, 1 = extruder).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct TrapqId(pub usize);

/// One `trapq_append()` call (chelper/trapq.c), argument for argument.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TrapqMove {
    pub print_time: f64,
    pub accel_t: f64,
    pub cruise_t: f64,
    pub decel_t: f64,
    pub start_pos: [f64; 3],
    pub axes_r: [f64; 3],
    pub start_v: f64,
    pub cruise_v: f64,
    pub accel: f64,
}

/// What the planner hands to the C motion code. Method for method the
/// chelper calls made by toolhead.py, kinematics/extruder.py and
/// extras/motion_queuing.py.
pub trait MoveSink {
    /// `trapq_alloc()` (motion_queuing.allocate_trapq). `id` is the next
    /// index; the sink keeps its own handle for it.
    fn trapq_alloc(&mut self, id: TrapqId);
    /// `trapq_append(trapq, print_time, accel_t, cruise_t, decel_t,
    /// start_pos_x, y, z, axes_r_x, y, z, start_v, cruise_v, accel)`.
    /// For an extruder trapq (extruder.py process_move) start_pos is
    /// (e_pos, 0, 0) and axes_r is (1, can_pressure_advance ? 1 : 0, 0).
    fn trapq_append(&mut self, tq: TrapqId, m: &TrapqMove);
    /// `trapq_set_position(trapq, print_time, x, y, z)`.
    fn trapq_set_position(&mut self, tq: TrapqId, print_time: f64, pos: [f64; 3]);
    /// `trapq_finalize_moves(trapq, print_time, clear_history_time)`.
    fn trapq_finalize_moves(&mut self, tq: TrapqId, print_time: f64, clear_history_time: f64);
    /// `steppersyncmgr_gen_steps(mgr, flush_time, step_gen_time,
    /// clear_history_time)`: generate and queue steps for every stepper.
    /// Err(queue name) is a nonzero return (an internal stepcompress
    /// error; klippy shuts down).
    fn gen_steps(&mut self, flush_time: f64, step_gen_time: f64, clear_history_time: f64)
        -> Result<(), String>;
    /// `itersolve_get_gen_steps_pre_active()` / `_post_active()` of every
    /// stepper with a trapq, in syncemitter order
    /// (motion_queuing.check_step_generation_scan_windows). Input
    /// shaping and pressure advance smoothing make these nonzero.
    fn scan_windows(&self) -> Vec<(f64, f64)> {
        Vec::new()
    }
}

/// A sink that drops everything (for planning-only use).
#[derive(Default)]
pub struct NullSink;

impl MoveSink for NullSink {
    fn trapq_alloc(&mut self, _id: TrapqId) {}
    fn trapq_append(&mut self, _tq: TrapqId, _m: &TrapqMove) {}
    fn trapq_set_position(&mut self, _tq: TrapqId, _t: f64, _p: [f64; 3]) {}
    fn trapq_finalize_moves(&mut self, _tq: TrapqId, _t: f64, _c: f64) {}
    fn gen_steps(&mut self, _f: f64, _s: f64, _c: f64) -> Result<(), String> {
        Ok(())
    }
}

/// One recorded sink call.
#[derive(Clone, Debug, PartialEq)]
pub enum SinkCall {
    Append(TrapqId, TrapqMove),
    SetPosition(TrapqId, f64, [f64; 3]),
    Finalize(TrapqId, f64, f64),
    GenSteps(f64, f64, f64),
}

/// A sink that records every call (tests, and for comparing against the
/// oracle).
#[derive(Default)]
pub struct RecordingSink {
    pub calls: Vec<SinkCall>,
}

impl MoveSink for RecordingSink {
    fn trapq_alloc(&mut self, _id: TrapqId) {}
    fn trapq_append(&mut self, tq: TrapqId, m: &TrapqMove) {
        self.calls.push(SinkCall::Append(tq, *m));
    }
    fn trapq_set_position(&mut self, tq: TrapqId, t: f64, p: [f64; 3]) {
        self.calls.push(SinkCall::SetPosition(tq, t, p));
    }
    fn trapq_finalize_moves(&mut self, tq: TrapqId, t: f64, c: f64) {
        self.calls.push(SinkCall::Finalize(tq, t, c));
    }
    fn gen_steps(&mut self, f: f64, s: f64, c: f64) -> Result<(), String> {
        self.calls.push(SinkCall::GenSteps(f, s, c));
        Ok(())
    }
}
