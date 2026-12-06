//! toolhead.py `ToolHead`: velocity limits, the move queue, print_time
//! tracking and flushing; and the flush/drip half of
//! extras/motion_queuing.py that calls back into the toolhead.
//!
//! The chelper calls (trapq_append, trapq_set_position,
//! trapq_finalize_moves, steppersyncmgr_gen_steps) go to the
//! [`MoveSink`]; klippy's events go to the [`ToolheadObserver`].

use crate::config::{Bounds, Config};
use crate::error::{CommandError, ConfigError};
use crate::extruder::{DummyExtruder, ExtraAxis, PrinterExtruder};
use crate::gcode_move::SharedTransform;
use crate::kinematics::{Kinematics, load_kinematics};
use crate::lookahead::{LookAheadQueue, Move, MoveLimits};
use crate::motion_queuing::*;
use crate::py;
use crate::reactor::{DripCompletion, McuClock, NEVER, NOW, Reactor, TimerCell};
use crate::sink::{MoveSink, TrapqId, TrapqMove};

pub const BUFFER_TIME_HIGH: f64 = 1.0;
pub const BUFFER_TIME_START: f64 = 0.250;
pub const PRIMING_CMD_TIME: f64 = 0.100;

/// toolhead.special_queuing_state
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum QueuingState {
    /// "" (moves flow to the trapq as lookahead allows)
    Main,
    NeedPrime,
    Priming,
}

impl QueuingState {
    pub fn as_str(&self) -> &'static str {
        match self {
            QueuingState::Main => "",
            QueuingState::NeedPrime => "NeedPrime",
            QueuingState::Priming => "Priming",
        }
    }
}

/// klippy events the toolhead sends (printer.send_event), and the
/// register_lookahead_callback callbacks. Default: ignore.
pub trait ToolheadObserver {
    /// "toolhead:sync_print_time"
    fn sync_print_time(&mut self, _curtime: f64, _est_print_time: f64, _print_time: f64) {}
    /// a register_lookahead_callback(id) callback, with its print time
    fn lookahead_callback(&mut self, _id: u64, _print_time: f64) {}
    /// printer.invoke_shutdown(msg)
    fn shutdown(&mut self, _msg: &str) {}
}

pub struct NullObserver;
impl ToolheadObserver for NullObserver {}

/// The root a pausing planner call runs on. toolhead.py pauses inside its
/// methods (_check_pause, wait_moves, motion_queuing._await_flush_time,
/// drip_update_time's completion wait); here those calls are functions
/// over the root: the toolhead computes "pause until T", gives up its
/// borrow, the root pauses (other greenlets may use the toolhead
/// meanwhile) and calls back in. kiln-host's Host is a root; the ToolHead
/// itself is one too (its own `reactor.pause`), which keeps the method
/// API for kiln-motion's replay.
pub trait ThHost {
    fn th(&mut self) -> &mut ToolHead;
    /// reactor.pause(waketime): the time it woke up
    fn pause(&mut self, waketime: f64) -> f64;
    /// the host itself, for a transform that calls back into it
    /// (tuning_tower's run_script_from_command); None by default
    fn as_any(&mut self) -> Option<&mut dyn std::any::Any> {
        None
    }
    /// A module's wrapper around kin.check_move (Kiln's ad5x_envelope
    /// replaces the kinematics' check_move with one that calls it first):
    /// the extra check, run after kin.check_move in move() and
    /// drip_move(). None by default.
    fn check_move_extra(&mut self, _mv: &Move) -> Result<(), CommandError> {
        Ok(())
    }
}

impl ThHost for ToolHead {
    fn th(&mut self) -> &mut ToolHead {
        self
    }
    fn pause(&mut self, waketime: f64) -> f64 {
        self.reactor_pause(waketime)
    }
}

/// _check_pause()'s loop step
enum PauseStep {
    /// pause until then
    Pause(f64),
    /// leave the loop
    Break,
    /// return from _check_pause
    Return,
}

/// `class ToolHead` (plus PrinterMotionQueuing's state in `mq`).
pub struct ToolHead {
    pub reactor: Box<dyn Reactor>,
    pub mcu: Box<dyn McuClock>,
    pub sink: Box<dyn MoveSink>,
    pub observer: Box<dyn ToolheadObserver>,
    pub kin: Box<dyn Kinematics>,
    pub extra_axes: Vec<Box<dyn ExtraAxis>>,
    pub mq: MotionQueuing,
    pub lookahead: LookAheadQueue,
    pub commanded_pos: Vec<f64>,
    // Velocity and acceleration control
    pub max_velocity: f64,
    pub max_accel: f64,
    pub min_cruise_ratio: f64,
    pub square_corner_velocity: f64,
    pub junction_deviation: f64,
    pub mcr_pseudo_accel: f64,
    // Input stall detection
    pub check_stall_time: f64,
    pub print_stall: u64,
    // Input pause tracking
    pub can_pause: bool,
    pub need_check_pause: f64,
    // Print time tracking
    pub print_time: f64,
    pub special_queuing_state: QueuingState,
    /// priming_timer: None = not registered, Some(its waketime)
    pub priming_timer: Option<TimerCell>,
    pub trapq: TrapqId,
    /// register_lookahead_callback callbacks of modules outside the
    /// observer (output_pin, led): a hook that knows the id runs it and
    /// returns true; other ids go to the observer.
    pub lookahead_hooks: Vec<Box<dyn FnMut(u64, f64) -> bool>>,
    /// Extra flush callbacks (motion_queuing.register_flush_callback
    /// without can_add_trapq), called after the toolhead's own.
    pub flush_callbacks: Vec<Box<dyn FnMut(f64, f64)>>,
    /// The transform under gcode_move's own while that one runs
    /// (exclude_object's next_transform: bed_mesh's, set by GCodeMove):
    /// move() and get_position() go through it. Taken out while it runs,
    /// so its own toolhead.move calls reach the toolhead.
    pub next_transform: std::cell::Cell<Option<SharedTransform>>,
}

impl ToolHead {
    /// ToolHead.__init__ with its kinematics and, if the config has an
    /// [extruder] section, kinematics.extruder.add_printer_objects
    /// (PrinterExtruder + toolhead.set_extruder(extruder, 0.)).
    pub fn from_config(
        cfg: &Config,
        reactor: Box<dyn Reactor>,
        mcu: Box<dyn McuClock>,
        mut sink: Box<dyn MoveSink>,
        observer: Box<dyn ToolheadObserver>,
    ) -> Result<ToolHead, ConfigError> {
        let p = cfg.section("printer");
        let max_velocity = p.getfloat("max_velocity", None, Bounds { above: Some(0.), ..Default::default() })?;
        let max_accel = p.getfloat("max_accel", None, Bounds { above: Some(0.), ..Default::default() })?;
        let min_cruise_ratio = p.getfloat(
            "minimum_cruise_ratio",
            Some(0.5),
            Bounds { below: Some(1.), minval: Some(0.), ..Default::default() },
        )?;
        let square_corner_velocity = p.getfloat(
            "square_corner_velocity",
            Some(5.),
            Bounds { minval: Some(0.), ..Default::default() },
        )?;
        let is_fileoutput = mcu.is_fileoutput();
        let mut mq = MotionQueuing::new(is_fileoutput);
        let trapq = mq.allocate_trapq();
        sink.trapq_alloc(trapq);
        let kin = load_kinematics(cfg, max_velocity, max_accel)?;
        let mut lookahead = LookAheadQueue::new();
        lookahead.set_flush_time(BUFFER_TIME_HIGH);
        let mut th = ToolHead {
            reactor,
            mcu,
            sink,
            observer,
            kin,
            extra_axes: vec![Box::new(DummyExtruder)],
            mq,
            lookahead,
            commanded_pos: vec![0., 0., 0., 0.],
            max_velocity,
            max_accel,
            min_cruise_ratio,
            square_corner_velocity,
            junction_deviation: 0.,
            mcr_pseudo_accel: 0.,
            check_stall_time: 0.,
            print_stall: 0,
            can_pause: !is_fileoutput,
            need_check_pause: -1.,
            print_time: 0.,
            special_queuing_state: QueuingState::NeedPrime,
            priming_timer: None,
            lookahead_hooks: Vec::new(),
            trapq,
            flush_callbacks: Vec::new(),
            next_transform: std::cell::Cell::new(None),
        };
        th.calc_junction_deviation();
        if cfg.has_section("extruder") {
            let etq = th.mq.allocate_trapq();
            th.sink.trapq_alloc(etq);
            let ext = PrinterExtruder::from_config(cfg, "extruder", max_velocity, max_accel, etq)?;
            th.set_extruder(Box::new(ext), 0.);
        }
        Ok(th)
    }

    fn move_limits(&self) -> MoveLimits {
        MoveLimits {
            max_velocity: self.max_velocity,
            max_accel: self.max_accel,
            junction_deviation: self.junction_deviation,
            mcr_pseudo_accel: self.mcr_pseudo_accel,
        }
    }

    // ---- Print time tracking ----

    /// _advance_move_time(next_print_time)
    fn advance_move_time(&mut self, next_print_time: f64) {
        self.print_time = py::max2(self.print_time, next_print_time);
    }

    /// _calc_print_time()
    fn calc_print_time(&mut self) {
        let curtime = self.reactor.monotonic();
        let est_print_time = self.mcu.estimated_print_time(curtime);
        let kin_time = self.mq.calc_step_gen_restart(est_print_time);
        let min_print_time = py::max2(est_print_time + BUFFER_TIME_START, kin_time);
        if min_print_time > self.print_time {
            self.print_time = min_print_time;
            self.observer.sync_print_time(curtime, est_print_time, self.print_time);
        }
    }

    /// _process_lookahead(lazy)
    fn process_lookahead(&mut self, lazy: bool) {
        let moves = self.lookahead.flush(lazy);
        if moves.is_empty() {
            return;
        }
        // Resync print_time if necessary
        if self.special_queuing_state != QueuingState::Main {
            // Transition from "NeedPrime"/"Priming" state to main state
            self.special_queuing_state = QueuingState::Main;
            self.need_check_pause = -1.;
            self.calc_print_time();
        }
        // Queue moves into trapezoid motion queue (trapq)
        let mut next_move_time = self.print_time;
        for mv in &moves {
            if mv.is_kinematic_move {
                self.sink.trapq_append(self.trapq, &trapq_move(next_move_time, mv));
            }
            for (e_index, ea) in self.extra_axes.iter_mut().enumerate() {
                if py::truthy(mv.axes_d[e_index + 3]) {
                    ea.process_move(next_move_time, mv, e_index + 3, self.sink.as_mut());
                }
            }
            next_move_time = next_move_time + mv.accel_t + mv.cruise_t + mv.decel_t;
            for &cb in &mv.timing_callbacks {
                self.lookahead_callback(cb, next_move_time);
            }
        }
        // Generate steps for moves
        self.advance_move_time(next_move_time);
        self.mq.note_mcu_movequeue_activity(next_move_time, true);
    }

    /// _flush_lookahead(is_runout)
    fn flush_lookahead(&mut self, is_runout: bool) {
        // Transit from "NeedPrime"/"Priming"/main state to "NeedPrime"
        let prev_print_time = self.print_time;
        self.process_lookahead(false);
        self.special_queuing_state = QueuingState::NeedPrime;
        self.need_check_pause = -1.;
        self.lookahead.set_flush_time(BUFFER_TIME_HIGH);
        self.check_stall_time = 0.;
        if is_runout && prev_print_time != self.print_time {
            self.check_stall_time = self.print_time;
        }
    }

    /// _handle_step_flush(flush_time, step_gen_time): motion_queuing's
    /// flush callback
    fn handle_step_flush(&mut self, _flush_time: f64, step_gen_time: f64) {
        if self.special_queuing_state != QueuingState::Main {
            return;
        }
        // In "main" state - flush lookahead if buffer runs low
        let kin_flush_delay = self.mq.get_kin_flush_delay();
        if step_gen_time >= self.print_time - kin_flush_delay - 0.001 {
            self.flush_lookahead(true);
        }
    }

    /// flush_step_generation()
    pub fn flush_step_generation(&mut self) -> Result<(), CommandError> {
        flush_step_generation(self)
    }

    /// get_last_move_time()
    pub fn get_last_move_time(&mut self) -> f64 {
        if self.special_queuing_state != QueuingState::Main {
            self.flush_lookahead(false);
            self.calc_print_time();
        } else {
            self.process_lookahead(false);
        }
        self.print_time
    }

    /// _priming_handler(eventtime): the priming timer
    fn priming_handler(&mut self, _eventtime: f64) -> f64 {
        // reactor.unregister_timer(self.priming_timer)
        self.reactor.unregister_priming_timer();
        self.priming_timer = None;
        if self.special_queuing_state == QueuingState::Priming {
            self.flush_lookahead(true);
        }
        NEVER
    }

    /// _check_priming_state(eventtime)
    fn check_priming_state(&mut self, eventtime: f64) {
        if self.lookahead.is_empty() {
            // In "NeedPrime" state and can remain there
            return;
        }
        let est_print_time = self.mcu.estimated_print_time(eventtime);
        if py::truthy(self.check_stall_time) {
            // Was in "NeedPrime" state and got there from idle input
            if est_print_time < self.check_stall_time {
                self.print_stall += 1;
            }
            self.check_stall_time = 0.;
        }
        // Transition from "NeedPrime"/"Priming" state to "Priming" state
        self.special_queuing_state = QueuingState::Priming;
        self.need_check_pause = -1.;
        if self.priming_timer.is_none() {
            // reactor.register_timer(self._priming_handler)
            let cell = TimerCell::new(NEVER);
            self.reactor.register_priming_timer(cell.clone());
            self.priming_timer = Some(cell);
        }
        let will_pause_time = self.print_time - est_print_time - BUFFER_TIME_HIGH;
        let wtime = eventtime + py::max2(0., will_pause_time) + PRIMING_CMD_TIME;
        // reactor.update_timer(self.priming_timer, wtime)
        if let Some(c) = &self.priming_timer {
            c.set(wtime);
        }
    }

    /// _check_pause() up to its loop: the eventtime
    fn check_pause_begin(&mut self) -> f64 {
        let eventtime = self.reactor.monotonic();
        if self.special_queuing_state != QueuingState::Main {
            // In "NeedPrime"/"Priming" state - update priming expiration timer
            self.check_priming_state(eventtime);
        }
        eventtime
    }

    /// _check_pause()'s loop body: check if there are lots of queued moves
    /// and pause if so
    fn check_pause_step(&mut self, eventtime: f64) -> PauseStep {
        let est_print_time = self.mcu.estimated_print_time(eventtime);
        let mut pause_time = self.print_time - est_print_time - BUFFER_TIME_HIGH;
        if pause_time <= 0. {
            return PauseStep::Break;
        }
        if !self.can_pause {
            self.need_check_pause = NEVER;
            return PauseStep::Return;
        }
        pause_time = py::max2(0.005, py::min2(1., pause_time));
        PauseStep::Pause(eventtime + pause_time)
    }

    /// _check_pause() after its loop: true to yield (pause NOW)
    fn check_pause_end(&mut self, did_pause: bool) -> bool {
        if self.special_queuing_state == QueuingState::Main {
            // In main state - defer pause checking
            self.need_check_pause = self.print_time;
            // May be falling behind - yield to avoid starving other tasks
            return !did_pause;
        }
        false
    }

    // ---- Movement commands ----

    /// get_position()
    pub fn get_position(&self) -> Vec<f64> {
        // exclude_object's next_transform.get_position()
        // (taken out while it runs: its own toolhead.get_position comes
        // here)
        if let Some(t) = self.next_transform.take() {
            let pos = t.get_position(self);
            self.next_transform.set(Some(t));
            return pos;
        }
        self.commanded_pos.clone()
    }

    /// set_position(newpos, homing_axes). The caller then sends
    /// "toolhead:set_position" (gcode_move.reset_last_position).
    pub fn set_position(&mut self, newpos: &[f64], homing_axes: &str) -> Result<(), CommandError> {
        set_position(self, newpos, homing_axes)
    }

    /// set_position() after its flush_step_generation
    fn set_position_end(&mut self, newpos: &[f64], homing_axes: &str) {
        self.sink.trapq_set_position(self.trapq, self.print_time, [newpos[0], newpos[1], newpos[2]]);
        self.commanded_pos[..3].copy_from_slice(&newpos[..3]);
        self.kin.set_position(newpos, homing_axes);
    }

    /// limit_next_junction_speed(speed)
    pub fn limit_next_junction_speed(&mut self, speed: f64) {
        if let Some(last_move) = self.lookahead.get_last() {
            last_move.limit_next_junction_speed(speed);
        }
    }

    /// move(newpos, speed)
    pub fn move_to(&mut self, newpos: &[f64], speed: f64) -> Result<(), CommandError> {
        move_to(self, newpos, speed)
    }

    /// move() up to its kin.check_move: None when the move has no length
    fn move_begin(&mut self, newpos: &[f64], speed: f64) -> Result<Option<Move>, CommandError> {
        let mut mv = Move::new(&self.move_limits(), &self.commanded_pos, newpos, speed);
        if !py::truthy(mv.move_d) {
            return Ok(None);
        }
        if mv.is_kinematic_move {
            self.kin.check_move(&mut mv)?;
        }
        Ok(Some(mv))
    }

    /// move() after kin.check_move, up to its _check_pause: true if it
    /// must check
    fn move_end(&mut self, mut mv: Move) -> Result<bool, CommandError> {
        for (e_index, ea) in self.extra_axes.iter_mut().enumerate() {
            if py::truthy(mv.axes_d[e_index + 3]) {
                ea.check_move(&mut mv, e_index + 3)?;
            }
        }
        self.commanded_pos = mv.end_pos.clone();
        let want_flush = self.lookahead.add_move(mv, &self.extra_axes);
        if want_flush {
            self.process_lookahead(true);
        }
        Ok(self.print_time > self.need_check_pause)
    }

    /// manual_move(coord, speed). The caller then sends
    /// "toolhead:manual_move".
    pub fn manual_move(&mut self, coord: &[Option<f64>], speed: f64) -> Result<(), CommandError> {
        manual_move(self, coord, speed)
    }

    /// dwell(delay)
    pub fn dwell(&mut self, delay: f64) {
        dwell(self, delay)
    }

    /// wait_moves()
    pub fn wait_moves(&mut self) {
        wait_moves(self)
    }

    /// wait_moves()'s loop condition: true to pause again
    fn wait_moves_more(&mut self, eventtime: f64) -> bool {
        (self.special_queuing_state == QueuingState::Main
            || self.print_time >= self.mcu.estimated_print_time(eventtime))
            && self.can_pause
    }

    /// set_extruder(extruder, extrude_pos)
    pub fn set_extruder(&mut self, extruder: Box<dyn ExtraAxis>, extrude_pos: f64) {
        self.extra_axes[0] = extruder;
        self.commanded_pos[3] = extrude_pos;
    }

    /// get_extruder()
    pub fn get_extruder(&mut self) -> &mut dyn ExtraAxis {
        self.extra_axes[0].as_mut()
    }

    // ---- Homing "drip move" handling ----

    /// _drip_load_trapq(submit_move)
    fn drip_load_trapq(&mut self, submit_move: Move) -> (f64, f64) {
        // Queue move into trapezoid motion queue (trapq)
        if py::truthy(submit_move.move_d) {
            self.commanded_pos = submit_move.end_pos.clone();
            self.lookahead.add_move(submit_move, &self.extra_axes);
        }
        let moves = self.lookahead.flush(false);
        self.calc_print_time();
        let start_time = self.print_time;
        let mut end_time = self.print_time;
        for mv in &moves {
            self.sink.trapq_append(self.trapq, &trapq_move(end_time, mv));
            end_time = end_time + mv.accel_t + mv.cruise_t + mv.decel_t;
        }
        self.lookahead.reset();
        (start_time, end_time)
    }

    /// drip_move(newpos, speed, drip_completion)
    pub fn drip_move(
        &mut self,
        newpos: &[f64],
        speed: f64,
        completion: &mut dyn DripCompletion,
    ) -> Result<(), CommandError> {
        drip_move(self, newpos, speed, completion)
    }

    // ---- Misc commands ----

    /// stats(eventtime)
    pub fn stats(&mut self, eventtime: f64) -> (bool, String) {
        let est_print_time = self.mcu.estimated_print_time(eventtime);
        let buffer_time = self.print_time - est_print_time;
        let is_active = buffer_time > -60. || self.special_queuing_state == QueuingState::Main;
        (
            is_active,
            format!(
                "print_time={} buffer_time={} print_stall={}",
                py::fmt_f(self.print_time, 3),
                py::fmt_f(py::max2(buffer_time, 0.), 3),
                self.print_stall
            ),
        )
    }

    /// check_busy(eventtime)
    pub fn check_busy(&mut self, eventtime: f64) -> (f64, f64, bool) {
        let est_print_time = self.mcu.estimated_print_time(eventtime);
        (self.print_time, est_print_time, self.lookahead.is_empty())
    }

    /// _handle_shutdown()
    pub fn handle_shutdown(&mut self) {
        self.can_pause = false;
        self.lookahead.reset();
        self.mq.handle_shutdown();
    }

    /// register_lookahead_callback(callback): `id` comes back through
    /// ToolheadObserver::lookahead_callback.
    pub fn register_lookahead_callback(&mut self, id: u64) {
        if let Some(last_move) = self.lookahead.get_last() {
            last_move.timing_callbacks.push(id);
            return;
        }
        let t = self.get_last_move_time();
        self.lookahead_callback(id, t);
    }

    /// A register_lookahead_callback callback: a hook's, else the
    /// observer's; then the notes it left for motion_queuing
    fn lookahead_callback(&mut self, id: u64, print_time: f64) {
        if !self.lookahead_hooks.iter_mut().any(|h| h(id, print_time)) {
            self.observer.lookahead_callback(id, print_time);
        }
        self.mq.take_notes();
    }

    /// get_max_velocity()
    pub fn get_max_velocity(&self) -> (f64, f64) {
        (self.max_velocity, self.max_accel)
    }

    /// _calc_junction_deviation()
    fn calc_junction_deviation(&mut self) {
        let scv2 = py::pow2(self.square_corner_velocity);
        self.junction_deviation = scv2 * (2f64.sqrt() - 1.) / self.max_accel;
        self.mcr_pseudo_accel = self.max_accel * (1. - self.min_cruise_ratio);
    }

    /// set_max_velocities(max_velocity, max_accel, square_corner_velocity,
    /// min_cruise_ratio)
    pub fn set_max_velocities(
        &mut self,
        max_velocity: Option<f64>,
        max_accel: Option<f64>,
        square_corner_velocity: Option<f64>,
        min_cruise_ratio: Option<f64>,
    ) -> (f64, f64, f64, f64) {
        if let Some(v) = max_velocity {
            self.max_velocity = v;
        }
        if let Some(v) = max_accel {
            self.max_accel = v;
        }
        if let Some(v) = square_corner_velocity {
            self.square_corner_velocity = v;
        }
        if let Some(v) = min_cruise_ratio {
            self.min_cruise_ratio = v;
        }
        self.calc_junction_deviation();
        (self.max_velocity, self.max_accel, self.square_corner_velocity, self.min_cruise_ratio)
    }

    // ---- motion_queuing.py, the parts that run the flush callbacks ----

    /// motion_queuing._advance_flush_time(want_flush_time, want_step_gen_time)
    fn advance_flush_time(&mut self, want_flush_time: f64, want_step_gen_time: f64) -> Result<(), CommandError> {
        let flush_time = py::max_of(&[
            want_flush_time,
            self.mq.last_flush_time,
            want_step_gen_time - STEPCOMPRESS_FLUSH_TIME,
        ]);
        let step_gen_time = py::max_of(&[want_step_gen_time, self.mq.last_step_gen_time, flush_time]);
        // Invoke flush callbacks (if any)
        self.handle_step_flush(flush_time, step_gen_time);
        for cb in self.flush_callbacks.iter_mut() {
            cb(flush_time, step_gen_time);
            self.mq.take_notes();
        }
        // Determine maximum history to keep
        let trapq_free_time = step_gen_time - self.mq.kin_flush_delay;
        let mut clear_history_time = self.mq.clear_history_time;
        if !self.mq.can_pause {
            clear_history_time = py::max2(0., trapq_free_time - MOVE_HISTORY_EXPIRE);
        }
        // Generate stepper movement and transmit
        if let Err(queue_name) = self.sink.gen_steps(flush_time, step_gen_time, clear_history_time) {
            let msg = "Internal error in stepcompress";
            self.observer.shutdown(&format!("{msg} (queue {queue_name})"));
            return Err(CommandError(msg.into()));
        }
        self.mq.last_flush_time = flush_time;
        self.mq.last_step_gen_time = step_gen_time;
        // Move processed trapq entries to history list, and expire old history
        for i in 0..self.mq.trapqs.len() {
            let tq = self.mq.trapqs[i];
            self.sink.trapq_finalize_moves(tq, trapq_free_time, clear_history_time);
        }
        Ok(())
    }

    /// motion_queuing._await_flush_time(want_flush_time)'s loop body:
    /// the time to pause until, or None to return
    fn await_flush_step(&mut self, want_flush_time: f64) -> Option<f64> {
        if self.mq.last_flush_time >= want_flush_time || !self.mq.can_pause {
            return None;
        }
        let systime = self.reactor.monotonic();
        let est_print_time = self.mcu.estimated_print_time(systime);
        let wait = want_flush_time - BGFLUSH_HIGH_TIME - est_print_time;
        if wait <= 0. {
            return None;
        }
        Some(systime + py::min2(1., wait))
    }

    /// motion_queuing.flush_all_steps()
    pub fn flush_all_steps(&mut self) -> Result<(), CommandError> {
        flush_all_steps(self)
    }

    /// motion_queuing.wipe_trapq(trapq)
    pub fn wipe_trapq(&mut self, tq: TrapqId) {
        // Expire any remaining movement in the trapq (force to history list)
        self.sink.trapq_finalize_moves(tq, NEVER, 0.);
    }

    /// motion_queuing.check_step_generation_scan_windows()
    pub fn check_step_generation_scan_windows(&mut self) {
        let w = self.sink.scan_windows();
        self.mq.check_step_generation_scan_windows(&w);
    }

    /// motion_queuing._flush_handler(eventtime): the flush timer when the
    /// MCU is live
    fn flush_handler(&mut self, eventtime: f64) -> Result<f64, CommandError> {
        let est_print_time = self.mcu.estimated_print_time(eventtime);
        let aggr_sg_time = self.mq.need_step_gen_time - 2. * self.mq.kin_flush_delay;
        if self.mq.last_step_gen_time < aggr_sg_time {
            // Actively stepping - want more aggressive flushing
            let mut want_sg_time = est_print_time + BGFLUSH_SG_HIGH_TIME;
            let batch_time = BGFLUSH_SG_HIGH_TIME - BGFLUSH_SG_LOW_TIME;
            let mut next_batch_time = self.mq.last_step_gen_time + batch_time;
            if next_batch_time > est_print_time {
                // Improve run-to-run reproducibility by batching from last
                if next_batch_time > want_sg_time + 0.005 {
                    // Delay flushing until next wakeup
                    next_batch_time = self.mq.last_step_gen_time;
                }
                want_sg_time = next_batch_time;
            }
            want_sg_time = py::min2(want_sg_time, aggr_sg_time);
            // Flush motion queues (if needed)
            if want_sg_time > self.mq.last_step_gen_time {
                self.advance_flush_time(0., want_sg_time)?;
            }
        } else {
            // Not stepping (or only step remnants) - use relaxed flushing
            let mut want_flush_time = est_print_time + BGFLUSH_HIGH_TIME;
            let max_flush_time = self.mq.need_flush_time + BGFLUSH_EXTRA_TIME;
            want_flush_time = py::min2(want_flush_time, max_flush_time);
            // Flush motion queues (if needed)
            if want_flush_time > self.mq.last_flush_time {
                self.advance_flush_time(want_flush_time, 0.)?;
            }
        }
        // Reschedule timer
        let aggr_sg_time = self.mq.need_step_gen_time - 2. * self.mq.kin_flush_delay;
        let waketime;
        if self.mq.last_step_gen_time < aggr_sg_time {
            waketime = self.mq.last_step_gen_time - BGFLUSH_SG_LOW_TIME;
        } else {
            self.mq.do_kick_flush_timer = true;
            let max_flush_time = self.mq.need_flush_time + BGFLUSH_EXTRA_TIME;
            if self.mq.last_flush_time >= max_flush_time {
                return Ok(NEVER);
            }
            waketime = self.mq.last_flush_time - BGFLUSH_LOW_TIME;
        }
        Ok(eventtime + waketime - est_print_time)
    }

    /// motion_queuing._flush_handler_debug(eventtime): the flush timer in
    /// batch mode (klippy -o)
    fn flush_handler_debug(&mut self, _eventtime: f64) -> Result<f64, CommandError> {
        let faux_time = self.mq.need_flush_time - 1.5;
        let batch_time = BGFLUSH_SG_HIGH_TIME - BGFLUSH_SG_LOW_TIME;
        let mut flush_count = 0u64;
        while self.mq.last_step_gen_time < faux_time {
            let mut target = self.mq.last_step_gen_time + batch_time;
            if flush_count as f64 > 100. && faux_time > target {
                // int((faux_time-target) / batch_time) * batch_time
                target += ((faux_time - target) / batch_time).trunc() * batch_time;
            }
            self.advance_flush_time(0., target)?;
            flush_count += 1;
        }
        if flush_count != 0 {
            return Ok(NOW);
        }
        self.advance_flush_time(self.mq.need_flush_time + BGFLUSH_EXTRA_TIME, 0.)?;
        self.mq.do_kick_flush_timer = true;
        Ok(NEVER)
    }

    /// The priming timer's callback (a host whose reactor runs the
    /// planner's timers: Reactor::register_priming_timer)
    pub fn priming_timer_callback(&mut self, eventtime: f64) -> f64 {
        self.priming_handler(eventtime)
    }

    /// The flush timer callback (motion_queuing picks the handler by
    /// mcu.is_fileoutput(); exceptions shut the printer down).
    pub fn flush_timer_event(&mut self, eventtime: f64) -> f64 {
        let r = if self.mcu.is_fileoutput() {
            self.flush_handler_debug(eventtime)
        } else {
            self.flush_handler(eventtime)
        };
        match r {
            Ok(w) => w,
            Err(_) => {
                let m = if self.mcu.is_fileoutput() {
                    "Exception in flush_handler_debug"
                } else {
                    "Exception in flush_handler"
                };
                self.observer.shutdown(m);
                NEVER
            }
        }
    }

    /// Run the planner's due reactor timers (motion_queuing's flush timer,
    /// then toolhead's priming timer, in registration order) until a pass
    /// runs none; each gets reactor.monotonic() as eventtime.
    pub fn run_due_timers(&mut self) {
        for _ in 0..100000 {
            if !self.run_timers_pass() {
                return;
            }
        }
        panic!("timers never settle");
    }

    /// One reactor timer pass over the planner's timers (reactor.py
    /// `_check_timers`, the planner's part of the list): the flush timer,
    /// then the priming timer if it was registered when the pass began,
    /// each if due. True if one ran.
    pub fn run_timers_pass(&mut self) -> bool {
        let mut ran = false;
        let had_priming = self.priming_timer.is_some();
        if self.mq.flush_timer.get() <= self.reactor.monotonic() {
            ran = true;
            self.mq.flush_timer.set(NEVER);
            let now = self.reactor.monotonic();
            let w = self.flush_timer_event(now);
            self.mq.flush_timer.set(w);
        }
        if had_priming
            && let Some(c) = self.priming_timer.clone()
            && c.get() <= self.reactor.monotonic()
        {
            ran = true;
            c.set(NEVER);
            let now = self.reactor.monotonic();
            let w = self.priming_handler(now);
            if let Some(c) = &self.priming_timer {
                c.set(w);
            }
        }
        ran
    }

    /// reactor.pause(waketime) of the ToolHead as its own root (the
    /// replay's reactor; its timers run through run_due_timers)
    fn reactor_pause(&mut self, waketime: f64) -> f64 {
        self.reactor.pause(waketime)
    }

    /// Wake times of the registered timers, in registration order.
    pub fn timer_waketimes(&self) -> Vec<f64> {
        let mut v = vec![self.mq.flush_timer.get()];
        if let Some(c) = &self.priming_timer {
            v.push(c.get());
        }
        v
    }

}

// ---- the pausing calls, over the root (ThHost) ----

/// toolhead._check_pause()
pub fn check_pause(h: &mut dyn ThHost) {
    let mut eventtime = h.th().check_pause_begin();
    let mut did_pause = false;
    loop {
        match h.th().check_pause_step(eventtime) {
            PauseStep::Break => break,
            PauseStep::Return => return,
            PauseStep::Pause(waketime) => {
                eventtime = h.pause(waketime);
                did_pause = true;
            }
        }
    }
    if h.th().check_pause_end(did_pause) {
        h.pause(NOW);
    }
}

/// toolhead.move(newpos, speed)
pub fn move_to(h: &mut dyn ThHost, newpos: &[f64], speed: f64) -> Result<(), CommandError> {
    // exclude_object's next_transform.move(newpos, speed)
    // (taken out while it runs: its own toolhead.move comes here)
    let next = h.th().next_transform.take();
    if let Some(t) = next {
        let r = t.move_to(h, newpos, speed);
        h.th().next_transform.set(Some(t));
        return r;
    }
    let Some(mv) = h.th().move_begin(newpos, speed)? else {
        return Ok(());
    };
    if mv.is_kinematic_move {
        h.check_move_extra(&mv)?;
    }
    if h.th().move_end(mv)? {
        check_pause(h);
    }
    Ok(())
}

/// toolhead.manual_move(coord, speed). The caller then sends
/// "toolhead:manual_move".
pub fn manual_move(h: &mut dyn ThHost, coord: &[Option<f64>], speed: f64) -> Result<(), CommandError> {
    let mut curpos = h.th().commanded_pos.clone();
    for (i, c) in coord.iter().enumerate() {
        if let Some(v) = c {
            curpos[i] = *v;
        }
    }
    move_to(h, &curpos, speed)
}

/// toolhead.dwell(delay)
pub fn dwell(h: &mut dyn ThHost, delay: f64) {
    let th = h.th();
    th.flush_lookahead(false);
    let next_print_time = th.get_last_move_time() + py::max2(0., delay);
    th.advance_move_time(next_print_time);
    check_pause(h);
}

/// toolhead.wait_moves()
pub fn wait_moves(h: &mut dyn ThHost) {
    let th = h.th();
    th.flush_lookahead(false);
    let mut eventtime = th.reactor.monotonic();
    while h.th().wait_moves_more(eventtime) {
        eventtime = h.pause(eventtime + 0.100);
    }
}

/// motion_queuing._await_flush_time(want_flush_time)
pub fn await_flush_time(h: &mut dyn ThHost, want_flush_time: f64) {
    while let Some(waketime) = h.th().await_flush_step(want_flush_time) {
        h.pause(waketime);
    }
}

/// motion_queuing.flush_all_steps()
pub fn flush_all_steps(h: &mut dyn ThHost) -> Result<(), CommandError> {
    let flush_time = h.th().mq.need_step_gen_time;
    await_flush_time(h, flush_time);
    h.th().advance_flush_time(flush_time, 0.)
}

/// toolhead.flush_step_generation()
pub fn flush_step_generation(h: &mut dyn ThHost) -> Result<(), CommandError> {
    h.th().flush_lookahead(false);
    flush_all_steps(h)
}

/// toolhead.set_position(newpos, homing_axes). The caller then sends
/// "toolhead:set_position" (gcode_move.reset_last_position).
pub fn set_position(h: &mut dyn ThHost, newpos: &[f64], homing_axes: &str) -> Result<(), CommandError> {
    flush_step_generation(h)?;
    h.th().set_position_end(newpos, homing_axes);
    Ok(())
}

/// toolhead.drip_move(newpos, speed, drip_completion)
pub fn drip_move(
    h: &mut dyn ThHost,
    newpos: &[f64],
    speed: f64,
    completion: &mut dyn DripCompletion,
) -> Result<(), CommandError> {
    let th = h.th();
    // Create and verify move is valid
    let mut np: Vec<f64> = newpos[..3].to_vec();
    np.extend_from_slice(&th.commanded_pos[3..]);
    let mut mv = Move::new(&th.move_limits(), &th.commanded_pos, &np, speed);
    if py::truthy(mv.move_d) {
        th.kin.check_move(&mut mv)?;
        h.check_move_extra(&mv)?;
    }
    // Make sure stepper movement doesn't start before nominal start time
    let kin_flush_delay = h.th().mq.get_kin_flush_delay();
    dwell(h, kin_flush_delay);
    // Transmit move in "drip" mode
    let th = h.th();
    th.process_lookahead(false);
    let (start_time, end_time) = th.drip_load_trapq(mv);
    drip_update_time(h, start_time, end_time, completion)?;
    // Move finished; cleanup any remnants on trapq
    let th = h.th();
    let tq = th.trapq;
    th.wipe_trapq(tq);
    Ok(())
}

/// motion_queuing.drip_update_time(start_time, end_time, drip_completion)
/// (also manual_stepper's drip_move)
pub fn drip_update_time(
    h: &mut dyn ThHost,
    start_time: f64,
    end_time: f64,
    completion: &mut dyn DripCompletion,
) -> Result<(), CommandError> {
    h.th().mq.drip_start_times.push(start_time);
    await_flush_time(h, start_time);
    let th = h.th();
    // Disable background flushing from timer
    th.mq.flush_timer.set(NEVER);
    th.mq.do_kick_flush_timer = false;
    th.advance_flush_time(start_time - SDS_CHECK_TIME, start_time)?;
    // Flush in segments until drip_completion signal
    let mut flush_time = start_time;
    while flush_time < end_time {
        if completion.test() {
            break;
        }
        let th = h.th();
        let curtime = th.reactor.monotonic();
        let est_print_time = th.mcu.estimated_print_time(curtime);
        let wait_time = flush_time - est_print_time - DRIP_TIME;
        if wait_time > 0. && th.mq.can_pause {
            // Pause before sending more steps
            completion.wait(curtime + wait_time, &mut |w| h.pause(w));
            continue;
        }
        flush_time = py::min2(flush_time + DRIP_SEGMENT_TIME, end_time);
        th.mq.note_mcu_movequeue_activity(flush_time, true);
        th.advance_flush_time(flush_time - SDS_CHECK_TIME, flush_time)?;
    }
    let th = h.th();
    // Restore background flushing
    th.mq.flush_timer.set(NOW);
    let kfd = th.mq.kin_flush_delay;
    th.advance_flush_time(flush_time + kfd, 0.)?;
    if let Some(i) = th.mq.drip_start_times.iter().position(|&t| t == start_time) {
        th.mq.drip_start_times.remove(i);
    }
    Ok(())
}

/// The trapq_append arguments toolhead.py passes for a kinematic move.
fn trapq_move(print_time: f64, mv: &Move) -> TrapqMove {
    TrapqMove {
        print_time,
        accel_t: mv.accel_t,
        cruise_t: mv.cruise_t,
        decel_t: mv.decel_t,
        start_pos: [mv.start_pos[0], mv.start_pos[1], mv.start_pos[2]],
        axes_r: [mv.axes_r[0], mv.axes_r[1], mv.axes_r[2]],
        start_v: mv.start_v,
        cruise_v: mv.cruise_v,
        accel: mv.accel,
    }
}
