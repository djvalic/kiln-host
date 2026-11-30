//! toolhead.py `Move` and `LookAheadQueue`, function by function.
//!
//! Suffixes as in toolhead.py: _d distance (mm), _v velocity (mm/s), _v2
//! velocity squared, _t time (s), _r ratio. Every expression keeps
//! Python's operation order, so the f64 results are the same bits.

use crate::error::CommandError;
use crate::extruder::ExtraAxis;
use crate::py;

/// toolhead.py LOOKAHEAD_FLUSH_TIME
pub const LOOKAHEAD_FLUSH_TIME: f64 = 0.150;

/// The toolhead values a new Move copies (toolhead.py Move.__init__ reads
/// them off the toolhead).
#[derive(Clone, Copy, Debug)]
pub struct MoveLimits {
    pub max_velocity: f64,
    pub max_accel: f64,
    pub junction_deviation: f64,
    pub mcr_pseudo_accel: f64,
}

/// toolhead.py `class Move`.
#[derive(Clone, Debug)]
pub struct Move {
    pub start_pos: Vec<f64>,
    pub end_pos: Vec<f64>,
    pub accel: f64,
    pub junction_deviation: f64,
    /// register_lookahead_callback ids, fired with the move's end time
    pub timing_callbacks: Vec<u64>,
    pub is_kinematic_move: bool,
    pub axes_d: Vec<f64>,
    pub move_d: f64,
    pub axes_r: Vec<f64>,
    pub min_move_t: f64,
    pub max_start_v2: f64,
    pub max_cruise_v2: f64,
    pub delta_v2: f64,
    pub next_junction_v2: f64,
    pub max_mcr_start_v2: f64,
    pub mcr_delta_v2: f64,
    // set by set_junction
    pub start_v: f64,
    pub cruise_v: f64,
    pub end_v: f64,
    pub accel_t: f64,
    pub cruise_t: f64,
    pub decel_t: f64,
}

impl Move {
    /// Move.__init__(toolhead, start_pos, end_pos, speed)
    pub fn new(lim: &MoveLimits, start_pos: &[f64], end_pos: &[f64], speed: f64) -> Move {
        let mut accel = lim.max_accel;
        let mut velocity = py::min2(speed, lim.max_velocity);
        let mut is_kinematic_move = true;
        // axes_d = [ep - sp for sp, ep in zip(start_pos, end_pos)]
        let mut axes_d: Vec<f64> = start_pos.iter().zip(end_pos).map(|(sp, ep)| ep - sp).collect();
        let mut end_pos: Vec<f64> = end_pos.to_vec();
        let sq: Vec<f64> = axes_d[..3].iter().map(|d| d * d).collect();
        let mut move_d = py::sum(&sq).sqrt();
        let inv_move_d;
        if move_d < 0.000000001 {
            // Extrude only move
            end_pos[0] = start_pos[0];
            end_pos[1] = start_pos[1];
            end_pos[2] = start_pos[2];
            axes_d[0] = 0.;
            axes_d[1] = 0.;
            axes_d[2] = 0.;
            let abs_d: Vec<f64> = axes_d[3..].iter().map(|d| d.abs()).collect();
            move_d = py::max_of(&abs_d);
            let mut inv = 0.;
            if py::truthy(move_d) {
                inv = 1. / move_d;
            }
            inv_move_d = inv;
            accel = 99999999.9;
            velocity = speed;
            is_kinematic_move = false;
        } else {
            inv_move_d = 1. / move_d;
        }
        let axes_r: Vec<f64> = axes_d.iter().map(|d| d * inv_move_d).collect();
        let min_move_t = move_d / velocity;
        Move {
            start_pos: start_pos.to_vec(),
            end_pos,
            accel,
            junction_deviation: lim.junction_deviation,
            timing_callbacks: Vec::new(),
            is_kinematic_move,
            axes_d,
            move_d,
            axes_r,
            min_move_t,
            // Junction speeds are tracked in velocity squared. The
            // delta_v2 is the maximum amount of this squared-velocity
            // that can change in this move.
            max_start_v2: 0.,
            max_cruise_v2: py::pow2(velocity),
            delta_v2: 2.0 * move_d * accel,
            next_junction_v2: 999999999.9,
            // Setup for minimum_cruise_ratio checks
            max_mcr_start_v2: 0.,
            mcr_delta_v2: 2.0 * move_d * lim.mcr_pseudo_accel,
            start_v: 0.,
            cruise_v: 0.,
            end_v: 0.,
            accel_t: 0.,
            cruise_t: 0.,
            decel_t: 0.,
        }
    }

    /// Move.limit_speed(speed, accel)
    pub fn limit_speed(&mut self, speed: f64, accel: f64) {
        let speed2 = py::pow2(speed);
        if speed2 < self.max_cruise_v2 {
            self.max_cruise_v2 = speed2;
            self.min_move_t = self.move_d / speed;
        }
        self.accel = py::min2(self.accel, accel);
        self.delta_v2 = 2.0 * self.move_d * self.accel;
        self.mcr_delta_v2 = py::min2(self.mcr_delta_v2, self.delta_v2);
    }

    /// Move.limit_next_junction_speed(speed)
    pub fn limit_next_junction_speed(&mut self, speed: f64) {
        self.next_junction_v2 = py::min2(self.next_junction_v2, py::pow2(speed));
    }

    /// Move.move_error(msg)
    pub fn move_error(&self, msg: &str) -> CommandError {
        let ep = &self.end_pos;
        CommandError(format!(
            "{}: {} {} {} [{}]",
            msg,
            py::fmt_f(ep[0], 3),
            py::fmt_f(ep[1], 3),
            py::fmt_f(ep[2], 3),
            py::fmt_f(ep[3], 3)
        ))
    }

    /// Move.move_error() with the default message
    pub fn range_error(&self) -> CommandError {
        self.move_error("Move out of range")
    }

    /// Move.calc_junction(prev_move)
    pub fn calc_junction(&mut self, prev_move: &Move, extra_axes: &[Box<dyn ExtraAxis>]) {
        if !self.is_kinematic_move || !prev_move.is_kinematic_move {
            return;
        }
        // Allow extra axes to calculate maximum junction
        let mut lst = vec![
            self.max_cruise_v2,
            prev_move.max_cruise_v2,
            prev_move.next_junction_v2,
            prev_move.max_start_v2 + prev_move.delta_v2,
        ];
        for (e_index, ea) in extra_axes.iter().enumerate() {
            lst.push(ea.calc_junction(prev_move, self, e_index + 3));
        }
        let mut max_start_v2 = py::min_of(&lst);
        // Find max velocity using "approximated centripetal velocity"
        let axes_r = &self.axes_r;
        let prev_axes_r = &prev_move.axes_r;
        let junction_cos_theta = -(axes_r[0] * prev_axes_r[0]
            + axes_r[1] * prev_axes_r[1]
            + axes_r[2] * prev_axes_r[2]);
        let sin_theta_d2 = py::max2(0.5 * (1.0 - junction_cos_theta), 0.).sqrt();
        let cos_theta_d2 = py::max2(0.5 * (1.0 + junction_cos_theta), 0.).sqrt();
        let one_minus_sin_theta_d2 = 1. - sin_theta_d2;
        if one_minus_sin_theta_d2 > 0. && cos_theta_d2 > 0. {
            let r_jd = sin_theta_d2 / one_minus_sin_theta_d2;
            let move_jd_v2 = r_jd * self.junction_deviation * self.accel;
            let pmove_jd_v2 = r_jd * prev_move.junction_deviation * prev_move.accel;
            // Approximated circle must contact moves no further than mid-move
            //   centripetal_v2 = .5 * self.move_d * self.accel * tan_theta_d2
            let quarter_tan_theta_d2 = 0.25 * sin_theta_d2 / cos_theta_d2;
            let move_centripetal_v2 = self.delta_v2 * quarter_tan_theta_d2;
            let pmove_centripetal_v2 = prev_move.delta_v2 * quarter_tan_theta_d2;
            max_start_v2 = py::min_of(&[
                max_start_v2,
                move_jd_v2,
                pmove_jd_v2,
                move_centripetal_v2,
                pmove_centripetal_v2,
            ]);
        }
        // Apply limits
        self.max_start_v2 = max_start_v2;
        self.max_mcr_start_v2 =
            py::min2(max_start_v2, prev_move.max_mcr_start_v2 + prev_move.mcr_delta_v2);
    }

    /// Move.set_junction(start_v2, cruise_v2, end_v2)
    pub fn set_junction(&mut self, start_v2: f64, cruise_v2: f64, end_v2: f64) {
        // Determine accel, cruise, and decel portions of the move distance
        let half_inv_accel = 0.5 / self.accel;
        let accel_d = (cruise_v2 - start_v2) * half_inv_accel;
        let decel_d = (cruise_v2 - end_v2) * half_inv_accel;
        let cruise_d = self.move_d - accel_d - decel_d;
        // Determine move velocities
        let start_v = start_v2.sqrt();
        let cruise_v = cruise_v2.sqrt();
        let end_v = end_v2.sqrt();
        self.start_v = start_v;
        self.cruise_v = cruise_v;
        self.end_v = end_v;
        // Determine time spent in each portion of move (time is the
        // distance divided by average velocity)
        self.accel_t = accel_d / ((start_v + cruise_v) * 0.5);
        self.cruise_t = cruise_d / cruise_v;
        self.decel_t = decel_d / ((end_v + cruise_v) * 0.5);
    }
}

/// toolhead.py `class LookAheadQueue`: pending moves and the look-ahead
/// across them.
#[derive(Debug)]
pub struct LookAheadQueue {
    pub queue: Vec<Move>,
    pub junction_flush: f64,
}

impl Default for LookAheadQueue {
    fn default() -> Self {
        Self::new()
    }
}

impl LookAheadQueue {
    pub fn new() -> Self {
        LookAheadQueue { queue: Vec::new(), junction_flush: LOOKAHEAD_FLUSH_TIME }
    }

    pub fn reset(&mut self) {
        self.queue.clear();
        self.junction_flush = LOOKAHEAD_FLUSH_TIME;
    }

    pub fn set_flush_time(&mut self, flush_time: f64) {
        self.junction_flush = flush_time;
    }

    pub fn is_empty(&self) -> bool {
        self.queue.is_empty()
    }

    pub fn get_last(&mut self) -> Option<&mut Move> {
        self.queue.last_mut()
    }

    /// LookAheadQueue.flush(lazy): plan junction speeds and return the
    /// moves that are final.
    pub fn flush(&mut self, lazy: bool) -> Vec<Move> {
        self.junction_flush = LOOKAHEAD_FLUSH_TIME;
        let mut update_flush_count = lazy;
        let queue = &mut self.queue;
        let mut flush_count = queue.len();
        // Traverse queue from last to first move and determine maximum
        // junction speed assuming the robot comes to a complete stop
        // after the last move.
        // junction_info[i] = (start_v2, cruise_v2, next_start_v2)
        let mut junction_info: Vec<(f64, Option<f64>, f64)> = vec![(0., None, 0.); flush_count];
        let mut next_start_v2 = 0.;
        let mut next_mcr_start_v2 = 0.;
        let mut peak_cruise_v2 = 0.;
        let mut pending_cv2_assign = 0usize;
        for i in (0..flush_count).rev() {
            let mv = &queue[i];
            let reachable_start_v2 = next_start_v2 + mv.delta_v2;
            let start_v2 = py::min2(mv.max_start_v2, reachable_start_v2);
            let mut cruise_v2 = None;
            pending_cv2_assign += 1;
            let reach_mcr_start_v2 = next_mcr_start_v2 + mv.mcr_delta_v2;
            let mcr_start_v2 = py::min2(mv.max_mcr_start_v2, reach_mcr_start_v2);
            if mcr_start_v2 < reach_mcr_start_v2 {
                // It's possible for this move to accelerate
                if mcr_start_v2 + mv.mcr_delta_v2 > next_mcr_start_v2 || pending_cv2_assign > 1 {
                    // This move can both accel and decel, or this is a
                    // full accel move followed by a full decel move
                    if update_flush_count && py::truthy(peak_cruise_v2) {
                        flush_count = i + pending_cv2_assign;
                        update_flush_count = false;
                    }
                    peak_cruise_v2 = (mcr_start_v2 + reach_mcr_start_v2) * 0.5;
                }
                cruise_v2 = Some(py::min_of(&[
                    (start_v2 + reachable_start_v2) * 0.5,
                    mv.max_cruise_v2,
                    peak_cruise_v2,
                ]));
                pending_cv2_assign = 0;
            }
            junction_info[i] = (start_v2, cruise_v2, next_start_v2);
            next_start_v2 = start_v2;
            next_mcr_start_v2 = mcr_start_v2;
        }
        if update_flush_count || flush_count == 0 {
            return Vec::new();
        }
        // Traverse queue in forward direction to propagate cruise_v2
        let mut prev_cruise_v2 = 0.;
        for i in 0..flush_count {
            let (start_v2, cruise_v2, next_start_v2) = junction_info[i];
            // This move can't accelerate - propagate cruise_v2 from previous
            let cruise_v2 = cruise_v2.unwrap_or_else(|| py::min2(prev_cruise_v2, start_v2));
            queue[i].set_junction(
                py::min2(start_v2, cruise_v2),
                cruise_v2,
                py::min2(next_start_v2, cruise_v2),
            );
            prev_cruise_v2 = cruise_v2;
        }
        // Remove processed moves from the queue
        queue.drain(..flush_count).collect()
    }

    /// LookAheadQueue.add_move(move): true when enough moves are queued to
    /// reach the target flush time.
    pub fn add_move(&mut self, mut mv: Move, extra_axes: &[Box<dyn ExtraAxis>]) -> bool {
        if let Some(prev) = self.queue.last() {
            mv.calc_junction(prev, extra_axes);
            self.junction_flush -= mv.min_move_t;
            self.queue.push(mv);
            // Check if enough moves have been queued to reach the target
            // flush time.
            return self.junction_flush <= 0.;
        }
        self.queue.push(mv);
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lim() -> MoveLimits {
        // AD5X: 600 mm/s, 20000 mm/s^2, square_corner_velocity 25,
        // minimum_cruise_ratio 0.75
        MoveLimits {
            max_velocity: 600.,
            max_accel: 20000.,
            junction_deviation: py::pow2(25.) * (2f64.sqrt() - 1.) / 20000.,
            mcr_pseudo_accel: 20000. * (1. - 0.75),
        }
    }

    #[test]
    fn move_basics() {
        let m = Move::new(&lim(), &[0., 0., 0., 0.], &[3., 4., 0., 1.], 100.);
        assert_eq!(m.move_d, 5.);
        // d * (1. / move_d), as Python: 3 * 0.2 is 0.6000000000000001
        assert_eq!(m.axes_r, vec![3. * (1. / 5.), 4. * (1. / 5.), 0., 0.2]);
        assert_eq!(m.max_cruise_v2, 10000.);
        assert_eq!(m.min_move_t, 0.05);
        assert!(m.is_kinematic_move);
        // speed above max_velocity is clamped
        let m = Move::new(&lim(), &[0., 0., 0., 0.], &[10., 0., 0., 0.], 1000.);
        assert_eq!(m.max_cruise_v2, 360000.);
    }

    #[test]
    fn extrude_only_move() {
        let m = Move::new(&lim(), &[1., 2., 3., 0.], &[1., 2., 3.0000000000001, -2.], 30.);
        assert!(!m.is_kinematic_move);
        assert_eq!(m.end_pos, vec![1., 2., 3., -2.]);
        assert_eq!(m.move_d, 2.);
        assert_eq!(m.axes_r[3], -1.);
        assert_eq!(m.accel, 99999999.9);
        assert_eq!(m.max_cruise_v2, 900.);
    }

    #[test]
    fn straight_line_junction_is_unlimited_by_angle() {
        let mut a = Move::new(&lim(), &[0., 0., 0., 0.], &[10., 0., 0., 0.], 100.);
        let mut b = Move::new(&lim(), &[10., 0., 0., 0.], &[20., 0., 0., 0.], 100.);
        a.max_start_v2 = 0.;
        b.calc_junction(&a, &[]);
        // collinear: only the cruise and reachable limits apply
        assert_eq!(b.max_start_v2, py::min_of(&[10000., 10000., 999999999.9, a.delta_v2]));
    }

    #[test]
    fn reversal_stops() {
        let a = Move::new(&lim(), &[0., 0., 0., 0.], &[10., 0., 0., 0.], 100.);
        let mut b = Move::new(&lim(), &[10., 0., 0., 0.], &[0., 0., 0., 0.], 100.);
        b.calc_junction(&a, &[]);
        assert_eq!(b.max_start_v2, 0.);
    }

    #[test]
    fn single_move_trapezoid() {
        let mut q = LookAheadQueue::new();
        q.add_move(Move::new(&lim(), &[0., 0., 0., 0.], &[100., 0., 0., 0.], 100.), &[]);
        let moves = q.flush(false);
        assert_eq!(moves.len(), 1);
        let m = &moves[0];
        assert_eq!(m.start_v, 0.);
        assert_eq!(m.cruise_v, 100.);
        assert_eq!(m.end_v, 0.);
        assert_eq!(m.accel_t, 100. / 20000.);
        assert_eq!(m.decel_t, m.accel_t);
        assert!(q.is_empty());
    }

    #[test]
    fn lazy_flush_keeps_tail() {
        let mut q = LookAheadQueue::new();
        let mut x = 0.;
        for _ in 0..50 {
            q.add_move(Move::new(&lim(), &[x, 0., 0., 0.], &[x + 1., 0., 0., 0.], 300.), &[]);
            x += 1.;
        }
        // collinear moves that can still accelerate: lazy flush keeps all
        let n = q.flush(true).len();
        assert_eq!(n + q.queue.len(), 50);
        assert!(!q.is_empty());
        let rest = q.flush(false);
        assert!(q.is_empty());
        assert_eq!(rest.last().unwrap().end_v, 0.);
    }
}
