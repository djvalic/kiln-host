//! Behaviour checks of the planner on Kiln's AD5X limits, values worked
//! out by hand from toolhead.py / corexy.py / extruder.py.

use kiln_motion::config::Config;
use kiln_motion::host::MotionHost;
use kiln_motion::reactor::{McuClock, Reactor};
use kiln_motion::sink::{MoveSink, TrapqId, TrapqMove};
use kiln_motion::toolhead::NullObserver;
use std::cell::RefCell;
use std::rc::Rc;

const AD5X: &str = include_str!("data/ad5x.cfg");

struct Clock(f64);
impl Reactor for Clock {
    fn monotonic(&mut self) -> f64 {
        self.0
    }
    fn pause(&mut self, w: f64) -> f64 {
        self.0 = self.0.max(w) + 0.001;
        self.0
    }
}
struct Mcu;
impl McuClock for Mcu {
    fn estimated_print_time(&self, t: f64) -> f64 {
        t - 990.
    }
    fn is_fileoutput(&self) -> bool {
        true
    }
}
#[derive(Clone, Default)]
struct Moves(Rc<RefCell<Vec<(TrapqId, TrapqMove)>>>);
impl MoveSink for Moves {
    fn trapq_alloc(&mut self, _: TrapqId) {}
    fn trapq_append(&mut self, tq: TrapqId, m: &TrapqMove) {
        self.0.borrow_mut().push((tq, *m));
    }
    fn trapq_set_position(&mut self, _: TrapqId, _: f64, _: [f64; 3]) {}
    fn trapq_finalize_moves(&mut self, _: TrapqId, _: f64, _: f64) {}
    fn gen_steps(&mut self, _: f64, _: f64, _: f64) -> Result<(), String> {
        Ok(())
    }
}

fn host() -> (MotionHost, Moves, Rc<RefCell<Vec<String>>>) {
    let moves = Moves::default();
    let out = Rc::new(RefCell::new(Vec::new()));
    let o2 = out.clone();
    let mut h = MotionHost::from_config(
        &Config::parse(AD5X),
        Box::new(Clock(1000.)),
        Box::new(Mcu),
        Box::new(moves.clone()),
        Box::new(NullObserver),
        Box::new(move |m: &str| o2.borrow_mut().push(m.to_string())),
    )
    .unwrap();
    h.set_position(&[110., 110., 10., 0.], "xyz").unwrap();
    (h, moves, out)
}

#[test]
fn ad5x_limits_loaded() {
    let (h, _, _) = host();
    assert_eq!(h.th.get_max_velocity(), (600., 20000.));
    assert_eq!(h.th.min_cruise_ratio, 0.75);
    assert_eq!(h.th.square_corner_velocity, 25.);
    assert_eq!(h.th.mcr_pseudo_accel, 5000.);
    assert_eq!(h.th.kin.axes_min(), [-20., -20., -10.]);
    assert_eq!(h.th.kin.axes_max(), [225., 232., 230.]);
    assert_eq!(h.th.kin.homed_axes(), "xyz");
}

#[test]
fn z_move_is_limited_to_max_z() {
    let (mut h, moves, _) = host();
    h.run_line("G1 Z20 F6000").unwrap();
    h.th.flush_step_generation().unwrap();
    let m = moves.0.borrow();
    let (tq, z) = m.last().unwrap();
    assert_eq!(tq.0, 0);
    // max_z_velocity 25, max_z_accel 500
    assert_eq!(z.cruise_v, 25.);
    assert_eq!(z.accel, 500.);
    assert_eq!(z.axes_r, [0., 0., 1.]);
}

#[test]
fn extrude_only_goes_to_extruder_trapq() {
    let (mut h, moves, _) = host();
    h.run_line("M83").unwrap();
    h.run_line("G1 E-0.8 F2400").unwrap();
    h.th.flush_step_generation().unwrap();
    let m = moves.0.borrow();
    assert_eq!(m.len(), 1);
    let (tq, e) = m[0];
    assert_eq!(tq.0, 1);
    assert_eq!(e.start_pos, [0., 0., 0.]);
    assert_eq!(e.axes_r, [1., 0., 0.]);
    // retraction: speed and accel negative (axis_r = -1), 40 mm/s
    assert_eq!(e.cruise_v, -40.);
}

#[test]
fn out_of_range_resets_gcode_position() {
    let (mut h, _, out) = host();
    let e = h.run_line("G1 X226").unwrap_err();
    assert_eq!(e.0, "Move out of range: 226.000 110.000 10.000 [0.000]");
    assert_eq!(out.borrow().last().unwrap(), "!! Move out of range: 226.000 110.000 10.000 [0.000]");
    assert_eq!(h.gm.last_position, vec![110., 110., 10., 0.]);
    h.th.kin.clear_homing_state("x");
    let e = h.run_line("G1 X0").unwrap_err();
    assert!(e.0.starts_with("Must home axis first"));
}

#[test]
fn set_velocity_limit_reports() {
    let (mut h, _, out) = host();
    h.run_line("SET_VELOCITY_LIMIT ACCEL=5000 SQUARE_CORNER_VELOCITY=5").unwrap();
    assert!(out.borrow().is_empty());
    h.run_line("SET_VELOCITY_LIMIT").unwrap();
    assert_eq!(
        out.borrow()[0],
        "// max_velocity: 600.000000\n// max_accel: 5000.000000\n\
         // minimum_cruise_ratio: 0.750000\n// square_corner_velocity: 5.000000"
    );
    assert_eq!(h.th.mcr_pseudo_accel, 1250.);
}

#[test]
fn gcode_offsets() {
    let (mut h, _, out) = host();
    h.run_line("G92 X0 Y0 Z0 E0").unwrap();
    h.run_line("SET_GCODE_OFFSET Z=0.2").unwrap();
    h.run_line("G91").unwrap();
    h.run_line("G1 X5 Y5").unwrap();
    h.run_line("M114").unwrap();
    assert_eq!(out.borrow().last().unwrap(), "X:5.000 Y:5.000 Z:-0.200 E:0.000");
    assert_eq!(h.th.commanded_pos, vec![115., 115., 10., 0.]);
}
