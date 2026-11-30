//! The Rust side of the motion oracle (tests/motion_ref.py): the same
//! fake reactor, MCU clock and recording sink, the same `@` directives,
//! and the same record lines, so a run can be compared with the Python
//! reference line by line, floats bit for bit.

use crate::config::Config;
use crate::host::MotionHost;
use crate::py::{self, hex};
use crate::reactor::{DripCompletion, McuClock, Reactor};
use crate::sink::{MoveSink, TrapqId, TrapqMove};
use crate::toolhead::ToolheadObserver;
use std::cell::RefCell;
use std::rc::Rc;

type Rec = Rc<RefCell<Vec<String>>>;

/// motion_ref.py EST_OFFSET: estimated_print_time = eventtime - 990
pub const EST_OFFSET: f64 = 990.;
/// motion_ref.py PAUSE_LATENCY: a pause wakes 1 ms late
pub const PAUSE_LATENCY: f64 = 0.001;
const TRAPQ_NAMES: [&str; 2] = ["toolhead", "extruder"];

fn esc(s: &str) -> String {
    s.replace('\\', "\\\\").replace('\n', "\\n")
}

struct FakeReactor {
    now: Rc<RefCell<f64>>,
    rec: Rec,
}

impl Reactor for FakeReactor {
    fn monotonic(&mut self) -> f64 {
        *self.now.borrow()
    }
    fn pause(&mut self, waketime: f64) -> f64 {
        self.rec.borrow_mut().push(format!("W {}", hex(waketime)));
        let mut n = self.now.borrow_mut();
        *n = py::max2(*n, waketime) + PAUSE_LATENCY;
        *n
    }
}

struct FakeMcu {
    fileoutput: bool,
}

impl McuClock for FakeMcu {
    fn estimated_print_time(&self, eventtime: f64) -> f64 {
        eventtime - EST_OFFSET
    }
    fn is_fileoutput(&self) -> bool {
        self.fileoutput
    }
}

struct RecSink {
    rec: Rec,
}

impl MoveSink for RecSink {
    fn trapq_alloc(&mut self, _id: TrapqId) {}
    fn trapq_append(&mut self, tq: TrapqId, m: &TrapqMove) {
        let v = [
            m.print_time,
            m.accel_t,
            m.cruise_t,
            m.decel_t,
            m.start_pos[0],
            m.start_pos[1],
            m.start_pos[2],
            m.axes_r[0],
            m.axes_r[1],
            m.axes_r[2],
            m.start_v,
            m.cruise_v,
            m.accel,
        ];
        let s: Vec<String> = v.iter().map(|x| hex(*x)).collect();
        self.rec.borrow_mut().push(format!("A {} {}", TRAPQ_NAMES[tq.0], s.join(" ")));
    }
    fn trapq_set_position(&mut self, tq: TrapqId, t: f64, p: [f64; 3]) {
        self.rec
            .borrow_mut()
            .push(format!("P {} {} {} {} {}", TRAPQ_NAMES[tq.0], hex(t), hex(p[0]), hex(p[1]), hex(p[2])));
    }
    fn trapq_finalize_moves(&mut self, tq: TrapqId, t: f64, c: f64) {
        self.rec.borrow_mut().push(format!("F {} {} {}", TRAPQ_NAMES[tq.0], hex(t), hex(c)));
    }
    fn gen_steps(&mut self, f: f64, s: f64, c: f64) -> Result<(), String> {
        self.rec.borrow_mut().push(format!("G {} {} {}", hex(f), hex(s), hex(c)));
        Ok(())
    }
}

struct RecObserver {
    rec: Rec,
    names: Rc<RefCell<Vec<String>>>,
}

impl ToolheadObserver for RecObserver {
    fn sync_print_time(&mut self, c: f64, e: f64, p: f64) {
        self.rec.borrow_mut().push(format!("Y {} {} {}", hex(c), hex(e), hex(p)));
    }
    fn lookahead_callback(&mut self, id: u64, t: f64) {
        let name = self.names.borrow()[id as usize].clone();
        self.rec.borrow_mut().push(format!("C {} {}", name, hex(t)));
    }
    fn shutdown(&mut self, msg: &str) {
        self.rec.borrow_mut().push(format!("X {}", esc(msg)));
    }
}

/// motion_ref.py Completion: never completes, wait() is a reactor pause
struct Completion;

impl DripCompletion for Completion {
    fn test(&mut self) -> bool {
        false
    }
    fn wait(&mut self, waketime: f64, pause: &mut dyn FnMut(f64) -> f64) {
        pause(waketime);
    }
}

fn state(h: &mut MotionHost, now: f64) -> String {
    let th = &h.th;
    let gm = &h.gm;
    let mq = &th.mq;
    let timers = th.timer_waketimes();
    let mut vals: Vec<f64> = vec![th.print_time];
    vals.extend(&th.commanded_pos);
    vals.extend(&gm.last_position);
    vals.extend(&gm.base_position);
    vals.extend(&gm.homing_position);
    vals.extend([
        gm.speed,
        gm.speed_factor,
        gm.extrude_factor,
        th.max_velocity,
        th.max_accel,
        th.min_cruise_ratio,
        th.square_corner_velocity,
        th.junction_deviation,
        th.mcr_pseudo_accel,
        th.lookahead.junction_flush,
        th.need_check_pause,
        th.check_stall_time,
        mq.last_flush_time,
        mq.last_step_gen_time,
        mq.need_flush_time,
        mq.need_step_gen_time,
        now,
    ]);
    for (lo, hi) in th.kin.limits() {
        vals.push(lo);
        vals.push(hi);
    }
    vals.extend(&timers);
    let sqs = th.special_queuing_state.as_str();
    let hx: Vec<String> = vals.iter().map(|v| hex(*v)).collect();
    format!(
        "S {} {} {} {} {} {} {} {}",
        if sqs.is_empty() { "-" } else { sqs },
        th.lookahead.queue.len(),
        gm.absolute_coord as i32,
        gm.allow_absolute_extrude as i32,
        mq.do_kick_flush_timer as i32,
        th.print_stall,
        timers.len(),
        hx.join(" ")
    )
}

fn fl(s: &str) -> f64 {
    py::parse_float(s).expect("directive float")
}

/// motion_ref.py run(): one sequence on one config, batch (file output)
/// or live mode. Returns the record lines.
pub fn run(cfg: &Config, seq: &str, live: bool) -> Vec<String> {
    let rec: Rec = Rc::new(RefCell::new(Vec::new()));
    let now = Rc::new(RefCell::new(1000.0f64));
    let names = Rc::new(RefCell::new(Vec::<String>::new()));
    let r2 = rec.clone();
    let mut h = MotionHost::from_config(
        cfg,
        Box::new(FakeReactor { now: now.clone(), rec: rec.clone() }),
        Box::new(FakeMcu { fileoutput: !live }),
        Box::new(RecSink { rec: rec.clone() }),
        Box::new(RecObserver { rec: rec.clone(), names: names.clone() }),
        Box::new(move |m: &str| r2.borrow_mut().push(format!("R {}", esc(m)))),
    )
    .expect("config");
    rec.borrow_mut().clear();
    for (i, line) in seq.split('\n').enumerate() {
        let lineno = i + 1;
        if py::strip(line).is_empty() || line.starts_with('#') {
            continue;
        }
        rec.borrow_mut().push(format!("L {lineno}"));
        let r = if let Some(d) = line.strip_prefix('@') {
            directive(&mut h, d, &rec, &now, &names)
        } else {
            h.run_line(line)
        };
        if let Err(e) = r {
            rec.borrow_mut().push(format!("E {}", esc(&e.0)));
        }
        let n = *now.borrow();
        let s = state(&mut h, n);
        rec.borrow_mut().push(s);
    }
    rec.take()
}

fn directive(
    h: &mut MotionHost,
    d: &str,
    rec: &Rec,
    now: &Rc<RefCell<f64>>,
    names: &Rc<RefCell<Vec<String>>>,
) -> Result<(), crate::error::CommandError> {
    let args: Vec<&str> = d.split_whitespace().collect();
    let opt = |s: &str| if s == "_" { None } else { Some(fl(s)) };
    match args[0] {
        "SETPOS" => {
            let axes = if args[1] == "-" { "" } else { args[1] };
            let pos: Vec<f64> = args[2..6].iter().map(|s| fl(s)).collect();
            h.set_position(&pos, axes)?;
        }
        "UNHOME" => h.th.kin.clear_homing_state(args[1]),
        "COLD" | "HOT" => {
            let ext = h.th.extra_axes[0]
                .as_any_mut()
                .downcast_mut::<crate::extruder::PrinterExtruder>()
                .expect("extruder");
            ext.can_extrude = args[0] == "HOT";
        }
        "TIME" => {
            let v = fl(&args[1][1..]);
            let mut n = now.borrow_mut();
            if args[1].starts_with('+') {
                *n += v;
            } else {
                *n = v;
            }
        }
        "TIMERS" => h.th.run_due_timers(),
        "FLUSH" => h.th.flush_step_generation()?,
        "LMT" => {
            let t = h.th.get_last_move_time();
            rec.borrow_mut().push(format!("T {}", hex(t)));
        }
        "LACB" => {
            let id = {
                let mut n = names.borrow_mut();
                n.push(args[1].to_string());
                (n.len() - 1) as u64
            };
            h.th.register_lookahead_callback(id);
        }
        "LJS" => h.th.limit_next_junction_speed(fl(args[1])),
        "MANUAL" => {
            let coord: Vec<Option<f64>> = args[1..5].iter().map(|s| opt(s)).collect();
            h.manual_move(&coord, fl(args[5]))?;
        }
        "DWELL" => h.th.dwell(fl(args[1])),
        "WAIT" => h.th.wait_moves(),
        "DRIP" => {
            let pos = [fl(args[1]), fl(args[2]), fl(args[3]), 0.];
            h.drip_move(&pos, fl(args[4]), &mut Completion)?;
        }
        "CALC" => {
            let r = h.th.kin.calc_position([fl(args[1]), fl(args[2]), fl(args[3])]);
            rec.borrow_mut().push(format!("K {} {} {}", hex(r[0]), hex(r[1]), hex(r[2])));
        }
        "STATS" => {
            let n = *now.borrow();
            let (a, m) = h.th.stats(n);
            rec.borrow_mut().push(format!("Q {} {}", a as i32, esc(&m)));
        }
        other => panic!("unknown directive {other}"),
    }
    Ok(())
}
