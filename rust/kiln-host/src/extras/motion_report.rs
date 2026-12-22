//! extras/motion_report.py's status (PrinterMotionReport.get_status): the
//! steppers and trapq lists (filled at klippy:connect), live_position,
//! live_velocity and live_extruder_velocity from the trapqs' history at
//! the primary MCU's estimated print time, refreshed at most every
//! STATUS_REFRESH_TIME.

use std::rc::Rc;

use kiln_chelper::TrapQ;

use crate::printer::Host;
use crate::pyval::PyVal;

/// motion_report.STATUS_REFRESH_TIME
pub const STATUS_REFRESH_TIME: f64 = 0.250;

/// PrinterMotionReport's status state
pub struct MotionReport {
    pub next_status_time: f64,
    pub last_status: PyVal,
    /// dtrapqs (name order as `sorted(self.dtrapqs.keys())` needs it is
    /// applied in the status)
    pub dtrapqs: Vec<(String, Rc<TrapQ>)>,
}

/// gcode.Coord of floats
fn coord(v: &[f64]) -> PyVal {
    PyVal::List(v.iter().map(|x| PyVal::Float(*x)).collect())
}

impl Default for MotionReport {
    // PrinterMotionReport.__init__
    fn default() -> Self {
        MotionReport {
            next_status_time: 0.,
            last_status: PyVal::dict(vec![
                ("live_position", coord(&[0., 0., 0.])),
                ("live_velocity", PyVal::Float(0.)),
                ("live_extruder_velocity", PyVal::Float(0.)),
                ("steppers", PyVal::List(Vec::new())),
                ("trapq", PyVal::List(Vec::new())),
            ]),
            dtrapqs: Vec::new(),
        }
    }
}

/// DumpTrapQ.get_trapq_position(print_time): (pos, velocity)
fn get_trapq_position(tq: &TrapQ, print_time: f64) -> Option<([f64; 3], f64)> {
    let data = tq.extract_old(1, 0., print_time);
    let m = data.first()?;
    let rel_time = print_time - m.print_time;
    let move_time = (0f64).max(m.move_t.min(rel_time));
    let dist = (m.start_v + 0.5 * m.accel * move_time) * move_time;
    let pos = [m.start_x + m.x_r * dist, m.start_y + m.y_r * dist, m.start_z + m.z_r * dist];
    let mut velocity = 0.;
    if rel_time >= 0. && rel_time <= m.move_t {
        velocity = m.start_v + m.accel * move_time;
    }
    Some((pos, velocity))
}

fn set(d: &mut PyVal, key: &str, v: PyVal) {
    if let PyVal::Dict(items) = d {
        if let Some(e) = items.iter_mut().find(|(k, _)| matches!(k, PyVal::Str(s) if s == key)) {
            e.1 = v;
        } else {
            items.push((PyVal::str(key), v));
        }
    }
}

impl Host {
    /// PrinterMotionReport._connect: the toolhead's, the extruder's and
    /// the manual steppers' trapqs; the 'steppers' and 'trapq' lists
    pub fn motion_report_connect(&mut self) {
        let mut dtrapqs = Vec::new();
        {
            let w = self.w.borrow();
            dtrapqs.push(("toolhead".to_string(), w.trapqs[self.mh.th.trapq.0].clone()));
        }
        if self.extruder.is_some()
            && let Some(etq) = self.mh.th.get_extruder().trapq()
        {
            let tq = self.w.borrow().trapqs[etq.0].clone();
            dtrapqs.push(("extruder".to_string(), tq));
        }
        for ms in &self.manual {
            dtrapqs.push((ms.name.clone(), ms.trapq.clone()));
        }
        let mut steppers: Vec<String> = self.w.borrow().steppers.iter().map(|s| s.name.clone()).collect();
        kiln_py::sort(&mut steppers);
        let mut tnames: Vec<String> = dtrapqs.iter().map(|(n, _)| n.clone()).collect();
        kiln_py::sort(&mut tnames);
        let mr = &mut self.pkg_m.motion_report;
        set(&mut mr.last_status, "steppers", PyVal::List(steppers.into_iter().map(PyVal::Str).collect()));
        set(&mut mr.last_status, "trapq", PyVal::List(tnames.into_iter().map(PyVal::Str).collect()));
        mr.dtrapqs = dtrapqs;
    }

    /// PrinterMotionReport.get_status(eventtime)
    pub fn motion_report_status(&mut self, eventtime: f64) -> PyVal {
        let mr = &self.pkg_m.motion_report;
        if eventtime < mr.next_status_time || mr.dtrapqs.is_empty() {
            return mr.last_status.clone();
        }
        let print_time = self.mh.th.mcu.estimated_print_time(eventtime);
        let mr = &mut self.pkg_m.motion_report;
        mr.next_status_time = eventtime + STATUS_REFRESH_TIME;
        let (mut xyzvelocity, mut evelocity) = (0., 0.);
        // Calculate current requested toolhead position
        let mut live_pos = [0.; 4];
        let th = mr.dtrapqs.iter().find(|(n, _)| n == "toolhead").map(|(_, t)| t.clone());
        if let Some((pos, velocity)) = th.and_then(|t| get_trapq_position(&t, print_time)) {
            live_pos[..3].copy_from_slice(&pos);
            xyzvelocity = velocity;
        }
        // Calculate requested position of extra axes (the extruder)
        let et = mr.dtrapqs.iter().find(|(n, _)| n == "extruder").map(|(_, t)| t.clone());
        if let Some((pos, velocity)) = et.and_then(|t| get_trapq_position(&t, print_time)) {
            live_pos[3] = pos[0];
            evelocity = velocity;
        }
        // Report status
        set(&mut mr.last_status, "live_position", coord(&live_pos));
        set(&mut mr.last_status, "live_velocity", PyVal::Float(xyzvelocity));
        set(&mut mr.last_status, "live_extruder_velocity", PyVal::Float(evelocity));
        mr.last_status.clone()
    }
}
