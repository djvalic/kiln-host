//! The modules' webhooks endpoints (stage 6 W): pause_resume.py's
//! pause_resume/cancel|pause|resume, query_endstops.py's
//! query_endstops/status, bed_mesh.py's bed_mesh/dump_mesh (with
//! BedMeshCalibrate.dump_calibration and ProbeManager.iter_rapid_path).
//! They run in the request's greenlet (they take the G-code mutex).
//! The streaming endpoints motion_report/dump_* (BatchBulkHelper
//! clients) are not ported; lis2dw/dump_lis2dw is (bulk_sensor.rs, stage
//! 7 accelerometer), and batch hw's tmc/stallguard_dump (tmc_sg.rs) and
//! the other accelerometers'. Kiln's
//! own (ad5x_soak/abort, ad5x_setup/control) are stage 7's: each
//! package's `endpoint` (extras/mod.rs), tried before "not ported".

use kiln_motion::py;
use kiln_serial::log;

use super::bed_mesh::ZrefMode;
use super::pkg_w::{command_err, ReqState};
use crate::printer::Host;
use crate::pyval::PyVal;
use crate::webhooks::request::WebRequest;
use crate::webhooks::WebErr;

/// A module endpoint's handler
pub fn run(h: &mut Host, handler: &str, req: &mut WebRequest, set: &dyn Fn(ReqState)) -> Result<(), WebErr> {
    match handler {
        // pause_resume.PauseResume._handle_*_request
        // (wrapped by ad5x_soak at klippy:connect: its cancel flag)
        "pause_resume/cancel" => super::ad5x_soak::cancel_wrapper(h, |h| script(h, "CANCEL_PRINT", set)),
        "pause_resume/pause" => script(h, "PAUSE", set),
        "pause_resume/resume" => script(h, "RESUME", set),
        "query_endstops/status" => query_endstops(h, req, set),
        "bed_mesh/dump_mesh" => dump_mesh(h, req, set),
        // stage 7 accelerometer: BatchBulkHelper._add_api_client
        "lis2dw/dump_lis2dw" => h.lis2dw_dump_endpoint(req).map_err(py_type),
        // batch hw
        "adxl345/dump_adxl345" => h.adxl345_dump_endpoint(req).map_err(py_type),
        "mpu9250/dump_mpu9250" => h.accel_dump_endpoint(req, super::lis2dw::AccelKind::Mpu9250).map_err(py_type),
        "icm20948/dump_icm20948" => h.accel_dump_endpoint(req, super::lis2dw::AccelKind::Icm20948).map_err(py_type),
        "tmc/stallguard_dump" => h.sg_dump_endpoint(req).map_err(py_type),
        "ldc1612/dump_ldc1612" => h.ldc_dump_endpoint(req).map_err(py_type),
        "bmi160/dump_bmi160" => h.accel_dump_endpoint(req, super::lis2dw::AccelKind::Bmi160).map_err(py_type),
        _ => {
            // stage 7: the packages' endpoints (extras/mod.rs's endpoint)
            if let Some(r) = super::endpoint(h, handler, req, set) {
                return r;
            }
            let m = format!("kiln-host: the webhooks endpoint '{handler}' is not ported yet");
            log::error(&m);
            Err(WebErr::Command(m))
        }
    }
}

/// An internal error whose text is "Type: message" (an exception the
/// accelerometer's code names: IndexError, ZeroDivisionError,
/// UnboundLocalError) keeps its type: str(e) is the message
fn py_type(e: WebErr) -> WebErr {
    match e {
        WebErr::Internal(x) if x.ty == "Exception" => {
            for t in ["IndexError", "ZeroDivisionError", "UnboundLocalError"] {
                if let Some(m) = x.msg.strip_prefix(t).and_then(|m| m.strip_prefix(": ")) {
                    return WebErr::Internal(crate::pyval::PyExc::new(t, m.to_string()));
                }
            }
            WebErr::Internal(x)
        }
        e => e,
    }
}

/// gcode.run_script(script): with the G-code mutex
fn script(h: &mut Host, script: &str, set: &dyn Fn(ReqState)) -> Result<(), WebErr> {
    lock(h, set);
    let r = h.run_script_from_command(script);
    h.gcode_mutex_unlock();
    r.map_err(command_err)
}

fn lock(h: &mut Host, set: &dyn Fn(ReqState)) {
    set(ReqState::Mutex);
    h.gcode_mutex_lock();
    set(ReqState::Running);
}

// QueryEndstops._handle_web_request
fn query_endstops(h: &mut Host, req: &mut WebRequest, set: &dyn Fn(ReqState)) -> Result<(), WebErr> {
    lock(h, set);
    let r = (|| {
        let print_time = h.mh.th.get_last_move_time();
        let endstops = h.pkg_m1.query_endstops.as_ref().map(|q| q.endstops.clone()).unwrap_or_default();
        let mut last_state = Vec::new();
        for (e, name) in endstops {
            let t = h.query_endstop(e, print_time).map_err(WebErr::Command)?;
            last_state.push((name, t));
        }
        if let Some(q) = h.pkg_m1.query_endstops.as_mut() {
            q.last_state = last_state.clone();
        }
        Ok(last_state)
    })();
    h.gcode_mutex_unlock();
    let last_state = r?;
    let d = last_state.into_iter().map(|(n, t)| (PyVal::Str(n), PyVal::str(if t != 0 { "TRIGGERED" } else { "open" }))).collect();
    req.send(PyVal::Dict(d))
}

fn pt(p: (f64, f64)) -> PyVal {
    PyVal::Tuple(vec![PyVal::Float(p.0), PyVal::Float(p.1)])
}

fn pts(v: &[Vec<f64>]) -> PyVal {
    PyVal::List(v.iter().map(|p| PyVal::Tuple(p.iter().map(|x| PyVal::Float(*x)).collect())).collect())
}

fn opt_floats(v: &Option<Vec<f64>>) -> PyVal {
    match v {
        None => PyVal::None,
        Some(v) => PyVal::List(v.iter().map(|x| PyVal::Float(*x)).collect()),
    }
}

// BedMesh._handle_dump_request
fn dump_mesh(h: &mut Host, req: &mut WebRequest, set: &dyn Fn(ReqState)) -> Result<(), WebErr> {
    let Some(bmr) = h.pkg_m2.mesh.clone() else { return Err(WebErr::Command("bed_mesh: not loaded".into())) };
    let eventtime = h.monotonic();
    let th = match h.get_status("toolhead", eventtime) {
        Some(Ok(PyVal::Dict(d))) => d,
        _ => return Err(WebErr::Command("kiln-host: the toolhead status is not ported".into())),
    };
    let mut result: Vec<(PyVal, PyVal)> = Vec::new();
    {
        let bm = bmr.borrow();
        let current = match &bm.z_mesh {
            None => PyVal::Dict(Vec::new()),
            Some(zm) => PyVal::dict(vec![
                ("name", PyVal::Str(zm.profile_name.clone())),
                ("probed_matrix", super::bed_mesh::matrix_pyval(&zm.get_probed_matrix())),
                ("mesh_matrix", super::bed_mesh::matrix_pyval(&zm.get_mesh_matrix())),
                ("mesh_params", zm.params.to_pyval()),
            ]),
        };
        result.push((PyVal::str("current_mesh"), current));
        result.push((PyVal::str("profiles"), bm.profiles_pyval()));
    }
    let mesh_args = req.get_dict("mesh_args", Some(PyVal::Dict(Vec::new())))?;
    let PyVal::Dict(mesh_args) = mesh_args else { unreachable!() };
    // probe_eddy_current's get_offsets(gcmd): METHOD=tap has none
    let mut tap = false;
    let calibration = if !mesh_args.is_empty() {
        // gcode.create_gcode_command("", "", mesh_args): the keys as sent
        let params: Vec<(String, String)> = mesh_args.iter().map(|(k, v)| (crate::pyval::str_of(k), crate::pyval::str_of(v))).collect();
        let gcmd = kiln_motion::gcode::GCodeCommand {
            command: String::new(),
            commandline: String::new(),
            params: params.into_iter().collect(),
        };
        tap = h.is_eddy() && gcmd.params.get("METHOD").is_some_and(|m| kiln_config::py::lower(m) == "tap");
        lock(h, set);
        let r = h.bed_mesh_update_config(&gcmd).map_err(command_err).map(|_| dump_calibration(h));
        h.gcode_mutex_unlock();
        r?
    } else {
        dump_calibration(h)
    };
    result.push((PyVal::str("calibration"), calibration));
    // probe.get_offsets(gcmd)
    let offsets = match &h.pkg_m2.probe {
        None => PyVal::List(vec![PyVal::Int(0), PyVal::Int(0), PyVal::Int(0)]),
        Some(_) if tap => PyVal::Tuple(vec![PyVal::Float(0.), PyVal::Float(0.), PyVal::Float(0.)]),
        Some(p) => {
            let (x, y, z) = p.offsets;
            PyVal::Tuple(vec![PyVal::Float(x), PyVal::Float(y), PyVal::Float(z)])
        }
    };
    result.push((PyVal::str("probe_offsets"), offsets));
    for k in ["axis_minimum", "axis_maximum"] {
        let v = th.iter().find(|(kk, _)| matches!(kk, PyVal::Str(s) if s == k)).map(|(_, v)| v.clone()).unwrap_or(PyVal::None);
        result.push((PyVal::str(k), v));
    }
    req.send(PyVal::Dict(result))
}

// BedMeshCalibrate.dump_calibration (after update_config, if any)
fn dump_calibration(h: &mut Host) -> PyVal {
    let rapid: Vec<PyVal> = rapid_path(h)
        .into_iter()
        .map(|(p, is_smp)| PyVal::Tuple(vec![PyVal::Tuple(vec![PyVal::Float(p.0), PyVal::Float(p.1)]), PyVal::Bool(is_smp)]))
        .collect();
    let bmr = h.pkg_m2.mesh.clone().unwrap();
    let bm = bmr.borrow();
    let cal = bm.cal.as_ref().expect("bed_mesh calibrate");
    let mc = &cal.mesh_config;
    let cfg = PyVal::dict(vec![
        ("x_count", PyVal::Int(mc.x_count as i128)),
        ("y_count", PyVal::Int(mc.y_count as i128)),
        ("mesh_x_pps", PyVal::Int(mc.mesh_x_pps as i128)),
        ("mesh_y_pps", PyVal::Int(mc.mesh_y_pps as i128)),
        ("algo", PyVal::Str(mc.algo.clone())),
        ("tension", PyVal::Float(mc.tension)),
        ("mesh_min", pt(cal.mesh_min)),
        ("mesh_max", pt(cal.mesh_max)),
        ("origin", opt_floats(&cal.origin)),
        ("radius", cal.radius.map_or(PyVal::None, PyVal::Float)),
    ]);
    PyVal::dict(vec![
        ("points", pts(&bm.base_points)),
        ("config", cfg),
        ("probe_path", pts(&cal.helper.probe_points)),
        ("rapid_path", PyVal::List(rapid)),
    ])
}

/// ProbeManager.iter_rapid_path() of the generated points
pub fn rapid_path(h: &mut Host) -> Vec<(P, bool)> {
    let overshoot_cfg = h
        .printer
        .lookup::<kiln_config::modules::probe::BedMesh>("bed_mesh")
        .map(|b| b.scan_overshoot)
        .unwrap_or(0.);
    let bmr = h.pkg_m2.mesh.clone().unwrap();
    let bm = bmr.borrow();
    let cal = bm.cal.as_ref().expect("bed_mesh calibrate");
    // ProbeManager.generate_points' overshoot (rectangular: min_x/max_x
    // are mesh_min/mesh_max's)
    let (min_x, max_x) = match cal.radius {
        Some(r) => {
            let o = cal.origin.clone().unwrap_or(vec![0., 0.]);
            (o[0] - r, o[0] + r)
        }
        None => (cal.mesh_min.0, cal.mesh_max.0),
    };
    let add_ovs = py::min2(py::max2(0., min_x - cal.orig_mesh_min.0), py::max2(0., cal.orig_mesh_max.0 - max_x));
    let overshoot = overshoot_cfg + add_ovs.floor();
    let rp = RapidPath {
        base_points: &bm.base_points,
        substitutes: &bm.substitutes,
        overshoot,
        is_round: cal.radius.is_some(),
        zref_probe: cal.zref_mode == ZrefMode::Probe,
        zero_ref_pos: cal.zero_ref_pos.clone(),
    };
    rp.iter()
}

/// ProbeManager's rapid scan path (iter_rapid_path, _gen_faulty_path,
/// _gen_dir_change, _gen_arc)
struct RapidPath<'a> {
    base_points: &'a [Vec<f64>],
    substitutes: &'a [(usize, Vec<Vec<f64>>)],
    overshoot: f64,
    is_round: bool,
    zref_probe: bool,
    zero_ref_pos: Option<Vec<f64>>,
}

pub type P = (f64, f64);

fn isclose6(a: f64, b: f64) -> bool {
    // math.isclose(a, b, abs_tol=1e-6)
    (a - b).abs() <= py::max2(1e-09 * py::max2(a.abs(), b.abs()), 1e-6)
}

impl RapidPath<'_> {
    fn subs(&self, idx: usize) -> Option<&Vec<Vec<f64>>> {
        self.substitutes.iter().find(|(i, _)| *i == idx).map(|(_, v)| v)
    }

    fn iter(&self) -> Vec<(P, bool)> {
        let mut out = Vec::new();
        if self.base_points.is_empty() {
            return out;
        }
        let mut ascnd_x = true;
        let bp = |i: usize| (self.base_points[i][0], self.base_points[i][1]);
        let mut last_base_pt = bp(0);
        let mut last_mv_pt = last_base_pt;
        // Generate initial move point
        if self.overshoot != 0. {
            let overshoot = py::min2(8., self.overshoot);
            last_mv_pt = (last_base_pt.0 - overshoot, last_base_pt.1);
            out.push((last_mv_pt, false));
        }
        for idx in 0..self.base_points.len() {
            let pt = bp(idx);
            // increasing Y indicates direction change
            let dir_change = !isclose6(pt.1, last_base_pt.1);
            if self.subs(idx).is_some() {
                for (sub_pt, is_smp) in self.gen_faulty_path(last_mv_pt, idx, ascnd_x, dir_change) {
                    out.push((sub_pt, is_smp));
                    last_mv_pt = sub_pt;
                }
            } else {
                if dir_change {
                    for dpt in self.gen_dir_change(last_mv_pt, pt, ascnd_x) {
                        out.push((dpt, false));
                    }
                }
                out.push((pt, true));
                last_mv_pt = pt;
            }
            last_base_pt = pt;
            ascnd_x ^= dir_change;
        }
        if self.zref_probe {
            if self.overshoot != 0. {
                let ovs = py::min2(4., self.overshoot);
                let ovs = if ascnd_x { ovs } else { -ovs };
                out.push(((last_mv_pt.0 + ovs, last_mv_pt.1), false));
            }
            let z = self.zero_ref_pos.clone().unwrap_or_default();
            out.push(((z[0], z[1]), true));
        }
        out
    }

    fn gen_faulty_path(&self, last_pt: P, idx: usize, ascnd_x: bool, dir_change: bool) -> Vec<(P, bool)> {
        let subs: Vec<P> = self.subs(idx).unwrap().iter().map(|p| (p[0], p[1])).collect();
        let sub_cnt = subs.len();
        let mut out = Vec::new();
        if dir_change {
            for dpt in self.gen_dir_change(last_pt, subs[0], ascnd_x) {
                out.push((dpt, false));
            }
        }
        if self.is_round {
            // No faulty region path handling for round beds
            for p in subs {
                out.push((p, true));
            }
            return out;
        }
        // Check to see if this is the first corner
        let mut first_corner = false;
        let mut sorted: Vec<usize> = self.substitutes.iter().map(|(i, _)| *i).collect();
        kiln_py::sort(&mut sorted);
        if sub_cnt == 2 && idx < sorted.len() {
            first_corner = sorted[idx] == idx;
        }
        out.push((subs[0], true));
        if sub_cnt == 1 {
            return out;
        }
        let (mut last_pt, mut next_pt) = (subs[0], subs[1]);
        if sub_cnt == 2 {
            if first_corner || dir_change {
                // horizontal move first
                out.push(((next_pt.0, last_pt.1), false));
            } else {
                out.push(((last_pt.0, next_pt.1), false));
            }
            out.push((next_pt, true));
        } else if sub_cnt >= 3 {
            if dir_change {
                // first move should be a vertical switch up
                if self.overshoot != 0. {
                    for dpt in self.gen_dir_change(last_pt, next_pt, ascnd_x) {
                        out.push((dpt, false));
                    }
                } else {
                    let shift = if ascnd_x { -2. } else { 2. };
                    out.push(((last_pt.0 + shift, last_pt.1), false));
                    out.push(((last_pt.0 + shift, next_pt.1), false));
                }
                out.push((next_pt, true));
                (last_pt, next_pt) = (subs[1], subs[2]);
            } else {
                // vertical move
                out.push(((last_pt.0, next_pt.1), false));
                out.push((next_pt, true));
                (last_pt, next_pt) = (subs[1], subs[2]);
                if sub_cnt == 4 {
                    // Vertical switch up within faulty region
                    let shift = if ascnd_x { 2. } else { -2. };
                    out.push(((last_pt.0 + shift, last_pt.1), false));
                    out.push(((next_pt.0 - shift, next_pt.1), false));
                    out.push((next_pt, true));
                    (last_pt, next_pt) = (subs[2], subs[3]);
                }
            }
            // horizontal move before final point
            out.push(((next_pt.0, last_pt.1), false));
            out.push((next_pt, true));
        }
        out
    }

    fn gen_dir_change(&self, last_pt: P, next_pt: P, ascnd_x: bool) -> Vec<P> {
        let mut out = Vec::new();
        if self.overshoot == 0. {
            return out;
        }
        // overshoot X beyond the outer point
        let xdir: i64 = if ascnd_x { 1 } else { -1 };
        let overshoot = if self.overshoot >= 3. { 2. } else { self.overshoot };
        let ovr_pt = (last_pt.0 + overshoot * xdir as f64, last_pt.1);
        out.push(ovr_pt);
        if self.overshoot < 3. {
            // No room to generate an arc, move up to next y
            out.push((next_pt.0 + overshoot * xdir as f64, next_pt.1));
            return out;
        }
        // generate arc
        const STEP_ANGLE: i64 = 3;
        const START_ANGLE: i64 = 270;
        let ydiff = (next_pt.1 - last_pt.1).abs();
        let xdiff = (next_pt.0 - last_pt.0).abs();
        let max_radius = py::min2(self.overshoot - 2., 8.);
        let radius = py::min2(ydiff / 2., max_radius);
        let origin = (ovr_pt.0, last_pt.1 + radius);
        let next_origin_y = next_pt.1 - radius;
        // determine angle
        let angle: i64 = if xdiff < 0.01 {
            // Move is aligned on the x-axis
            if next_origin_y - origin.1 < 0.05 { 180 } else { 90 }
        } else {
            let mut a = (ydiff / xdiff).atan().to_degrees() as i64;
            if (ascnd_x && next_pt.0 < last_pt.0) || (!ascnd_x && next_pt.0 > last_pt.0) {
                a = 180 - a;
            }
            a
        };
        let mut count = angle.div_euclid(STEP_ANGLE);
        // Gen first arc
        let step = STEP_ANGLE * xdir;
        let start = START_ANGLE + step;
        out.extend(gen_arc(origin, radius, start, step, count));
        if angle == 180 {
            // arc complete
            return out;
        }
        // generate next arc
        let origin = (next_pt.0 + overshoot * xdir as f64, next_origin_y);
        // start at the angle where the last arc finished
        let start = START_ANGLE + count * step;
        // recalculate the count to make sure we generate a full 180
        // degrees.  Add a step for the repeated connecting angle
        count = 61 - count;
        out.extend(gen_arc(origin, radius, start, step, count));
        out
    }
}

// ProbeManager._gen_arc
fn gen_arc(origin: P, radius: f64, start: i64, step: i64, count: i64) -> Vec<P> {
    let end = start + step * count;
    let mut out = Vec::new();
    // range(start, end, step)
    let mut angle = start;
    while (step > 0 && angle < end) || (step < 0 && angle > end) {
        let rad = (angle.rem_euclid(360) as f64).to_radians();
        let opp = rad.sin() * radius;
        let adj = rad.cos() * radius;
        out.push((origin.0 + adj, origin.1 + opp));
        angle += step;
    }
    out
}
