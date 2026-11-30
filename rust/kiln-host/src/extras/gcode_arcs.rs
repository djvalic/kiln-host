//! extras/gcode_arcs.py: G2/G3 arcs in the XY, XZ and YZ planes
//! (G17/G18/G19), the remaining axis helical, turned into G1 moves through
//! gcode_move.cmd_G1. CPython's math functions as CPython computes them:
//! atan2/cos/sin/floor from libm, hypot as CPython's own vector_norm.

use std::hint::black_box;

use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::py;

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::misc;
use kiln_config::printer::{Object, Printer};

use crate::load;
use crate::gcode::{cerr, CResult};
use crate::printer::Host;

unsafe extern "C" {
    fn atan2(y: f64, x: f64) -> f64;
    fn cos(x: f64) -> f64;
    fn sin(x: f64) -> f64;
    fn frexp(x: f64, e: *mut i32) -> f64;
    fn ldexp(x: f64, e: i32) -> f64;
    fn sqrt(x: f64) -> f64;
}

fn m_atan2(y: f64, x: f64) -> f64 {
    unsafe { atan2(black_box(y), black_box(x)) }
}
fn m_cos(x: f64) -> f64 {
    unsafe { cos(black_box(x)) }
}
fn m_sin(x: f64) -> f64 {
    unsafe { sin(black_box(x)) }
}

/// mathmodule.c dl_mul / dl_fast_sum / vector_norm (math.hypot of two
/// finite values)
pub(crate) fn py_hypot(a: f64, b: f64) -> f64 {
    let v = [a.abs(), b.abs()];
    let max = py::max2(v[0], v[1]);
    if a.is_infinite() || b.is_infinite() {
        return f64::INFINITY;
    }
    if a.is_nan() || b.is_nan() {
        return f64::NAN;
    }
    vector_norm(&v, max)
}

fn vector_norm(vec: &[f64], max: f64) -> f64 {
    if max == 0.0 || vec.len() <= 1 {
        return max;
    }
    let mut max_e = 0i32;
    unsafe { frexp(max, &mut max_e) };
    if max_e < -1023 {
        let v: Vec<f64> = vec.iter().map(|x| x / f64::MIN_POSITIVE).collect();
        return f64::MIN_POSITIVE * vector_norm(&v, max / f64::MIN_POSITIVE);
    }
    let scale = unsafe { ldexp(1.0, -max_e) };
    let mut csum = 1.0f64;
    let mut frac1 = 0.0f64;
    let mut frac2 = 0.0f64;
    let dl_mul = |x: f64, y: f64| -> (f64, f64) {
        let z = x * y;
        (z, x.mul_add(y, -z))
    };
    let dl_fast_sum = |a: f64, b: f64| -> (f64, f64) {
        let x = a + b;
        (x, (a - x) + b)
    };
    for &x0 in vec {
        let x = x0 * scale;
        let pr = dl_mul(x, x);
        let sm = dl_fast_sum(csum, pr.0);
        csum = sm.0;
        frac1 += pr.1;
        frac2 += sm.1;
    }
    let mut h = unsafe { sqrt(csum - 1.0 + (frac1 + frac2)) };
    let pr = dl_mul(-h, h);
    let sm = dl_fast_sum(csum, pr.0);
    csum = sm.0;
    frac1 += pr.1;
    frac2 += sm.1;
    let x = csum - 1.0 + (frac1 + frac2);
    h += x / (2.0 * h);
    h / scale
}

/// `class ArcSupport`
pub struct ArcSupport {
    pub mm_per_arc_segment: f64,
    /// ARC_PLANE_X_Y 0, X_Z 1, Y_Z 2
    pub plane: u8,
}

// gcode_arcs.ArcSupport.__init__
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = misc::gcode_arcs_config(p, config)?;
    load::ported(p, &["G2", "G3", "G17", "G18", "G19"])?;
    super::modules(p).borrow_mut().x.arcs = Some(ArcSupport { mm_per_arc_segment: c.mm_per_arc_segment, plane: 0 });
    Ok(Rc::new(c))
}

impl Host {
    pub fn set_arc_plane(&mut self, plane: u8) -> CResult {
        self.arcs.as_mut().unwrap().plane = plane;
        Ok(())
    }

    /// cmd_G2 / cmd_G3 (_cmd_inner)
    pub fn cmd_g2_g3(&mut self, gcmd: &mut GCodeCommand, clockwise: bool) -> CResult {
        let gm = &self.mh.gm;
        if !gm.absolute_coord {
            return Err(cerr("G2/G3 does not support relative move mode"));
        }
        let current_pos = gm.get_gcode_position();
        let absolut_extrude = gm.allow_absolute_extrude;
        // Parse parameters
        let as_target = [
            gcmd.get_float("X", Some(Some(current_pos[0])), Check::NONE)?.unwrap(),
            gcmd.get_float("Y", Some(Some(current_pos[1])), Check::NONE)?.unwrap(),
            gcmd.get_float("Z", Some(Some(current_pos[2])), Check::NONE)?.unwrap(),
        ];
        if gcmd.get_float("R", Some(None), Check::NONE)?.is_some() {
            return Err(cerr("G2/G3 does not support R moves"));
        }
        // determine the plane coordinates and the helical axis
        let i = gcmd.get_float("I", Some(Some(0.)), Check::NONE)?.unwrap();
        let j = gcmd.get_float("J", Some(Some(0.)), Check::NONE)?.unwrap();
        let mut as_planar = (i, j);
        let mut axes = (0usize, 1usize, 2usize);
        match self.arcs.as_ref().unwrap().plane {
            1 => {
                let k = gcmd.get_float("K", Some(Some(0.)), Check::NONE)?.unwrap();
                as_planar = (i, k);
                axes = (0, 2, 1);
            }
            2 => {
                let k = gcmd.get_float("K", Some(Some(0.)), Check::NONE)?.unwrap();
                as_planar = (j, k);
                axes = (1, 2, 0);
            }
            _ => {}
        }
        if !(py::truthy(as_planar.0) || py::truthy(as_planar.1)) {
            return Err(cerr("G2/G3 requires IJ, IK or JK parameters"));
        }
        // Build linear coordinates to move
        self.plan_arc(&current_pos, as_target, as_planar, clockwise, gcmd, absolut_extrude, axes)
    }

    /// planArc(): many small linear segments
    #[allow(clippy::too_many_arguments)]
    fn plan_arc(
        &mut self,
        current_pos: &[f64],
        target_pos: [f64; 3],
        offset: (f64, f64),
        clockwise: bool,
        gcmd: &GCodeCommand,
        absolut_extrude: bool,
        (alpha_axis, beta_axis, helical_axis): (usize, usize, usize),
    ) -> CResult {
        // Radius vector from center to current location
        let r_p = -offset.0;
        let r_q = -offset.1;
        // Determine angular travel
        let center_p = current_pos[alpha_axis] - r_p;
        let center_q = current_pos[beta_axis] - r_q;
        let rt_alpha = target_pos[alpha_axis] - center_p;
        let rt_beta = target_pos[beta_axis] - center_q;
        let mut angular_travel = m_atan2(r_p * rt_beta - r_q * rt_alpha, r_p * rt_alpha + r_q * rt_beta);
        if angular_travel < 0. {
            angular_travel += 2. * std::f64::consts::PI;
        }
        if clockwise {
            angular_travel -= 2. * std::f64::consts::PI;
        }
        if angular_travel == 0.
            && current_pos[alpha_axis] == target_pos[alpha_axis]
            && current_pos[beta_axis] == target_pos[beta_axis]
        {
            // Make a circle if the angular rotation is 0 and the target is
            // current position
            angular_travel = 2. * std::f64::consts::PI;
        }
        // Determine number of segments
        let linear_travel = target_pos[helical_axis] - current_pos[helical_axis];
        let radius = py_hypot(r_p, r_q);
        let flat_mm = radius * angular_travel;
        let mm_of_travel = if py::truthy(linear_travel) { py_hypot(flat_mm, linear_travel) } else { flat_mm.abs() };
        let mm_per = self.arcs.as_ref().unwrap().mm_per_arc_segment;
        let segments = py::max2(1., (mm_of_travel / mm_per).floor());
        // Generate coordinates
        let theta_per_segment = angular_travel / segments;
        let linear_per_segment = linear_travel / segments;
        let as_e = gcmd.get_float("E", Some(None), Check::NONE)?;
        let as_f = gcmd.get_float("F", Some(None), Check::NONE)?;
        let mut e_per_move = 0.;
        let mut e_base = 0.;
        if let Some(as_e) = as_e {
            if absolut_extrude {
                e_base = current_pos[3];
            }
            e_per_move = (as_e - e_base) / segments;
        }
        let n = segments as i64;
        for i in 1..=n {
            let fi = i as f64;
            let dist_helical = fi * linear_per_segment;
            let c_theta = fi * theta_per_segment;
            let cos_ti = m_cos(c_theta);
            let sin_ti = m_sin(c_theta);
            let r_p = -offset.0 * cos_ti + offset.1 * sin_ti;
            let r_q = -offset.0 * sin_ti - offset.1 * cos_ti;
            let mut c = [0.; 3];
            c[alpha_axis] = center_p + r_p;
            c[beta_axis] = center_q + r_q;
            c[helical_axis] = current_pos[helical_axis] + dist_helical;
            if fi == segments {
                c = target_pos;
            }
            // Convert coords into G1 commands
            let mut params = vec![("X", py::repr(c[0])), ("Y", py::repr(c[1])), ("Z", py::repr(c[2]))];
            if py::truthy(e_per_move) {
                params.push(("E", py::repr(e_base + e_per_move)));
                if absolut_extrude {
                    e_base += e_per_move;
                }
            }
            if let Some(f) = as_f {
                params.push(("F", py::repr(f)));
            }
            let g1 = Host::create_gcode_command("G1", "G1", params);
            kiln_motion::gcode_move::cmd_g1(self, &g1)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn hypot() {
        assert_eq!(super::py_hypot(3., 4.), 5.);
        assert_eq!(super::py_hypot(0., -2.), 2.);
        assert_eq!(super::py_hypot(1e-310, 1e-310), 1.414213562373095e-310);
    }
}
