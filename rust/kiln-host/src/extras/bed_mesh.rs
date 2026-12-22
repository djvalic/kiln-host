//! extras/bed_mesh.py, part 1: the mesh (ZMesh: bicubic, lagrange and
//! direct sampling, calc_z), MoveSplitter, BedMesh's move transform and
//! fade, ProfileManager (profiles from the config's SAVE_CONFIG block,
//! BED_MESH_PROFILE LOAD/SAVE/REMOVE into configfile's pending changes),
//! BED_MESH_OUTPUT, BED_MESH_MAP, BED_MESH_CLEAR, BED_MESH_OFFSET and the
//! status. BedMeshCalibrate and ProbeManager's probing are part 2
//! (BED_MESH_CALIBRATE stays not ported); their config reads are the
//! shape's (kiln-config modules/probe.rs).
//!
//! Every float operation is Python's, in Python's order: `lerp` as
//! `(1. - t) * v0 + t * v1`, `a + b + c + d` left to right, `sum()` as
//! CPython's compensated sum (kiln-py), `round()` and `%f` through
//! kiln-py. A division Python could make by zero raises ZeroDivisionError
//! there (an internal error, klippy shuts down): `div` does the same.
//!
//! The transform is gcode_move's base transform (set at config load);
//! exclude_object's transform runs on top of it (kiln-motion gcode_move.rs).

use std::cell::RefCell;
use std::rc::Rc;

use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::gcode_move::{MoveTransform, SharedTransform};
use kiln_motion::py;
use kiln_motion::toolhead::{self, ThHost, ToolHead};
use kiln_motion::CommandError;
use kiln_serial::log;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::probe::{self as sprobe};
use super::probe::ProbeResult;
use kiln_config::printer::{Object, Printer};
use kiln_config::PyVal as CPyVal;

use crate::gcode::{cerr, internal, CResult};
use crate::load;
use crate::printer::Host;
use crate::pyval::{self, PyVal};

/// bed_mesh.PROFILE_VERSION
const PROFILE_VERSION: i64 = 1;
/// BedMesh.FADE_DISABLE (an int in Python; exact as a float)
const FADE_DISABLE: f64 = 2147483647.0;
/// kiln-host's limit on mesh points (Python has none; 2000 x 2000)
const MAX_MESH_POINTS: i64 = 4_000_000;

/// Python's `a / b` for floats: ZeroDivisionError when b is zero
#[inline]
fn div(a: f64, b: f64) -> Result<f64, CommandError> {
    if b == 0.0 {
        return Err(internal("ZeroDivisionError: division by zero"));
    }
    Ok(a / b)
}

fn index_error(tuple: bool) -> CommandError {
    internal(if tuple { "IndexError: tuple index out of range" } else { "IndexError: list index out of range" })
}

/// Python's `seq[i]` index (negative from the end)
#[inline]
fn pyidx(i: i64, n: usize, tuple: bool) -> Result<usize, CommandError> {
    let j = if i < 0 { i + n as i64 } else { i };
    if j < 0 || j >= n as i64 {
        return Err(index_error(tuple));
    }
    Ok(j as usize)
}

/// A not-ported case met at run time
fn not_ported(what: &str) -> CommandError {
    cerr(format!("kiln-host: {what} is not ported yet"))
}

// bed_mesh.isclose(a, 0., abs_tol=1e-10)
fn isclose_zero(a: f64) -> bool {
    a.abs() <= py::max2(1e-09 * py::max2(a.abs(), 0.0), 1e-10)
}

// bed_mesh.constrain
#[inline]
fn constrain(val: f64, min_val: f64, max_val: f64) -> f64 {
    py::min2(max_val, py::max2(min_val, val))
}

// bed_mesh.lerp
#[inline]
fn lerp(t: f64, v0: f64, v1: f64) -> f64 {
    (1. - t) * v0 + t * v1
}

/// A ZMesh's mesh_params: bed_mesh.PROFILE_OPTIONS' values (int, float or
/// str, as the profile's getint/getfloat/get read them), in `keys` order
#[derive(Clone, Debug)]
pub struct MeshParams {
    pub min_x: f64,
    pub max_x: f64,
    pub min_y: f64,
    pub max_y: f64,
    pub x_count: i64,
    pub y_count: i64,
    pub mesh_x_pps: i64,
    pub mesh_y_pps: i64,
    pub algo: String,
    pub tension: f64,
    /// the OrderedDict's key order
    pub keys: &'static [&'static str],
}

/// BedMeshCalibrate.probe_finalize's params: dict(mesh_config), then the
/// bounds
pub const CALIBRATE_KEYS: &[&str] =
    &["x_count", "y_count", "mesh_x_pps", "mesh_y_pps", "algo", "tension", "min_x", "max_x", "min_y", "max_y"];

/// bed_mesh.PROFILE_OPTIONS' order (a profile read from the config)
pub const PROFILE_KEYS: &[&str] =
    &["min_x", "max_x", "min_y", "max_y", "x_count", "y_count", "mesh_x_pps", "mesh_y_pps", "algo", "tension"];

impl MeshParams {
    fn value(&self, key: &str) -> PyVal {
        match key {
            "min_x" => PyVal::Float(self.min_x),
            "max_x" => PyVal::Float(self.max_x),
            "min_y" => PyVal::Float(self.min_y),
            "max_y" => PyVal::Float(self.max_y),
            "x_count" => PyVal::Int(self.x_count as i128),
            "y_count" => PyVal::Int(self.y_count as i128),
            "mesh_x_pps" => PyVal::Int(self.mesh_x_pps as i128),
            "mesh_y_pps" => PyVal::Int(self.mesh_y_pps as i128),
            "algo" => PyVal::str(&self.algo),
            "tension" => PyVal::Float(self.tension),
            _ => unreachable!("bed_mesh: mesh param {key}"),
        }
    }

    /// mesh_params.items() as `str(value)` (configfile.set)
    fn str_items(&self) -> Vec<(&'static str, String)> {
        self.keys
            .iter()
            .map(|k| {
                let s = match self.value(k) {
                    PyVal::Float(f) => py::repr(f),
                    PyVal::Int(i) => i.to_string(),
                    PyVal::Str(s) => s,
                    _ => unreachable!(),
                };
                (*k, s)
            })
            .collect()
    }

    pub(crate) fn to_pyval(&self) -> PyVal {
        PyVal::Dict(self.keys.iter().map(|k| (PyVal::str(k), self.value(k))).collect())
    }

    /// The profile's options from the shape (PROFILE_OPTIONS order)
    fn from_shape(items: &[(String, CPyVal)]) -> MeshParams {
        let get = |k: &str| items.iter().find(|(n, _)| n == k).map(|(_, v)| v).expect("bed_mesh: profile option");
        let f = |k: &str| get(k).as_f64().expect("bed_mesh: float option");
        let i = |k: &str| get(k).as_i64().expect("bed_mesh: int option");
        MeshParams {
            min_x: f("min_x"),
            max_x: f("max_x"),
            min_y: f("min_y"),
            max_y: f("max_y"),
            x_count: i("x_count"),
            y_count: i("y_count"),
            mesh_x_pps: i("mesh_x_pps"),
            mesh_y_pps: i("mesh_y_pps"),
            algo: get("algo").as_str().expect("bed_mesh: str option").to_string(),
            tension: f("tension"),
            keys: PROFILE_KEYS,
        }
    }
}

/// A probed z matrix: the rows as Python has them (tuples from the config,
/// lists from a profile saved in this session)
#[derive(Clone, Debug)]
pub struct ZMatrix {
    pub rows: Vec<Vec<f64>>,
    pub tuples: bool,
}

impl ZMatrix {
    fn get(&self, j: i64, i: i64) -> Result<f64, CommandError> {
        let row = &self.rows[pyidx(j, self.rows.len(), self.tuples)?];
        Ok(row[pyidx(i, row.len(), self.tuples)?])
    }

    /// [[round(z, 6) for z in line] for line in matrix]
    fn rounded(&self) -> Vec<Vec<f64>> {
        self.rows.iter().map(|l| l.iter().map(|&z| py::round_ndigits(z, 6)).collect()).collect()
    }
}

pub(crate) fn matrix_pyval(rows: &[Vec<f64>]) -> PyVal {
    PyVal::List(rows.iter().map(|r| PyVal::floats(r)).collect())
}

/// A stored profile (ProfileManager.profiles[name])
#[derive(Clone, Debug)]
pub struct Profile {
    pub name: String,
    pub points: ZMatrix,
    pub params: MeshParams,
}

/// bed_mesh.ZMesh
#[derive(Clone, Debug)]
pub struct ZMesh {
    pub profile_name: String,
    pub probed: ZMatrix,
    /// mesh_matrix, row by row (mesh_y_count rows of mesh_x_count)
    pub mesh: Vec<f64>,
    pub params: MeshParams,
    pub mesh_offsets: [f64; 2],
    pub mesh_x_min: f64,
    pub mesh_x_max: f64,
    pub mesh_y_min: f64,
    pub mesh_y_max: f64,
    pub mesh_x_count: usize,
    pub mesh_y_count: usize,
    pub x_mult: usize,
    pub y_mult: usize,
    pub mesh_x_dist: f64,
    pub mesh_y_dist: f64,
}

impl ZMesh {
    // ZMesh.__init__ (an adaptive mesh's name made by the caller: adaptive_name)
    pub fn new(params: &MeshParams, name: &str) -> Result<ZMesh, CommandError> {
        let (px, py_, xpps, ypps) = (params.x_count, params.y_count, params.mesh_x_pps, params.mesh_y_pps);
        if px < 1 || py_ < 1 || xpps < 0 || ypps < 0 {
            return Err(not_ported("a bed_mesh profile with a count below 1 or a negative mesh_pps"));
        }
        let count = |c: i64, pps: i64| (c - 1).checked_mul(pps).and_then(|v| v.checked_add(c));
        let (Some(mx), Some(my)) = (count(px, xpps), count(py_, ypps)) else {
            return Err(not_ported("a bed_mesh profile this large"));
        };
        if mx.checked_mul(my).is_none_or(|n| n > MAX_MESH_POINTS) {
            return Err(not_ported("a bed_mesh profile this large"));
        }
        let mesh_x_dist = div(params.max_x - params.min_x, (mx - 1) as f64)?;
        let mesh_y_dist = div(params.max_y - params.min_y, (my - 1) as f64)?;
        Ok(ZMesh {
            profile_name: name.to_string(),
            probed: ZMatrix { rows: Vec::new(), tuples: false },
            mesh: Vec::new(),
            params: params.clone(),
            mesh_offsets: [0., 0.],
            mesh_x_min: params.min_x,
            mesh_x_max: params.max_x,
            mesh_y_min: params.min_y,
            mesh_y_max: params.max_y,
            mesh_x_count: mx as usize,
            mesh_y_count: my as usize,
            x_mult: (xpps + 1) as usize,
            y_mult: (ypps + 1) as usize,
            mesh_x_dist,
            mesh_y_dist,
        })
    }

    /// mesh_matrix[y][x] with Python's indexing
    #[inline]
    fn mget(&self, y: i64, x: i64) -> Result<f64, CommandError> {
        let y = pyidx(y, self.mesh_y_count, false)?;
        let x = pyidx(x, self.mesh_x_count, false)?;
        Ok(self.mesh[y * self.mesh_x_count + x])
    }

    #[inline]
    fn mset(&mut self, y: usize, x: usize, v: f64) {
        self.mesh[y * self.mesh_x_count + x] = v;
    }

    // ZMesh.get_mesh_matrix
    pub fn get_mesh_matrix(&self) -> Vec<Vec<f64>> {
        self.mesh.chunks(self.mesh_x_count).map(|l| l.iter().map(|&z| py::round_ndigits(z, 6)).collect()).collect()
    }

    // ZMesh.get_probed_matrix
    pub fn get_probed_matrix(&self) -> Vec<Vec<f64>> {
        self.probed.rounded()
    }

    // ZMesh.print_probed_matrix
    fn print_probed_matrix(&self) -> String {
        let mut msg = String::from("Mesh Leveling Probed Z positions:\n");
        for line in &self.probed.rows {
            for &x in line {
                msg.push(' ');
                msg.push_str(&py::fmt_f(x, 6));
            }
            msg.push('\n');
        }
        msg
    }

    // ZMesh.print_mesh(print_func, move_z)
    fn print_mesh(&self, move_z: Option<f64>) -> Result<String, CommandError> {
        let matrix = self.get_mesh_matrix();
        let mut msg = format!("Mesh X,Y: {},{}\n", self.mesh_x_count, self.mesh_y_count);
        if let Some(z) = move_z {
            msg.push_str(&format!("Search Height: {}\n", py::fmt_d_float(z).map_err(internal)?));
        }
        msg.push_str(&format!(
            "Mesh Offsets: X={}, Y={}\n",
            py::fmt_f(self.mesh_offsets[0], 4),
            py::fmt_f(self.mesh_offsets[1], 4)
        ));
        msg.push_str(&format!("Mesh Average: {}\n", py::fmt_f(self.get_z_average(), 2)));
        let (lo, hi) = self.get_z_range();
        msg.push_str(&format!("Mesh Range: min={} max={}\n", py::fmt_f(lo, 4), py::fmt_f(hi, 4)));
        msg.push_str(&format!("Interpolation Algorithm: {}\n", self.params.algo));
        msg.push_str("Measured points:\n");
        for line in matrix.iter().rev() {
            for &z in line {
                msg.push_str("  ");
                msg.push_str(&py::fmt_f(z, 6));
            }
            msg.push('\n');
        }
        Ok(msg)
    }

    // ZMesh.build_mesh (print_mesh(logging.debug): not logged at INFO)
    pub fn build_mesh(&mut self, z_matrix: ZMatrix) -> Result<(), CommandError> {
        self.probed = z_matrix;
        let z = self.probed.clone();
        match self.params.algo.as_str() {
            "lagrange" => self.sample_lagrange(&z),
            "bicubic" => self.sample_bicubic(&z),
            "direct" => self.sample_direct(&z),
            // interpolation_algos.get(algo) is None
            _ => Err(internal("TypeError: 'NoneType' object is not callable")),
        }
    }

    // ZMesh.set_mesh_offsets
    fn set_mesh_offsets(&mut self, offsets: [Option<f64>; 2]) {
        for (i, o) in offsets.iter().enumerate() {
            if let Some(o) = o {
                self.mesh_offsets[i] = *o;
            }
        }
    }

    // ZMesh.get_x_coordinate
    #[inline]
    fn get_x_coordinate(&self, index: usize) -> f64 {
        self.mesh_x_min + self.mesh_x_dist * index as f64
    }

    // ZMesh.get_y_coordinate
    #[inline]
    fn get_y_coordinate(&self, index: usize) -> f64 {
        self.mesh_y_min + self.mesh_y_dist * index as f64
    }

    // ZMesh.calc_z
    pub fn calc_z(&self, x: f64, y: f64) -> Result<f64, CommandError> {
        let (tx, xidx) = self.get_linear_index(x + self.mesh_offsets[0], 0)?;
        let (ty, yidx) = self.get_linear_index(y + self.mesh_offsets[1], 1)?;
        let n = self.mesh_x_count;
        let tbl = &self.mesh;
        let z0 = lerp(tx, tbl[yidx * n + xidx], tbl[yidx * n + xidx + 1]);
        let z1 = lerp(tx, tbl[(yidx + 1) * n + xidx], tbl[(yidx + 1) * n + xidx + 1]);
        Ok(lerp(ty, z0, z1))
    }

    // ZMesh.get_z_range
    pub fn get_z_range(&self) -> (f64, f64) {
        let rows = || self.mesh.chunks(self.mesh_x_count);
        let mins: Vec<f64> = rows().map(py::min_of).collect();
        let maxs: Vec<f64> = rows().map(py::max_of).collect();
        (py::min_of(&mins), py::max_of(&maxs))
    }

    // ZMesh.get_z_average
    pub fn get_z_average(&self) -> f64 {
        let sums: Vec<f64> = self.mesh.chunks(self.mesh_x_count).map(py::sum).collect();
        let avg_z = py::sum(&sums) / self.mesh.len() as f64;
        // Round average to the nearest 100th
        py::round_ndigits(avg_z, 2)
    }

    // ZMesh._get_linear_index
    fn get_linear_index(&self, coord: f64, axis: usize) -> Result<(f64, usize), CommandError> {
        let (mesh_min, mesh_cnt, mesh_dist) = if axis == 0 {
            (self.mesh_x_min, self.mesh_x_count, self.mesh_x_dist)
        } else {
            (self.mesh_y_min, self.mesh_y_count, self.mesh_y_dist)
        };
        // int(math.floor(...))
        let f = div(coord - mesh_min, mesh_dist)?.floor();
        if f.is_nan() {
            return Err(internal("ValueError: cannot convert float NaN to integer"));
        }
        if f.is_infinite() {
            return Err(internal("OverflowError: cannot convert float infinity to integer"));
        }
        // constrain(idx, 0, mesh_cnt - 2)
        let hi = mesh_cnt - 2;
        let idx = if f < 0. {
            0
        } else if f > hi as f64 {
            hi
        } else {
            f as usize
        };
        let c = if axis == 0 { self.get_x_coordinate(idx) } else { self.get_y_coordinate(idx) };
        let t = div(coord - c, mesh_dist)?;
        Ok((constrain(t, 0., 1.), idx))
    }

    // ZMesh._sample_direct
    fn sample_direct(&mut self, z: &ZMatrix) -> Result<(), CommandError> {
        let (nx, ny) = (self.mesh_x_count, self.mesh_y_count);
        if z.rows.len() != ny || z.rows.iter().any(|r| r.len() != nx) {
            return Err(not_ported("a bed_mesh profile whose points are not x_count by y_count with algo direct"));
        }
        self.mesh = z.rows.concat();
        Ok(())
    }

    /// [[0. if ((i % x_mult) or (j % y_mult)) else z_matrix[j//y_mult][i//x_mult] ...]]
    fn init_matrix(&mut self, z: &ZMatrix) -> Result<(), CommandError> {
        let (xm, ym) = (self.x_mult, self.y_mult);
        let mut m = Vec::with_capacity(self.mesh_x_count * self.mesh_y_count);
        for j in 0..self.mesh_y_count {
            for i in 0..self.mesh_x_count {
                if i % xm != 0 || j % ym != 0 {
                    m.push(0.);
                } else {
                    m.push(z.get((j / ym) as i64, (i / xm) as i64)?);
                }
            }
        }
        self.mesh = m;
        Ok(())
    }

    // ZMesh._sample_lagrange
    fn sample_lagrange(&mut self, z: &ZMatrix) -> Result<(), CommandError> {
        let (xm, ym) = (self.x_mult, self.y_mult);
        self.init_matrix(z)?;
        let (xpts, ypts) = self.get_lagrange_coords();
        // Interpolate X coordinates
        for i in 0..self.mesh_y_count {
            // only interpolate X-rows that have probed coordinates
            if i % ym != 0 {
                continue;
            }
            for j in 0..self.mesh_x_count {
                if j % xm == 0 {
                    continue;
                }
                let x = self.get_x_coordinate(j);
                let v = self.calc_lagrange(&xpts, x, i, 0)?;
                self.mset(i, j, v);
            }
        }
        // Interpolate Y coordinates
        for i in 0..self.mesh_x_count {
            for j in 0..self.mesh_y_count {
                if j % ym == 0 {
                    continue;
                }
                let y = self.get_y_coordinate(j);
                let v = self.calc_lagrange(&ypts, y, i, 1)?;
                self.mset(j, i, v);
            }
        }
        Ok(())
    }

    // ZMesh._get_lagrange_coords
    fn get_lagrange_coords(&self) -> (Vec<f64>, Vec<f64>) {
        let xpts = (0..self.params.x_count as usize).map(|i| self.get_x_coordinate(i * self.x_mult)).collect();
        let ypts = (0..self.params.y_count as usize).map(|j| self.get_y_coordinate(j * self.y_mult)).collect();
        (xpts, ypts)
    }

    // ZMesh._calc_lagrange
    fn calc_lagrange(&self, lpts: &[f64], c: f64, vec: usize, axis: usize) -> Result<f64, CommandError> {
        let pt_cnt = lpts.len();
        let mut total = 0.;
        for i in 0..pt_cnt {
            let mut n = 1.;
            let mut d = 1.;
            for j in 0..pt_cnt {
                if j == i {
                    continue;
                }
                n *= c - lpts[j];
                d *= lpts[i] - lpts[j];
            }
            let z = if axis == 0 {
                // Calc X-Axis
                self.mget(vec as i64, (i * self.x_mult) as i64)?
            } else {
                // Calc Y-Axis
                self.mget((i * self.y_mult) as i64, vec as i64)?
            };
            total += div(z * n, d)?;
        }
        Ok(total)
    }

    // ZMesh._sample_bicubic
    fn sample_bicubic(&mut self, z: &ZMatrix) -> Result<(), CommandError> {
        // should work for any number of probe points above 3x3
        let (xm, ym) = (self.x_mult, self.y_mult);
        let c = self.params.tension;
        self.init_matrix(z)?;
        // Interpolate X values
        for y in 0..self.mesh_y_count {
            if y % ym != 0 {
                continue;
            }
            for x in 0..self.mesh_x_count {
                if x % xm == 0 {
                    continue;
                }
                let pts = self.get_x_ctl_pts(x as i64, y as i64)?;
                self.mset(y, x, cardinal_spline(&pts, c));
            }
        }
        // Interpolate Y values
        for x in 0..self.mesh_x_count {
            for y in 0..self.mesh_y_count {
                if y % ym == 0 {
                    continue;
                }
                let pts = self.get_y_ctl_pts(x as i64, y as i64)?;
                self.mset(y, x, cardinal_spline(&pts, c));
            }
        }
        Ok(())
    }

    // ZMesh._get_x_ctl_pts
    fn get_x_ctl_pts(&self, x: i64, y: i64) -> Result<[f64; 5], CommandError> {
        // Fetch control points and t for a X value in the mesh
        let x_mult = self.x_mult as i64;
        let row = |i: i64| self.mget(y, i);
        let last_pt = self.mesh_x_count as i64 - 1 - x_mult;
        if x < x_mult {
            let p0 = row(0)?;
            let p2 = row(x_mult)?;
            let p3 = row(2 * x_mult)?;
            Ok([p0, p0, p2, p3, x as f64 / x_mult as f64])
        } else if x > last_pt {
            let p0 = row(last_pt - x_mult)?;
            let p1 = row(last_pt)?;
            let p2 = row(last_pt + x_mult)?;
            Ok([p0, p1, p2, p2, (x - last_pt) as f64 / x_mult as f64])
        } else {
            let mut i = x_mult;
            while i < last_pt {
                if x > i && x < i + x_mult {
                    let p0 = row(i - x_mult)?;
                    let p1 = row(i)?;
                    let p2 = row(i + x_mult)?;
                    let p3 = row(i + 2 * x_mult)?;
                    return Ok([p0, p1, p2, p3, (x - i) as f64 / x_mult as f64]);
                }
                i += x_mult;
            }
            Err(cerr("bed_mesh: Error finding x control points"))
        }
    }

    // ZMesh._get_y_ctl_pts
    fn get_y_ctl_pts(&self, x: i64, y: i64) -> Result<[f64; 5], CommandError> {
        // Fetch control points and t for a Y value in the mesh
        let y_mult = self.y_mult as i64;
        let last_pt = self.mesh_y_count as i64 - 1 - y_mult;
        let col = |j: i64| self.mget(j, x);
        if y < y_mult {
            let p0 = col(0)?;
            let p2 = col(y_mult)?;
            let p3 = col(2 * y_mult)?;
            Ok([p0, p0, p2, p3, y as f64 / y_mult as f64])
        } else if y > last_pt {
            let p0 = col(last_pt - y_mult)?;
            let p1 = col(last_pt)?;
            let p2 = col(last_pt + y_mult)?;
            Ok([p0, p1, p2, p2, (y - last_pt) as f64 / y_mult as f64])
        } else {
            let mut i = y_mult;
            while i < last_pt {
                if y > i && y < i + y_mult {
                    let p0 = col(i - y_mult)?;
                    let p1 = col(i)?;
                    let p2 = col(i + y_mult)?;
                    let p3 = col(i + 2 * y_mult)?;
                    return Ok([p0, p1, p2, p3, (y - i) as f64 / y_mult as f64]);
                }
                i += y_mult;
            }
            Err(cerr("bed_mesh: Error finding y control points"))
        }
    }
}

/// BedMesh.move's "fade complete" log line
fn fade_complete_msg(z: f64, fade_target: f64) -> String {
    format!("bed_mesh fade complete: Current Z: {} fade_target: {} ", py::fmt_f(z, 4), py::fmt_f(fade_target, 4))
}

// ZMesh._cardinal_spline
#[inline]
fn cardinal_spline(p: &[f64; 5], tension: f64) -> f64 {
    let t = p[4];
    let t2 = t * t;
    let t3 = t2 * t;
    let m1 = tension * (p[2] - p[0]);
    let m2 = tension * (p[3] - p[1]);
    let a = p[1] * (2. * t3 - 3. * t2 + 1.);
    let b = p[2] * (-2. * t3 + 3. * t2);
    let c = m1 * (t3 - 2. * t2 + t);
    let d = m2 * (t3 - t2);
    a + b + c + d
}

/// bed_mesh.MoveSplitter
pub struct MoveSplitter {
    pub split_delta_z: f64,
    pub move_check_distance: f64,
    pub fade_offset: f64,
    prev_pos: [f64; 4],
    next_pos: [f64; 4],
    current_pos: [f64; 4],
    z_factor: f64,
    z_offset: f64,
    pub traverse_complete: bool,
    distance_checked: f64,
    total_move_length: f64,
    axis_move: [bool; 4],
}

impl MoveSplitter {
    // MoveSplitter.__init__
    fn new(split_delta_z: f64, move_check_distance: f64) -> MoveSplitter {
        MoveSplitter {
            split_delta_z,
            move_check_distance,
            fade_offset: 0.,
            prev_pos: [0.; 4],
            next_pos: [0.; 4],
            current_pos: [0.; 4],
            z_factor: 0.,
            z_offset: 0.,
            traverse_complete: false,
            distance_checked: 0.,
            total_move_length: 0.,
            axis_move: [false; 4],
        }
    }

    // MoveSplitter.build_move
    fn build_move(&mut self, zm: &ZMesh, prev_pos: &[f64; 4], next_pos: &[f64; 4], factor: f64) -> Result<(), CommandError> {
        self.prev_pos = *prev_pos;
        self.next_pos = *next_pos;
        self.current_pos = *prev_pos;
        self.z_factor = factor;
        self.z_offset = self.calc_z_offset(zm, prev_pos)?;
        self.traverse_complete = false;
        self.distance_checked = 0.;
        let mut axes_d = [0.; 4];
        for i in 0..4 {
            axes_d[i] = self.next_pos[i] - self.prev_pos[i];
        }
        self.total_move_length = py::sum(&[axes_d[0] * axes_d[0], axes_d[1] * axes_d[1], axes_d[2] * axes_d[2]]).sqrt();
        for i in 0..4 {
            self.axis_move[i] = !isclose_zero(axes_d[i]);
        }
        Ok(())
    }

    // MoveSplitter._calc_z_offset
    #[inline]
    fn calc_z_offset(&self, zm: &ZMesh, pos: &[f64; 4]) -> Result<f64, CommandError> {
        let z = zm.calc_z(pos[0], pos[1])?;
        let offset = self.fade_offset;
        Ok(self.z_factor * (z - offset) + offset)
    }

    // MoveSplitter._set_next_move
    fn set_next_move(&mut self, distance_from_prev: f64) -> Result<(), CommandError> {
        let t = div(distance_from_prev, self.total_move_length)?;
        if t > 1. || t < 0. {
            return Err(cerr("bed_mesh: Slice distance is negative or greater than entire move length"));
        }
        for i in 0..4 {
            if self.axis_move[i] {
                self.current_pos[i] = lerp(t, self.prev_pos[i], self.next_pos[i]);
            }
        }
        Ok(())
    }

    // MoveSplitter.split
    fn split(&mut self, zm: &ZMesh) -> Result<Option<[f64; 4]>, CommandError> {
        if self.traverse_complete {
            // Traverse complete
            return Ok(None);
        }
        if self.axis_move[0] || self.axis_move[1] {
            // X and/or Y axis move, traverse if necessary
            while self.distance_checked + self.move_check_distance < self.total_move_length {
                self.distance_checked += self.move_check_distance;
                self.set_next_move(self.distance_checked)?;
                let next_z = self.calc_z_offset(zm, &self.current_pos)?;
                if (next_z - self.z_offset).abs() >= self.split_delta_z {
                    self.z_offset = next_z;
                    let mut newpos = self.current_pos;
                    newpos[2] += self.z_offset;
                    return Ok(Some(newpos));
                }
            }
        }
        // end of move reached
        self.current_pos = self.next_pos;
        self.z_offset = self.calc_z_offset(zm, &self.current_pos)?;
        // Its okay to add Z-Offset to the final move, since it will not be
        // used again.
        self.current_pos[2] += self.z_offset;
        self.traverse_complete = true;
        Ok(Some(self.current_pos))
    }
}

/// bed_mesh.BedMesh with its ProfileManager
pub struct BedMesh {
    pub z_mesh: Option<ZMesh>,
    pub last_position: [f64; 4],
    pub horizontal_move_z: f64,
    pub fade_start: f64,
    pub fade_end: f64,
    pub fade_dist: f64,
    pub log_fade_complete: bool,
    pub base_fade_target: Option<f64>,
    pub fade_target: f64,
    pub tool_offset: f64,
    pub splitter: MoveSplitter,
    /// ProfileManager.profiles (dict order)
    pub profiles: Vec<Profile>,
    /// BedMeshCalibrate's points for print_generated_points
    pub base_points: Vec<Vec<f64>>,
    pub substitutes: Vec<(usize, Vec<Vec<f64>>)>,
    pub zero_ref_pos: Option<Vec<f64>>,
    /// BedMeshCalibrate's configuration (None in unit tests)
    pub cal: Option<Calibrate>,
}

// bed_mesh.BedMesh.__init__ (the shape read the config; the MoveSplitter
// and ProfileManager parts)
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = sprobe::bed_mesh_config(p, config)?;
    load::ported(p, &["BED_MESH_OUTPUT", "BED_MESH_MAP", "BED_MESH_CLEAR", "BED_MESH_OFFSET", "BED_MESH_PROFILE", "BED_MESH_CALIBRATE"])?;
    let mut fade_start = c.fade_start;
    let mut fade_end = c.fade_end;
    let fade_dist = fade_end - fade_start;
    if fade_dist <= 0. {
        fade_start = FADE_DISABLE;
        fade_end = FADE_DISABLE;
    }
    let profiles = c
        .profiles
        .iter()
        .map(|(name, points, params)| Profile {
            name: name.clone(),
            points: ZMatrix {
                rows: points.items().unwrap_or(&[]).iter().map(|r| r.items().unwrap_or(&[]).iter().filter_map(CPyVal::as_f64).collect()).collect(),
                tuples: true,
            },
            params: MeshParams::from_shape(params),
        })
        .collect();
    let bm = BedMesh {
        z_mesh: None,
        last_position: [0.; 4],
        horizontal_move_z: c.horizontal_move_z,
        fade_start,
        fade_end,
        fade_dist,
        log_fade_complete: false,
        base_fade_target: c.fade_target,
        fade_target: 0.,
        tool_offset: 0.,
        splitter: MoveSplitter::new(c.split_delta_z, c.move_check_distance),
        profiles,
        base_points: c.base_points.clone(),
        substitutes: c.substitutes.clone(),
        zero_ref_pos: c.zero_ref_pos.clone(),
        cal: Some(Calibrate::new(&c)),
    };
    super::modules(p).borrow_mut().x.pkg_m2.mesh = Some(Rc::new(RefCell::new(bm)));
    load::on(p, "klippy:connect", |h, _| h.bed_mesh_handle_connect());
    Ok(Rc::new(c))
}

impl BedMesh {
    // BedMesh.set_mesh, up to gcode_move.reset_last_position (Host's)
    pub fn set_mesh(&mut self, mesh: Option<ZMesh>) -> Result<(), CommandError> {
        match &mesh {
            Some(m) if self.fade_end != FADE_DISABLE => {
                self.log_fade_complete = true;
                match self.base_fade_target {
                    None => self.fade_target = m.get_z_average(),
                    Some(t) => {
                        self.fade_target = t;
                        let (min_z, max_z) = m.get_z_range();
                        if !(min_z <= self.fade_target && self.fade_target <= max_z) && self.fade_target != 0. {
                            // fade target is non-zero, out of mesh range
                            let err_target = self.fade_target;
                            self.z_mesh = None;
                            self.fade_target = 0.;
                            return Err(cerr(format!(
                                "bed_mesh: ERROR, fade_target lies outside of mesh z range\nmin: {}, max: {}, fade_target: {}",
                                py::fmt_f(min_z, 4),
                                py::fmt_f(max_z, 4),
                                py::fmt_f(err_target, 4)
                            )));
                        }
                    }
                }
                let (min_z, max_z) = m.get_z_range();
                if self.fade_dist <= py::max2(min_z.abs(), max_z.abs()) {
                    self.z_mesh = None;
                    self.fade_target = 0.;
                    return Err(cerr(format!(
                        "bed_mesh:  Mesh extends outside of the fade range, please see the fade_start and fade_end options inexample-extras.cfg. fade distance: {} mesh min: {}mesh max: {}",
                        py::fmt_f(self.fade_dist, 2),
                        py::fmt_f(min_z, 4),
                        py::fmt_f(max_z, 4)
                    )));
                }
            }
            _ => self.fade_target = 0.,
        }
        self.tool_offset = 0.;
        self.z_mesh = mesh;
        // splitter.initialize(mesh, fade_target)
        self.splitter.fade_offset = self.fade_target;
        Ok(())
    }

    // BedMesh.get_z_factor
    fn get_z_factor(&self, z_pos: f64) -> f64 {
        let z_pos = z_pos + self.tool_offset;
        if z_pos >= self.fade_end {
            0.
        } else if z_pos >= self.fade_start {
            (self.fade_end - z_pos) / self.fade_dist
        } else {
            1.
        }
    }

    // BedMesh.get_position, with toolhead.get_position()'s cur_pos
    pub fn get_position_from(&mut self, cur_pos: &[f64]) -> Result<Vec<f64>, CommandError> {
        match &self.z_mesh {
            None => {
                // No mesh calibrated, so send toolhead position
                self.last_position.copy_from_slice(&cur_pos[..4]);
                self.last_position[2] -= self.fade_target;
            }
            Some(zm) => {
                // return current position minus the current z-adjustment
                let (x, y, z) = (cur_pos[0], cur_pos[1], cur_pos[2]);
                let max_adj = zm.calc_z(x, y)?;
                let mut factor = 1.;
                let z_adj = max_adj - self.fade_target;
                let fade_z_pos = z + self.tool_offset;
                if py::min2(fade_z_pos, fade_z_pos - max_adj) >= self.fade_end {
                    // Fade out is complete, no factor
                    factor = 0.;
                } else if py::max2(fade_z_pos, fade_z_pos - max_adj) >= self.fade_start {
                    // Likely in the process of fading out adjustment.
                    factor = div(self.fade_end + self.fade_target - fade_z_pos, self.fade_dist - z_adj)?;
                    factor = constrain(factor, 0., 1.);
                }
                let final_z_adj = factor * z_adj + self.fade_target;
                self.last_position = [x, y, z - final_z_adj, cur_pos[3]];
            }
        }
        Ok(self.last_position.to_vec())
    }

    // BedMesh.move: toolhead.move(pos, speed) is `th_move(pos)`
    pub fn move_with(
        &mut self,
        newpos: &[f64],
        mut th_move: impl FnMut(&[f64]) -> Result<(), CommandError>,
    ) -> Result<(), CommandError> {
        let newpos: [f64; 4] = newpos.try_into().expect("bed_mesh: a move of 4 axes");
        let factor = self.get_z_factor(newpos[2]);
        match &self.z_mesh {
            Some(zm) if py::truthy(factor) => {
                self.splitter.build_move(zm, &self.last_position, &newpos, factor)?;
                while !self.splitter.traverse_complete {
                    match self.splitter.split(zm)? {
                        Some(split_move) => th_move(&split_move)?,
                        None => return Err(cerr("Mesh Leveling: Error splitting move ")),
                    }
                }
            }
            _ => {
                // No mesh calibrated, or mesh leveling phased out.
                let [x, y, z, e] = newpos;
                if self.log_fade_complete {
                    self.log_fade_complete = false;
                    log::info(&fade_complete_msg(z, self.fade_target));
                }
                th_move(&[x, y, z + self.fade_target, e])?;
            }
        }
        self.last_position = newpos;
        Ok(())
    }

    // BedMesh.move, as steps around the toolhead's moves (which may pause:
    // no borrow of the mesh is held across them). The first move (no
    // mesh, or the fade done), or None: the split moves follow
    // (`move_split`), then `last_position` is newpos.
    fn move_begin(&mut self, newpos: &[f64; 4]) -> Result<Option<Vec<f64>>, CommandError> {
        let factor = self.get_z_factor(newpos[2]);
        match &self.z_mesh {
            Some(zm) if py::truthy(factor) => {
                self.splitter.build_move(zm, &self.last_position, newpos, factor)?;
                Ok(None)
            }
            _ => {
                // No mesh calibrated, or mesh leveling phased out.
                let [x, y, z, e] = *newpos;
                if self.log_fade_complete {
                    self.log_fade_complete = false;
                    log::info(&fade_complete_msg(z, self.fade_target));
                }
                Ok(Some(vec![x, y, z + self.fade_target, e]))
            }
        }
    }

    // BedMesh.move's split loop: the next split move, None at the end
    fn move_split(&mut self) -> Result<Option<Vec<f64>>, CommandError> {
        if self.splitter.traverse_complete {
            return Ok(None);
        }
        let zm = self.z_mesh.as_ref().expect("bed_mesh: the mesh went away during a split move");
        match self.splitter.split(zm)? {
            Some(split_move) => Ok(Some(split_move.to_vec())),
            None => Err(cerr("Mesh Leveling: Error splitting move ")),
        }
    }

    // BedMesh.get_status (update_status's dict)
    pub fn get_status(&self) -> PyVal {
        let (profile_name, mesh_min, mesh_max, probed, matrix) = match &self.z_mesh {
            None => (String::new(), (0., 0.), (0., 0.), PyVal::List(vec![PyVal::List(vec![])]), PyVal::List(vec![PyVal::List(vec![])])),
            Some(zm) => (
                zm.profile_name.clone(),
                (zm.params.min_x, zm.params.min_y),
                (zm.params.max_x, zm.params.max_y),
                matrix_pyval(&zm.get_probed_matrix()),
                matrix_pyval(&zm.get_mesh_matrix()),
            ),
        };
        PyVal::dict(vec![
            ("profile_name", PyVal::Str(profile_name)),
            ("mesh_min", PyVal::Tuple(vec![PyVal::Float(mesh_min.0), PyVal::Float(mesh_min.1)])),
            ("mesh_max", PyVal::Tuple(vec![PyVal::Float(mesh_max.0), PyVal::Float(mesh_max.1)])),
            ("probed_matrix", probed),
            ("mesh_matrix", matrix),
            ("profiles", self.profiles_pyval()),
        ])
    }

    // ProfileManager.get_profiles
    pub(crate) fn profiles_pyval(&self) -> PyVal {
        PyVal::Dict(
            self.profiles
                .iter()
                .map(|pr| {
                    let points = PyVal::List(pr.points.rows.iter().map(|r| PyVal::floats(r)).collect());
                    (PyVal::str(&pr.name), PyVal::dict(vec![("points", points), ("mesh_params", pr.params.to_pyval())]))
                })
                .collect(),
        )
    }
}

/// The transform on gcode_move (its base transform)
pub struct MeshTransform(pub Rc<RefCell<BedMesh>>);

impl MoveTransform for MeshTransform {
    // BedMesh.move(newpos, speed)
    fn move_to(&self, h: &mut dyn ThHost, newpos: &[f64], speed: f64) -> Result<(), CommandError> {
        let newpos: [f64; 4] = newpos.try_into().expect("bed_mesh: a move of 4 axes");
        let first = self.0.borrow_mut().move_begin(&newpos)?;
        match first {
            Some(pos) => toolhead::move_to(h, &pos, speed)?,
            None => loop {
                let next = self.0.borrow_mut().move_split()?;
                match next {
                    Some(split_move) => toolhead::move_to(h, &split_move, speed)?,
                    None => break,
                }
            },
        }
        self.0.borrow_mut().last_position = newpos;
        Ok(())
    }
    fn get_position(&self, th: &ToolHead) -> Vec<f64> {
        // kiln-motion's get_position can't fail: a mesh lookup error (a NaN
        // position) panics as klippy's exception would end the run
        let cur_pos = th.get_position();
        self.0
            .borrow_mut()
            .get_position_from(&cur_pos)
            .unwrap_or_else(|e| panic!("bed_mesh.get_position: {}", e.0.trim_start_matches(crate::gcode::INTERNAL)))
    }
}

/// gcode_move's base transform: bed_mesh's
pub fn transform(bm: &Rc<RefCell<BedMesh>>) -> SharedTransform {
    Rc::new(MeshTransform(bm.clone()))
}

impl Host {
    fn mesh(&self) -> Rc<RefCell<BedMesh>> {
        self.pkg_m2.mesh.clone().unwrap()
    }

    // BedMesh.handle_connect: BedMeshCalibrate.print_generated_points(
    // logging.info, truncate=True). Also bed_mesh's set_move_transform,
    // from __init__ (kiln-host makes the toolhead and gcode_move's runtime
    // after the config sections; nothing moves before klippy:connect).
    pub fn bed_mesh_handle_connect(&mut self) -> kiln_config::Result<()> {
        let t = transform(&self.mesh());
        self.mh.gm.set_base_transform(t).map_err(kiln_config::Error::config)?;
        for line in self.bed_mesh_generated_points(true) {
            log::info(&line);
        }
        Ok(())
    }

    // BedMeshCalibrate.print_generated_points: one print_func call per item
    fn bed_mesh_generated_points(&mut self, truncate: bool) -> Vec<String> {
        // probe.get_offsets()[:2] ([probe], a [bltouch], a
        // [probe_eddy_current]: the probe's runtime object)
        let (mut x_offset, mut y_offset) = (0., 0.);
        if let Some(pr) = &self.pkg_m2.probe {
            (x_offset, y_offset) = (pr.offsets.0, pr.offsets.1);
        }
        let bm = self.mesh();
        let bm = bm.borrow();
        let mut out = vec!["bed_mesh: generated points\nIndex |  Tool Adjusted  |   Probe".to_string()];
        let points = &bm.base_points;
        for (i, pt) in points.iter().enumerate() {
            if i >= 50 && truncate {
                let end = points.len() - 1;
                out.push(format!("...points {i} through {end} truncated"));
                break;
            }
            let (x, y) = (pt[0], pt[1]);
            let adj_pt = format!("({}, {})", py::fmt_f(x - x_offset, 1), py::fmt_f(y - y_offset, 1));
            let mesh_pt = format!("({}, {})", py::fmt_f(x, 1), py::fmt_f(y, 1));
            out.push(format!("  {i:<4}| {adj_pt:<16}| {mesh_pt}"));
        }
        if let Some(z) = &bm.zero_ref_pos {
            out.push(format!("bed_mesh: zero_reference_position is ({}, {})", py::fmt_f(z[0], 2), py::fmt_f(z[1], 2)));
        }
        if !bm.substitutes.is_empty() {
            out.push("bed_mesh: faulty region points".into());
            for (i, v) in &bm.substitutes {
                let pt = &points[*i];
                // repr(v): a list of (x, y) tuples
                let r: Vec<String> = v.iter().map(|c| format!("({}, {})", py::repr(c[0]), py::repr(c[1]))).collect();
                out.push(format!(
                    "{i} ({}, {}), substituted points: [{}]",
                    py::fmt_f(pt[0], 2),
                    py::fmt_f(pt[1], 2),
                    r.join(", ")
                ));
            }
        }
        out
    }

    // BedMesh.set_mesh (then gcode_move.reset_last_position)
    pub(crate) fn bed_mesh_set_mesh(&mut self, mesh: Option<ZMesh>) -> CResult {
        self.mesh().borrow_mut().set_mesh(mesh)?;
        // cache the current position before a transform takes place
        self.mh.gm.reset_last_position(&self.mh.th);
        Ok(())
    }

    /// BED_MESH_OUTPUT
    // BedMesh.cmd_BED_MESH_OUTPUT
    pub fn cmd_bed_mesh_output(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        if gcmd.get_int("PGP", Some(Some(0)), Check::NONE)?.unwrap() != 0 {
            // Print Generated Points instead of mesh
            for line in self.bed_mesh_generated_points(false) {
                self.respond_info(&line, true);
            }
            return Ok(());
        }
        let bm = self.mesh();
        let out = {
            let bm = bm.borrow();
            match &bm.z_mesh {
                None => None,
                Some(zm) => Some((zm.print_probed_matrix(), zm.print_mesh(Some(bm.horizontal_move_z)))),
            }
        };
        match out {
            None => self.respond_info("Bed has not been probed", true),
            Some((probed, mesh)) => {
                self.respond_info(&probed, true);
                let mesh = mesh?;
                self.respond_raw(&mesh);
            }
        }
        Ok(())
    }

    /// BED_MESH_MAP
    // BedMesh.cmd_BED_MESH_MAP
    pub fn cmd_bed_mesh_map(&mut self) -> CResult {
        let out = {
            let bm = self.mesh();
            let bm = bm.borrow();
            bm.z_mesh.as_ref().map(|zm| {
                let p = &zm.params;
                PyVal::dict(vec![
                    ("mesh_min", PyVal::Tuple(vec![PyVal::Float(p.min_x), PyVal::Float(p.min_y)])),
                    ("mesh_max", PyVal::Tuple(vec![PyVal::Float(p.max_x), PyVal::Float(p.max_y)])),
                    ("z_positions", matrix_pyval(&zm.get_probed_matrix())),
                ])
            })
        };
        match out {
            Some(d) => {
                let j = pyval::json_dumps(&d).map_err(internal)?;
                self.respond_raw(&format!("mesh_map_output {j}"));
            }
            None => self.respond_info("Bed has not been probed", true),
        }
        Ok(())
    }

    /// BED_MESH_CLEAR
    // BedMesh.cmd_BED_MESH_CLEAR
    pub fn cmd_bed_mesh_clear(&mut self) -> CResult {
        self.bed_mesh_set_mesh(None)
    }

    /// BED_MESH_OFFSET
    // BedMesh.cmd_BED_MESH_OFFSET
    pub fn cmd_bed_mesh_offset(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let bmr = self.mesh();
        if bmr.borrow().z_mesh.is_none() {
            self.respond_info("No mesh loaded to offset", true);
            return Ok(());
        }
        let mut offsets = [None, None];
        for (i, axis) in ["X", "Y"].iter().enumerate() {
            offsets[i] = gcmd.get_float(axis, Some(None), Check::NONE)?;
        }
        bmr.borrow_mut().z_mesh.as_mut().unwrap().set_mesh_offsets(offsets);
        if let Some(t) = gcmd.get_float("ZFADE", Some(None), Check::NONE)? {
            bmr.borrow_mut().tool_offset = t;
        }
        self.mh.gm.reset_last_position(&self.mh.th);
        Ok(())
    }

    /// BED_MESH_PROFILE
    // ProfileManager.cmd_BED_MESH_PROFILE
    pub fn cmd_bed_mesh_profile(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        for key in ["LOAD", "SAVE", "REMOVE"] {
            // gcmd.get(key, None)
            let Some(name) = gcmd.get_command_parameters().get(key).cloned() else {
                continue;
            };
            if py::strip(&name).is_empty() {
                return Err(cerr(format!("Value for parameter '{key}' must be specified")));
            }
            if name == "default" && key == "SAVE" {
                self.respond_info("Profile 'default' is reserved, please choose another profile name.", true);
            } else {
                match key {
                    "LOAD" => self.bed_mesh_load_profile(&name)?,
                    "SAVE" => self.bed_mesh_save_profile(&name),
                    _ => self.bed_mesh_remove_profile(&name),
                }
            }
            return Ok(());
        }
        let m = format!("Invalid syntax '{}'", gcmd.commandline);
        self.respond_info(&m, true);
        Ok(())
    }

    // PrinterConfig.set (configfile.py ConfigAutoSave.set's log line)
    pub fn configfile_set(&mut self, section: &str, option: &str, value: &str) {
        self.printer.configfile().borrow_mut().set(section, option, value);
        log::info(&format!("save_config: set [{section}] {option} = {value}"));
    }

    // ProfileManager.save_profile
    fn bed_mesh_save_profile(&mut self, prof_name: &str) {
        let bmr = self.mesh();
        let (probed_matrix, mesh_params) = match &bmr.borrow().z_mesh {
            None => (None, None),
            Some(zm) => (Some(zm.get_probed_matrix()), Some(zm.params.clone())),
        };
        let (Some(probed_matrix), Some(mesh_params)) = (probed_matrix, mesh_params) else {
            self.respond_info(&format!("Unable to save to profile [{prof_name}], the bed has not been probed"), true);
            return;
        };
        let cfg_name = format!("bed_mesh {prof_name}");
        // set params
        let mut z_values = String::new();
        for line in &probed_matrix {
            z_values.push_str("\n  ");
            for &p in line {
                z_values.push_str(&py::fmt_f(p, 6));
                z_values.push_str(", ");
            }
            // z_values[:-2]
            let n = z_values.chars().count();
            z_values = z_values.chars().take(n.saturating_sub(2)).collect();
        }
        self.configfile_set(&cfg_name, "version", &PROFILE_VERSION.to_string());
        self.configfile_set(&cfg_name, "points", &z_values);
        for (key, value) in mesh_params.str_items() {
            self.configfile_set(&cfg_name, key, &value);
        }
        // save copy in local storage
        let profile = Profile {
            name: prof_name.to_string(),
            points: ZMatrix { rows: probed_matrix, tuples: false },
            params: mesh_params,
        };
        {
            let mut bm = bmr.borrow_mut();
            match bm.profiles.iter_mut().find(|p| p.name == prof_name) {
                Some(p) => *p = profile,
                None => bm.profiles.push(profile),
            }
        }
        self.respond_info(
            &format!(
                "Bed Mesh state has been saved to profile [{prof_name}]\nfor the current session.  The SAVE_CONFIG command will\nupdate the printer config file and restart the printer."
            ),
            true,
        );
    }

    // ProfileManager.load_profile
    fn bed_mesh_load_profile(&mut self, prof_name: &str) -> CResult {
        let profile = self.mesh().borrow().profiles.iter().find(|p| p.name == prof_name).cloned();
        let Some(profile) = profile else {
            return Err(cerr(format!("bed_mesh: Unknown profile [{prof_name}]")));
        };
        let mut z_mesh = ZMesh::new(&profile.params, prof_name)?;
        z_mesh.build_mesh(profile.points)?;
        self.bed_mesh_set_mesh(Some(z_mesh))
    }

    // ProfileManager.remove_profile
    fn bed_mesh_remove_profile(&mut self, prof_name: &str) {
        let bmr = self.mesh();
        let i = bmr.borrow().profiles.iter().position(|p| p.name == prof_name);
        match i {
            Some(i) => {
                self.printer.configfile().borrow_mut().remove_section(&format!("bed_mesh {prof_name}"));
                bmr.borrow_mut().profiles.remove(i);
                self.respond_info(
                    &format!(
                        "Profile [{prof_name}] removed from storage for this session.\nThe SAVE_CONFIG command will update the printer\nconfiguration and restart the printer"
                    ),
                    true,
                );
            }
            None => self.respond_info(&format!("No profile named [{prof_name}] to remove"), true),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // set_adaptive_mesh's helpers against CPython's texts
    #[test]
    fn adaptive_helpers() {
        let n = adaptive_name();
        assert!(n.starts_with("adaptive-") && n.len() > 9);
        assert!(n[9..].chars().all(|c| c.is_ascii_digit() || ('A'..='F').contains(&c)));
        assert_eq!(py_ceil_int(5. * 0.2281939534883721).unwrap(), 2);
        assert_eq!(py_ceil_int(-5.5).unwrap(), -5);
        assert_eq!(py_ceil_int(-1e300).unwrap(), i64::MIN);
        assert_eq!(py_ceil_int(f64::NAN).unwrap_err().0, internal("ValueError: cannot convert float NaN to integer").0);
        assert_eq!(
            py_ceil_int(f64::NEG_INFINITY).unwrap_err().0,
            internal("OverflowError: cannot convert float infinity to integer").0
        );
        let pt = PyVal::List(vec![PyVal::Int(91), PyVal::Float(114.472)]);
        assert_eq!(polygon_coord(&pt, 0).unwrap(), 91.0);
        assert_eq!(polygon_coord(&pt, 1).unwrap(), 114.472);
        assert_eq!(polygon_coord(&PyVal::List(vec![PyVal::Bool(true), PyVal::Int(2)]), 0).unwrap(), 1.0);
        assert_eq!(polygon_coord(&PyVal::List(vec![PyVal::Int(1)]), 1).unwrap_err().0, internal("IndexError: list index out of range").0);
        assert_eq!(
            polygon_coord(&PyVal::Int(5), 0).unwrap_err().0,
            internal("TypeError: 'int' object is not subscriptable").0
        );
    }

    fn params(algo: &str, cnt: i64, pps: i64) -> MeshParams {
        MeshParams {
            min_x: 0.,
            max_x: 215.,
            min_y: 0.,
            max_y: 215.,
            x_count: cnt,
            y_count: cnt,
            mesh_x_pps: pps,
            mesh_y_pps: pps,
            algo: algo.into(),
            tension: 0.2,
            keys: PROFILE_KEYS,
        }
    }

    fn oracle_points() -> ZMatrix {
        ZMatrix {
            rows: vec![
                vec![0.08, 0.04, 0.01, 0.03, 0.07],
                vec![0.05, 0.01, -0.02, 0.0, 0.04],
                vec![0.03, -0.01, -0.04, -0.02, 0.02],
                vec![0.04, 0.0, -0.03, -0.01, 0.03],
                vec![0.09, 0.05, 0.02, 0.04, 0.08],
            ],
            tuples: true,
        }
    }

    #[test]
    fn bicubic_oracle_mesh() {
        // the oracle config's profile "default" (tools/edge-oracle/mesh.cfg):
        // klippy's status row 0 begins 0.08, 0.076435, 0.069481, 0.06075
        let mut zm = ZMesh::new(&params("bicubic", 5, 5), "default").unwrap();
        zm.build_mesh(oracle_points()).unwrap();
        let m = zm.get_mesh_matrix();
        assert_eq!(m.len(), 25);
        assert_eq!(&m[0][..4], &[0.08, 0.076435, 0.069481, 0.06075]);
        assert_eq!(zm.get_z_average(), 0.01);
        assert_eq!(zm.get_z_range(), (-0.04, 0.09));
    }

    fn bm(fade_start: f64, fade_end: f64, fade_target: Option<f64>, split_delta_z: f64, mcd: f64) -> BedMesh {
        let fade_dist = fade_end - fade_start;
        let (fs, fe) = if fade_dist <= 0. { (FADE_DISABLE, FADE_DISABLE) } else { (fade_start, fade_end) };
        BedMesh {
            z_mesh: None,
            last_position: [0.; 4],
            horizontal_move_z: 5.,
            fade_start: fs,
            fade_end: fe,
            fade_dist,
            log_fade_complete: false,
            base_fade_target: fade_target,
            fade_target: 0.,
            tool_offset: 0.,
            splitter: MoveSplitter::new(split_delta_z, mcd),
            profiles: Vec::new(),
            base_points: Vec::new(),
            substitutes: Vec::new(),
            zero_ref_pos: None,
            cal: None,
        }
    }

    /// tools/edge-oracle/mesh/fade.json (make_fade.py: the pinned
    /// bed_mesh.py's set_mesh, move and get_position, fade on)
    #[test]
    fn fade_cases() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../data/mesh/fade.json");
        let cases: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
        let f = |v: &serde_json::Value| f64::from_bits(u64::from_str_radix(v.as_str().unwrap(), 16).unwrap());
        let hx = |x: f64| format!("{:016x}", x.to_bits());
        let mut n = 0;
        for c in cases.as_array().unwrap() {
            let name = c["name"].as_str().unwrap();
            let ft = if c["fade_target"].is_null() { None } else { Some(f(&c["fade_target"])) };
            let mut b = bm(f(&c["fade_start"]), f(&c["fade_end"]), ft, f(&c["split_delta_z"]), f(&c["move_check_distance"]));
            let mut th_pos = vec![107.5, 107.5, 5., 0.];
            for (i, st) in c["steps"].as_array().unwrap().iter().enumerate() {
                let step = st["step"].as_array().unwrap();
                let mut moves: Vec<Vec<String>> = Vec::new();
                let log_before = b.log_fade_complete;
                let r = match step[0].as_str().unwrap() {
                    "load" => {
                        let mut zm = ZMesh::new(&params("bicubic", 5, 5), "default").unwrap();
                        zm.build_mesh(oracle_points()).unwrap();
                        b.set_mesh(Some(zm)).and_then(|_| b.get_position_from(&th_pos).map(|_| ()))
                    }
                    "clear" => b.set_mesh(None).and_then(|_| b.get_position_from(&th_pos).map(|_| ())),
                    "zfade" => {
                        b.tool_offset = step[1].as_f64().unwrap();
                        b.get_position_from(&th_pos).map(|_| ())
                    }
                    _ => {
                        let newpos: Vec<f64> = step[1..].iter().map(|v| v.as_f64().unwrap()).collect();
                        b.move_with(&newpos, |p| {
                            moves.push(p.iter().map(|&v| hx(v)).collect());
                            th_pos = p.to_vec();
                            Ok(())
                        })
                    }
                };
                let at = format!("{name} step {i} {step:?}");
                assert_eq!(r.err().map(|e| e.0), st["error"].as_str().map(str::to_string), "{at}: error");
                let want: Vec<Vec<String>> = serde_json::from_value(st["moves"].clone()).unwrap();
                assert_eq!(moves, want, "{at}: toolhead moves");
                let pos: Vec<String> = b.get_position_from(&th_pos).unwrap().iter().map(|&v| hx(v)).collect();
                let want: Vec<String> = serde_json::from_value(st["position"].clone()).unwrap();
                assert_eq!(pos, want, "{at}: position");
                assert_eq!(hx(b.fade_target), st["fade_target"].as_str().unwrap(), "{at}: fade_target");
                let log: Vec<String> = serde_json::from_value(st["log"].clone()).unwrap();
                if step[0] == "move" && log_before && !b.log_fade_complete {
                    assert_eq!(log, vec![fade_complete_msg(step[3].as_f64().unwrap(), b.fade_target)], "{at}: log");
                } else {
                    assert!(log.is_empty(), "{at}: log");
                }
                n += 1;
            }
        }
        assert_eq!(n, 44);
    }

    #[test]
    fn profile_errors() {
        let mut zm = ZMesh::new(&params("BICUBIC", 5, 5), "x").unwrap();
        assert!(crate::gcode::is_internal(&zm.build_mesh(oracle_points()).unwrap_err()));
        assert!(crate::gcode::is_internal(&ZMesh::new(&params("bicubic", 1, 0), "x").unwrap_err()));
        let mut short = oracle_points();
        short.rows.pop();
        let mut zm = ZMesh::new(&params("lagrange", 5, 2), "x").unwrap();
        let e = zm.build_mesh(short).unwrap_err();
        assert!(e.0.ends_with("IndexError: tuple index out of range"));
        let mut zm = ZMesh::new(&params("bicubic", 5, 5), "x").unwrap();
        zm.build_mesh(oracle_points()).unwrap();
        assert!(crate::gcode::is_internal(&zm.calc_z(f64::NAN, 1.).unwrap_err()));
    }
}

// ----------------------------------------------------------------------
// BedMeshCalibrate (part 2): BED_MESH_CALIBRATE (Kiln renames it
// _BED_MESH_CALIBRATE_BASE under its Jinja macro)
// ----------------------------------------------------------------------

/// BedMeshCalibrate.mesh_config (an OrderedDict: x_count, y_count,
/// mesh_x_pps, mesh_y_pps, algo, tension)
#[derive(Clone, Debug)]
pub struct MeshConfig {
    pub x_count: i64,
    pub y_count: i64,
    pub mesh_x_pps: i64,
    pub mesh_y_pps: i64,
    pub algo: String,
    pub tension: f64,
}

/// bed_mesh.ZrefMode
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ZrefMode {
    Disabled,
    InMesh,
    Probe,
}

/// BedMeshCalibrate's and ProbeManager's state
pub struct Calibrate {
    /// orig_config (algo as read, before _verify_algorithm)
    pub orig: MeshConfig,
    pub orig_radius: Option<f64>,
    pub orig_origin: Option<Vec<f64>>,
    pub orig_mesh_min: (f64, f64),
    pub orig_mesh_max: (f64, f64),
    pub mesh_config: MeshConfig,
    pub radius: Option<f64>,
    pub origin: Option<Vec<f64>>,
    pub mesh_min: (f64, f64),
    pub mesh_max: (f64, f64),
    pub zero_ref_pos: Option<Vec<f64>>,
    pub zref_mode: ZrefMode,
    pub faulty: sprobe::Faulty,
    /// ProbeManager.probe_helper (its points: get_std_path())
    pub helper: sprobe::ProbePoints,
    pub profile_name: Option<String>,
    /// adaptive_margin (config)
    pub adaptive_margin: f64,
}

impl Calibrate {
    fn new(c: &sprobe::BedMesh) -> Calibrate {
        let mc = MeshConfig {
            x_count: c.x_count,
            y_count: c.y_count,
            mesh_x_pps: c.mesh_pps.0,
            mesh_y_pps: c.mesh_pps.1,
            algo: c.algo.clone(),
            tension: c.tension,
        };
        let zref_mode = zref_mode(c.zero_ref_pos.as_deref(), c.mesh_min, c.mesh_max, "automatic");
        Calibrate {
            orig: MeshConfig { algo: c.orig_algo.clone(), ..mc.clone() },
            orig_radius: c.radius,
            orig_origin: c.origin.clone(),
            orig_mesh_min: c.mesh_min,
            orig_mesh_max: c.mesh_max,
            mesh_config: mc,
            radius: c.radius,
            origin: c.origin.clone(),
            mesh_min: c.mesh_min,
            mesh_max: c.mesh_max,
            zero_ref_pos: c.zero_ref_pos.clone(),
            zref_mode,
            faulty: c.faulty.clone(),
            helper: c.probe_helper.clone(),
            profile_name: Some("default".into()),
            adaptive_margin: c.adaptive_margin,
        }
    }
}

// ProbeManager.generate_points' zref_mode
fn zref_mode(zero_ref_pos: Option<&[f64]>, mesh_min: (f64, f64), mesh_max: (f64, f64), method: &str) -> ZrefMode {
    match zero_ref_pos {
        None => ZrefMode::Disabled,
        Some(_) if method == "manual" => ZrefMode::Disabled,
        Some(z) if within(z, mesh_min, mesh_max) => ZrefMode::InMesh,
        Some(_) => ZrefMode::Probe,
    }
}

// bed_mesh.within (tol 0)
fn within(coord: &[f64], min_c: (f64, f64), max_c: (f64, f64)) -> bool {
    max_c.0 >= coord[0] && coord[0] >= min_c.0 && max_c.1 >= coord[1] && coord[1] >= min_c.1
}

/// `point[i]` of an exclude_object polygon point as set_adaptive_mesh
/// takes it (then used as a float: `x - margin`)
fn polygon_coord(point: &PyVal, i: usize) -> Result<f64, CommandError> {
    let v = match point {
        PyVal::List(l) | PyVal::Tuple(l) => match l.get(i) {
            Some(v) => v,
            None => return Err(index_error(matches!(point, PyVal::Tuple(_)))),
        },
        PyVal::Int(_) | PyVal::BigInt(_) | PyVal::Bool(_) | PyVal::Float(_) | PyVal::None => {
            return Err(internal(format!("TypeError: '{}' object is not subscriptable", pyval::type_name(point))));
        }
        _ => return Err(not_ported("an exclude_object polygon point that is not a list")),
    };
    match v {
        PyVal::Float(f) => Ok(*f),
        _ => match pyval::int_to_float(v) {
            Some(r) => r.map_err(|e| internal(e.text())),
            None => Err(not_ported("an exclude_object polygon coordinate that is not a number")),
        },
    }
}

/// ZMesh's name without a profile: "adaptive-%X" % id(self). id() is the
/// object's address (it differs per run: the oracle masks it); here the
/// address of a fresh heap block
fn adaptive_name() -> String {
    let b = Box::new(0u64);
    format!("adaptive-{:X}", &*b as *const u64 as usize)
}

/// Python `int(math.ceil(x))`; beyond i64 it saturates (the callers only
/// compare it with small counts)
fn py_ceil_int(x: f64) -> Result<i64, CommandError> {
    if x.is_nan() {
        return Err(internal("ValueError: cannot convert float NaN to integer"));
    }
    if x.is_infinite() {
        return Err(internal("OverflowError: cannot convert float infinity to integer"));
    }
    Ok(x.ceil() as i64)
}

// bed_mesh.isclose(a, b, abs_tol=tol)
fn isclose_tol(a: f64, b: f64, abs_tol: f64) -> bool {
    (a - b).abs() <= py::max2(1e-09 * py::max2(a.abs(), b.abs()), abs_tol)
}

// bed_mesh.parse_gcmd_pair
fn parse_gcmd_pair(gcmd: &GCodeCommand, name: &str, minval: Option<i64>) -> Result<(i64, i64), CommandError> {
    let bad = || cerr(format!("Unable to parse parameter '{name}'"));
    let raw = gcmd.get(name, None)?.unwrap();
    let mut pair = Vec::new();
    for v in raw.split(',') {
        pair.push(py::int_to_i64(py::parse_int(py::strip(v)).map_err(|_| bad())?));
    }
    let pair = match pair.len() {
        2 => (pair[0], pair[1]),
        1 => (pair[0], pair[0]),
        _ => return Err(bad()),
    };
    if let Some(m) = minval
        && (pair.0 < m || pair.1 < m)
    {
        return Err(cerr(format!("Parameter '{name}' must have a minimum of {m}")));
    }
    Ok(pair)
}

// bed_mesh.parse_gcmd_coord
fn parse_gcmd_coord(gcmd: &GCodeCommand, name: &str) -> Result<(f64, f64), CommandError> {
    let bad = || cerr(format!("Unable to parse parameter '{name}'"));
    let raw = gcmd.get(name, None)?.unwrap();
    let v: Vec<&str> = raw.split(',').collect();
    if v.len() != 2 {
        return Err(bad());
    }
    let a = py::parse_float(py::strip(v[0])).map_err(|_| bad())?;
    let b = py::parse_float(py::strip(v[1])).map_err(|_| bad())?;
    Ok((a, b))
}

/// Python's `v[a:b]` for a, b >= 0
fn pyslice<T>(v: &[T], a: usize, b: usize) -> &[T] {
    let a = a.min(v.len());
    &v[a..b.min(v.len()).max(a)]
}

/// Python repr of a list of float lists
fn repr_rows(rows: &[Vec<f64>]) -> String {
    let r: Vec<String> = rows.iter().map(|r| format!("[{}]", r.iter().map(|x| py::repr(*x)).collect::<Vec<_>>().join(", "))).collect();
    format!("[{}]", r.join(", "))
}

impl Host {
    fn cal(&self) -> std::cell::RefMut<'_, Calibrate> {
        std::cell::RefMut::map(self.pkg_m2.mesh.as_ref().unwrap().borrow_mut(), |b| b.cal.as_mut().expect("bed_mesh calibrate"))
    }

    // BedMeshCalibrate._verify_algorithm(gcmd.error)
    fn bed_mesh_verify_algorithm(&mut self) -> CResult {
        let mut cal = self.cal();
        let params = &mut cal.mesh_config;
        let (x_pps, y_pps) = (params.mesh_x_pps, params.mesh_y_pps);
        if params.algo != "lagrange" && params.algo != "bicubic" {
            return Err(cerr(format!("bed_mesh: Unknown algorithm <{}>", params.algo)));
        }
        // Check the algorithm against the current configuration
        let max_probe_cnt = params.x_count.max(params.y_count);
        let min_probe_cnt = params.x_count.min(params.y_count);
        if x_pps.max(y_pps) == 0 {
            // Interpolation disabled
            params.algo = "direct".into();
        } else if params.algo == "lagrange" && max_probe_cnt > 6 {
            return Err(cerr(format!(
                "bed_mesh: cannot exceed a probe_count of 6 when using lagrange interpolation. Configured Probe Count: {}, {}",
                params.x_count, params.y_count
            )));
        } else if params.algo == "bicubic" && min_probe_cnt < 4 {
            if max_probe_cnt > 6 {
                return Err(cerr(format!(
                    "bed_mesh: invalid probe_count option when using bicubic interpolation.  Combination of 3 points on one axis with more than 6 on another is not permitted. Configured Probe Count: {}, {}",
                    params.x_count, params.y_count
                )));
            }
            log::info(&format!(
                "bed_mesh: bicubic interpolation with a probe_count of less than 4 points detected.  Forcing lagrange interpolation. Configured Probe Count: {}, {}",
                params.x_count, params.y_count
            ));
            params.algo = "lagrange".into();
        }
        Ok(())
    }

    // BedMeshCalibrate.set_adaptive_mesh
    fn bed_mesh_set_adaptive_mesh(&mut self, gcmd: &GCodeCommand) -> Result<bool, CommandError> {
        if gcmd.get_int("ADAPTIVE", Some(Some(0)), Check::NONE)?.unwrap() == 0 {
            return Ok(false);
        }
        let Some(excl) = self.excl.clone() else {
            self.respond_info("Exclude objects not enabled. Using full mesh...", true);
            return Ok(false);
        };
        let objects = excl.borrow().objects.clone();
        if objects.is_empty() {
            return Ok(false);
        }
        let adaptive_margin = self.cal().adaptive_margin;
        let margin = gcmd.get_float("ADAPTIVE_MARGIN", Some(Some(adaptive_margin)), Check::NONE)?.unwrap();

        // List all exclude_object points by axis and iterate over
        // all polygon points, and pick the min and max or each axis
        let mut list_of_xs: Vec<f64> = Vec::new();
        let mut list_of_ys: Vec<f64> = Vec::new();
        self.respond_info(&format!("Found {} objects", objects.len()), true);
        for obj in &objects {
            let poly = match obj {
                PyVal::Dict(items) => items.iter().find(|(k, _)| matches!(k, PyVal::Str(s) if s == "polygon")).map(|(_, v)| v),
                _ => None,
            };
            let Some(poly) = poly else {
                return Err(internal("KeyError: 'polygon'"));
            };
            let points = match poly {
                PyVal::List(l) | PyVal::Tuple(l) => l,
                _ => return Err(not_ported("an exclude_object polygon that is not a list")),
            };
            for point in points {
                list_of_xs.push(polygon_coord(point, 0)?);
                list_of_ys.push(polygon_coord(point, 1)?);
            }
        }
        if list_of_xs.is_empty() {
            return Err(internal("ValueError: min() iterable argument is empty"));
        }

        // Define bounds of adaptive mesh area
        let mesh_min = [py::min_of(&list_of_xs), py::min_of(&list_of_ys)];
        let mesh_max = [py::max_of(&list_of_xs), py::max_of(&list_of_ys)];
        let mut adjusted_mesh_min = [mesh_min[0] - margin, mesh_min[1] - margin];
        let mut adjusted_mesh_max = [mesh_max[0] + margin, mesh_max[1] + margin];

        let (orig_min, orig_max, x_count, y_count, radius) = {
            let c = self.cal();
            (c.orig_mesh_min, c.orig_mesh_max, c.mesh_config.x_count, c.mesh_config.y_count, c.radius)
        };
        // Force margin to respect original mesh bounds
        adjusted_mesh_min[0] = py::max2(adjusted_mesh_min[0], orig_min.0);
        adjusted_mesh_min[1] = py::max2(adjusted_mesh_min[1], orig_min.1);
        adjusted_mesh_max[0] = py::min2(adjusted_mesh_max[0], orig_max.0);
        adjusted_mesh_max[1] = py::min2(adjusted_mesh_max[1], orig_max.1);

        let adjusted_mesh_size = (adjusted_mesh_max[0] - adjusted_mesh_min[0], adjusted_mesh_max[1] - adjusted_mesh_min[1]);

        // Compute a ratio between the adapted and original sizes
        let ratio = (
            div(adjusted_mesh_size.0, orig_max.0 - orig_min.0)?,
            div(adjusted_mesh_size.1, orig_max.1 - orig_min.1)?,
        );

        let pair = |a: f64, b: f64| format!("({}, {})", py::repr(a), py::repr(b));
        let list = |v: &[f64; 2]| format!("[{}, {}]", py::repr(v[0]), py::repr(v[1]));
        self.respond_info(
            &format!("Original mesh bounds: ({},{})", pair(orig_min.0, orig_min.1), pair(orig_max.0, orig_max.1)),
            true,
        );
        self.respond_info(&format!("Original probe count: ({x_count},{y_count})"), true);
        self.respond_info(&format!("Adapted mesh bounds: ({},{})", list(&adjusted_mesh_min), list(&adjusted_mesh_max)), true);
        self.respond_info(&format!("Ratio: ({}, {})", py::repr(ratio.0), py::repr(ratio.1)), true);

        let mut new_x_probe_count = py_ceil_int(x_count as f64 * ratio.0)?;
        let mut new_y_probe_count = py_ceil_int(y_count as f64 * ratio.1)?;

        // There is one case, where we may have to adjust the probe counts:
        // axis0 < 4 and axis1 > 6 (see _verify_algorithm).
        let mut min_num_of_probes = 3;
        if new_x_probe_count.max(new_y_probe_count) > 6 && new_x_probe_count.min(new_y_probe_count) < 4 {
            min_num_of_probes = 4;
        }

        new_x_probe_count = new_x_probe_count.max(min_num_of_probes);
        new_y_probe_count = new_y_probe_count.max(min_num_of_probes);

        self.respond_info(&format!("Adapted probe count: ({new_x_probe_count},{new_y_probe_count})"), true);

        // If the adapted mesh size is too small, adjust it to something
        // useful (max(float, int): the int only when it is larger).
        let adjusted_mesh_size =
            (py::max2(adjusted_mesh_size.0, new_x_probe_count as f64), py::max2(adjusted_mesh_size.1, new_y_probe_count as f64));

        let mut cal = self.cal();
        if let Some(r) = radius {
            let adapted_radius = (py::pow2(adjusted_mesh_size.0) + py::pow2(adjusted_mesh_size.1)).sqrt() / 2.;
            let adapted_origin =
                (adjusted_mesh_min[0] + (adjusted_mesh_size.0 / 2.), adjusted_mesh_min[1] + (adjusted_mesh_size.1 / 2.));
            let to_adapted_origin = (py::pow2(adapted_origin.0) + py::pow2(adapted_origin.1)).sqrt();
            // If the adapted mesh size is smaller than the default/full
            // mesh, adjust the parameters. Otherwise, just do the full mesh.
            if adapted_radius + to_adapted_origin < r {
                cal.radius = Some(adapted_radius);
                cal.origin = Some(vec![adapted_origin.0, adapted_origin.1]);
                cal.mesh_min = (-adapted_radius, -adapted_radius);
                cal.mesh_max = (adapted_radius, adapted_radius);
                let mut new_probe_count = new_x_probe_count.max(new_y_probe_count);
                // Adaptive meshes require odd number of points
                new_probe_count += 1 - new_probe_count.rem_euclid(2);
                cal.mesh_config.x_count = new_probe_count;
                cal.mesh_config.y_count = new_probe_count;
            }
        } else {
            cal.mesh_min = (adjusted_mesh_min[0], adjusted_mesh_min[1]);
            cal.mesh_max = (adjusted_mesh_max[0], adjusted_mesh_max[1]);
            cal.mesh_config.x_count = new_x_probe_count;
            cal.mesh_config.y_count = new_y_probe_count;
        }
        cal.profile_name = None;
        Ok(true)
    }

    // ProbeManager.generate_points(mesh_config, mesh_min, mesh_max, radius,
    // origin, probe_method)
    fn bed_mesh_generate_points(&mut self, probe_method: &str) -> CResult {
        let bmr = self.mesh();
        let mut bm = bmr.borrow_mut();
        let bm = &mut *bm;
        let cal = bm.cal.as_mut().unwrap();
        let mc = &cal.mesh_config;
        cal.zref_mode = zref_mode(cal.zero_ref_pos.as_deref(), cal.mesh_min, cal.mesh_max, probe_method);
        let zref = if probe_method == "manual" { None } else { cal.zero_ref_pos.as_deref() };
        let g = sprobe::generate_points(mc.x_count, mc.y_count, cal.mesh_min, cal.mesh_max, cal.radius, cal.origin.as_deref(), zref, &cal.faulty)
            .map_err(cerr)?;
        bm.base_points = g.base_points;
        bm.substitutes = g.substitutes;
        // probe_helper.update_probe_points(get_std_path(), 3): a config error
        if g.path.len() < 3 {
            return Err(crate::gcode::internal(format!("Need at least 3 probe points for {}", cal.helper.name)));
        }
        cal.helper.probe_points = g.path;
        Ok(())
    }

    // BedMeshCalibrate.update_config
    pub(crate) fn bed_mesh_update_config(&mut self, gcmd: &GCodeCommand) -> CResult {
        {
            // reset default configuration
            let mut cal = self.cal();
            cal.radius = cal.orig_radius;
            cal.origin = cal.orig_origin.clone();
            cal.mesh_min = cal.orig_mesh_min;
            cal.mesh_max = cal.orig_mesh_max;
            cal.mesh_config = cal.orig.clone();
        }
        let params = gcmd.get_command_parameters().clone();
        let mut need_cfg_update = false;
        if self.cal().radius.is_some() {
            if params.contains_key("MESH_RADIUS") {
                let r = gcmd.get_float("MESH_RADIUS", None, Check::NONE)?.unwrap();
                let r = (r * 10.).floor() / 10.;
                let mut cal = self.cal();
                cal.radius = Some(r);
                cal.mesh_min = (-r, -r);
                cal.mesh_max = (r, r);
                need_cfg_update = true;
            }
            if params.contains_key("MESH_ORIGIN") {
                let o = parse_gcmd_coord(gcmd, "MESH_ORIGIN")?;
                self.cal().origin = Some(vec![o.0, o.1]);
                need_cfg_update = true;
            }
            if params.contains_key("ROUND_PROBE_COUNT") {
                let cnt = py::int_to_i64(gcmd.get_int("ROUND_PROBE_COUNT", None, Check { minval: Some(kiln_motion::gcode::Num::I(3)), ..Check::NONE })?.unwrap());
                let mut cal = self.cal();
                cal.mesh_config.x_count = cnt;
                cal.mesh_config.y_count = cnt;
                need_cfg_update = true;
            }
        } else {
            if params.contains_key("MESH_MIN") {
                let v = parse_gcmd_coord(gcmd, "MESH_MIN")?;
                self.cal().mesh_min = v;
                need_cfg_update = true;
            }
            if params.contains_key("MESH_MAX") {
                let v = parse_gcmd_coord(gcmd, "MESH_MAX")?;
                self.cal().mesh_max = v;
                need_cfg_update = true;
            }
            if params.contains_key("PROBE_COUNT") {
                let (x_cnt, y_cnt) = parse_gcmd_pair(gcmd, "PROBE_COUNT", Some(3))?;
                let mut cal = self.cal();
                cal.mesh_config.x_count = x_cnt;
                cal.mesh_config.y_count = y_cnt;
                need_cfg_update = true;
            }
        }
        if params.contains_key("MESH_PPS") {
            let (xpps, ypps) = parse_gcmd_pair(gcmd, "MESH_PPS", Some(0))?;
            let mut cal = self.cal();
            cal.mesh_config.mesh_x_pps = xpps;
            cal.mesh_config.mesh_y_pps = ypps;
            need_cfg_update = true;
        }
        if params.contains_key("ALGORITHM") {
            let a = kiln_config::py::lower(py::strip(&gcmd.get("ALGORITHM", None)?.unwrap()));
            self.cal().mesh_config.algo = a;
            need_cfg_update = true;
        }
        need_cfg_update |= self.bed_mesh_set_adaptive_mesh(gcmd)?;
        let probe_method = gcmd.get("METHOD", Some("automatic"))?.unwrap();
        self.bed_mesh_verify_algorithm()?;
        self.bed_mesh_generate_points(&probe_method)?;
        if need_cfg_update {
            let mc = self.cal().mesh_config.clone();
            let msg = [
                format!("x_count: {}", mc.x_count),
                format!("y_count: {}", mc.y_count),
                format!("mesh_x_pps: {}", mc.mesh_x_pps),
                format!("mesh_y_pps: {}", mc.mesh_y_pps),
                format!("algo: {}", mc.algo),
                format!("tension: {}", py::repr(mc.tension)),
            ]
            .join("\n");
            log::info(&format!("Updated Mesh Configuration:\n{msg}"));
        }
        Ok(())
    }

    /// BED_MESH_CALIBRATE
    // BedMeshCalibrate.cmd_BED_MESH_CALIBRATE
    pub fn cmd_bed_mesh_calibrate(&mut self, gcmd: &GCodeCommand) -> CResult {
        let name = gcmd.get("PROFILE", Some("default"))?.unwrap();
        if py::strip(&name).is_empty() {
            return Err(cerr("Value for parameter 'PROFILE' must be specified"));
        }
        self.cal().profile_name = Some(name);
        self.bed_mesh_set_mesh(None)?;
        self.bed_mesh_update_config(gcmd)?;
        // ProbeManager.start_probe: rapid_scan needs a probe_eddy_current
        let helper = self.cal().helper.clone();
        let method = kiln_config::py::lower(&gcmd.get("METHOD", Some("automatic"))?.unwrap());
        let can_scan = self.has_probe() && self.probe_name().starts_with("probe_eddy_current");
        if method == "rapid_scan" && can_scan {
            let path = super::webhooks_ep::rapid_path(self);
            let mut g = gcmd.clone();
            return self.eddy_perform_rapid_scan(&mut g, helper.speed, helper.default_horizontal_move_z, path, |h, positions| h.bed_mesh_probe_finalize(&positions));
        }
        self.probe_points_start(&helper, true, gcmd, |h, positions| h.bed_mesh_probe_finalize(&positions))
    }

    // BedMeshCalibrate.probe_finalize
    fn bed_mesh_probe_finalize(&mut self, results: &[ProbeResult]) -> CResult {
        let mut z_offset = 0.;
        let mut positions: Vec<Vec<f64>> =
            results.iter().map(|p| vec![py::round_ndigits(p.bed_x, 2), py::round_ndigits(p.bed_y, 2), p.bed_z]).collect();
        let (zref_mode, zero_ref_pos, radius, profile_name, mesh_config) = {
            let c = self.cal();
            (c.zref_mode, c.zero_ref_pos.clone(), c.radius, c.profile_name.clone(), c.mesh_config.clone())
        };
        if zref_mode == ZrefMode::Probe {
            let ref_pos = positions.pop().unwrap();
            log::info(&format!(
                "bed_mesh: z-offset replaced with probed z value at position ({}, {}, {})",
                py::fmt_f(ref_pos[0], 2),
                py::fmt_f(ref_pos[1], 2),
                py::fmt_f(ref_pos[2], 6)
            ));
            z_offset = ref_pos[2];
        }
        let (base_points, substitutes) = {
            let bm = self.mesh();
            let bm = bm.borrow();
            (bm.base_points.clone(), bm.substitutes.clone())
        };
        // min(base_points, key=...) / max(...): the first of equal items
        let pick = |axis: usize, less: bool| {
            let mut best = base_points[0][axis];
            for p in &base_points[1..] {
                if (less && p[axis] < best) || (!less && p[axis] > best) {
                    best = p[axis];
                }
            }
            best
        };
        let params = MeshParams {
            min_x: pick(0, true),
            max_x: pick(0, false),
            min_y: pick(1, true),
            max_y: pick(1, false),
            x_count: mesh_config.x_count,
            y_count: mesh_config.y_count,
            mesh_x_pps: mesh_config.mesh_x_pps,
            mesh_y_pps: mesh_config.mesh_y_pps,
            algo: mesh_config.algo.clone(),
            tension: mesh_config.tension,
            keys: CALIBRATE_KEYS,
        };
        let (x_cnt, y_cnt) = (params.x_count, params.y_count);
        let probed_pts = positions.clone();
        if !substitutes.is_empty() {
            // Replace substituted points with the original generated
            // point.  Its Z Value is the average probed Z of the
            // substituted points.
            let mut corrected_pts: Vec<Vec<f64>> = Vec::new();
            let mut idx_offset = 0usize;
            let mut start_idx = 0usize;
            for (i, pts) in &substitutes {
                let mut fpt = base_points[*i][..2].to_vec();
                // offset the index to account for additional samples
                let idx = i + idx_offset;
                // Add "normal" points
                corrected_pts.extend(pyslice(&positions, start_idx, idx).iter().cloned());
                let zs: Vec<f64> = pyslice(&positions, idx, idx + pts.len()).iter().map(|p| p[2]).collect();
                let avg_z = div(py::sum(&zs), pts.len() as f64)?;
                idx_offset += pts.len() - 1;
                start_idx = idx + pts.len();
                fpt.push(avg_z);
                log::info(&format!(
                    "bed_mesh: Replacing value at faulty index {i} ({}, {}): avg value = {}, avg w/ z_offset = {}",
                    py::fmt_f(fpt[0], 4),
                    py::fmt_f(fpt[1], 4),
                    py::fmt_f(avg_z, 6),
                    py::fmt_f(avg_z - z_offset, 6)
                ));
                corrected_pts.push(fpt);
            }
            corrected_pts.extend(pyslice(&positions, start_idx, positions.len()).iter().cloned());
            positions = corrected_pts;
        }
        // validate length of result
        if base_points.len() != positions.len() {
            self.bed_mesh_dump_points(&base_points, &probed_pts, &positions);
            return Err(cerr(format!(
                "bed_mesh: invalid position list size, generated count: {}, probed count: {}",
                base_points.len(),
                positions.len()
            )));
        }
        let mut probed_matrix: Vec<Vec<f64>> = Vec::new();
        let mut row: Vec<f64> = Vec::new();
        let mut prev_pos = &base_points[0];
        for (pos, result) in base_points.iter().zip(&positions) {
            let offset_pos = &pos[..2];
            if !isclose_tol(offset_pos[0], result[0], 0.5) || !isclose_tol(offset_pos[1], result[1], 0.5) {
                log::info(&format!(
                    "bed_mesh: point deviation > .5mm: orig pt = ({}, {}), probed pt = ({}, {})",
                    py::fmt_f(offset_pos[0], 2),
                    py::fmt_f(offset_pos[1], 2),
                    py::fmt_f(result[0], 2),
                    py::fmt_f(result[1], 2)
                ));
            }
            let z_pos = result[2] - z_offset;
            if !isclose_tol(pos[1], prev_pos[1], 0.1) {
                // y has changed, append row and start new
                probed_matrix.push(std::mem::take(&mut row));
            }
            if pos[0] > prev_pos[0] {
                // probed in the positive direction
                row.push(z_pos);
            } else {
                // probed in the negative direction
                row.insert(0, z_pos);
            }
            prev_pos = pos;
        }
        // append last row
        probed_matrix.push(row);
        // make sure the y-axis is the correct length
        if probed_matrix.len() as i64 != y_cnt {
            return Err(cerr(format!(
                "bed_mesh: Invalid y-axis table length\nProbed table length: {} Probed Table:\n{}",
                probed_matrix.len(),
                repr_rows(&probed_matrix)
            )));
        }
        if radius.is_some() {
            // round bed, extrapolate probed values to create a square mesh
            for i in 0..probed_matrix.len() {
                let row_size = probed_matrix[i].len();
                if row_size & 1 == 0 {
                    // an even number of points in a row shouldn't be possible
                    return Err(cerr(format!(
                        "bed_mesh: incorrect number of points sampled on X\nProbed Table:\n{}",
                        repr_rows(&probed_matrix)
                    )));
                }
                let buf_cnt = (x_cnt - row_size as i64).div_euclid(2);
                if buf_cnt == 0 {
                    continue;
                }
                if buf_cnt < 0 {
                    return Err(not_ported("a round bed row longer than x_count"));
                }
                let row = &mut probed_matrix[i];
                let (first, last) = (row[0], row[row_size - 1]);
                for _ in 0..buf_cnt {
                    row.insert(0, first);
                    row.push(last);
                }
            }
        }
        // make sure that the x-axis is the correct length
        for row in &probed_matrix {
            if row.len() as i64 != x_cnt {
                return Err(cerr(format!(
                    "bed_mesh: invalid x-axis table length\nProbed table length: {} Probed Table:\n{}",
                    probed_matrix.len(),
                    repr_rows(&probed_matrix)
                )));
            }
        }
        // ZMesh(params, self._profile_name): None (an adaptive mesh) names
        // it "adaptive-%X" % id(self), a heap address as in Python
        let mesh_name = match &profile_name {
            Some(n) => n.clone(),
            None => adaptive_name(),
        };
        let mut z_mesh = ZMesh::new(&params, &mesh_name)?;
        z_mesh.build_mesh(ZMatrix { rows: probed_matrix, tuples: false })?;
        if zref_mode == ZrefMode::InMesh {
            // The reference can be anywhere in the mesh, therefore
            // it is necessary to set the reference after the initial mesh
            // is generated to lookup the correct z value.
            let z = zero_ref_pos.unwrap();
            z_mesh.set_zero_reference(z[0], z[1])?;
        }
        self.bed_mesh_set_mesh(Some(z_mesh))?;
        self.respond_info("Mesh Bed Leveling Complete", true);
        if let Some(name) = profile_name {
            self.bed_mesh_save_profile(&name);
        }
        Ok(())
    }

    // BedMeshCalibrate._dump_points
    fn bed_mesh_dump_points(&mut self, points: &[Vec<f64>], probed_pts: &[Vec<f64>], corrected_pts: &[Vec<f64>]) {
        let max_len = points.len().max(probed_pts.len()).max(corrected_pts.len());
        log::info(&format!(
            "bed_mesh: calibration point dump\nIndex | {:<17}| {:<25}| Corrected Point",
            "Generated Point", "Probed Point"
        ));
        let p3 = |p: &[f64]| format!("({}, {}, {})", py::fmt_f(p[0], 2), py::fmt_f(p[1], 2), py::fmt_f(p[2], 4));
        for i in 0..max_len {
            let gen_pt = points.get(i).map(|p| format!("({}, {})", py::fmt_f(p[0], 2), py::fmt_f(p[1], 2))).unwrap_or_default();
            let probed_pt = probed_pts.get(i).map(|p| p3(p)).unwrap_or_default();
            let corr_pt = corrected_pts.get(i).map(|p| p3(p)).unwrap_or_default();
            log::info(&format!("  {i:<4}| {gen_pt:<17}| {probed_pt:<25}| {corr_pt}"));
        }
    }
}

impl ZMesh {
    // ZMesh.set_zero_reference
    pub fn set_zero_reference(&mut self, xpos: f64, ypos: f64) -> Result<(), CommandError> {
        let offset = self.calc_z(xpos, ypos)?;
        log::info(&format!(
            "bed_mesh: setting zero reference at ({}, {}, {})",
            py::fmt_f(xpos, 2),
            py::fmt_f(ypos, 2),
            py::fmt_f(offset, 6)
        ));
        for row in self.probed.rows.iter_mut() {
            for v in row.iter_mut() {
                *v -= offset;
            }
        }
        for v in self.mesh.iter_mut() {
            *v -= offset;
        }
        Ok(())
    }
}
