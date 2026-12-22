//! extras/shaper_defs.py (the shapers' A and T, with mathutil.py's matrix
//! helpers for MZV) and extras/input_shaper.py's parameter handling
//! (`InputShaperParams`, `AxisInputShaper`). Same operation order as the
//! Python, `sum()` as CPython's compensated float sum, `**2` as libm pow,
//! so A and T come out with the same bits; the C side normalises them
//! (kin_shaper.c).

use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::py;


pub const SHAPER_VIBRATION_REDUCTION: f64 = 20.;
pub const DEFAULT_DAMPING_RATIO: f64 = 0.1;

pub type AT = (Vec<f64>, Vec<f64>);

/// `InputShaperCfg`
pub struct ShaperCfg {
    pub name: &'static str,
    pub init_func: fn(f64, f64) -> Result<AT, String>,
    pub min_freq: f64,
    pub max_damping_ratio: f64,
}

// ---- mathutil.py, NxM matrices ----

/// mat_transp
pub fn mat_transp(a: &[Vec<f64>]) -> Vec<Vec<f64>> {
    if a.is_empty() {
        return Vec::new();
    }
    (0..a[0].len()).map(|i| a.iter().map(|a_j| a_j[i]).collect()).collect()
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    // sum(map(operator.mul, a, b)): zip stops at the shorter one
    let prods: Vec<f64> = a.iter().zip(b).map(|(x, y)| x * y).collect();
    py::sum(&prods)
}

/// mat_mat_mul
pub fn mat_mat_mul(a: &[Vec<f64>], b: &[Vec<f64>]) -> Option<Vec<Vec<f64>>> {
    if a[0].len() != b.len() {
        return None;
    }
    let bt = mat_transp(b);
    Some(a.iter().map(|a_i| bt.iter().map(|bt_j| dot(a_i, bt_j)).collect()).collect())
}

/// mat_mul_transp: a * a^T, lower left computed, then mirrored
pub fn mat_mul_transp(a: &[Vec<f64>]) -> Vec<Vec<f64>> {
    let mut res: Vec<Vec<f64>> =
        a.iter().enumerate().map(|(i, a_i)| a[..i + 1].iter().map(|a_j| dot(a_i, a_j)).collect()).collect();
    let n = res.len();
    for i in 0..n {
        let ext: Vec<f64> = (i + 1..n).map(|j| res[j][i]).collect();
        res[i].extend(ext);
    }
    res
}

/// gaussian_solve(a, rhs, allow_underdetermined=False)
pub fn gaussian_solve(a: &[Vec<f64>], rhs: &[Vec<f64>]) -> Option<Vec<Vec<f64>>> {
    gaussian_solve_u(a, rhs, false)
}

/// mathutil.solve_linear_equations(eqs, ans, allow_underdetermined)
pub fn solve_linear_equations(eqs: &[Vec<f64>], ans: &[Vec<f64>], allow_underdetermined: bool) -> Option<Vec<Vec<f64>>> {
    let eqst = mat_transp(eqs);
    let eqst_eqs = mat_mul_transp(&eqst);
    let eqst_ans = mat_mat_mul(&eqst, ans)?;
    gaussian_solve_u(&eqst_eqs, &eqst_ans, allow_underdetermined)
}

/// gaussian_solve(a, rhs, allow_underdetermined)
pub fn gaussian_solve_u(a: &[Vec<f64>], rhs: &[Vec<f64>], allow_underdetermined: bool) -> Option<Vec<Vec<f64>>> {
    let mut res: Vec<Vec<f64>> = rhs.to_vec();
    let mut m: Vec<Vec<f64>> = a.to_vec();
    let rows_m = m.len();
    // Perform the LU-decomposition through Gaussian elimination
    for i in (0..rows_m).rev() {
        // Find a pivot and swap the corresponding rows
        let abs_col: Vec<f64> = m[..i + 1].iter().map(|m_j| m_j[i].abs()).collect();
        let mx = py::max_of(&abs_col);
        let j = abs_col.iter().position(|&v| v == mx).unwrap();
        if i != j {
            m.swap(i, j);
            res.swap(i, j);
        }
        // Scale the i-th row (and drop last column)
        let m_i = m[i].clone();
        let recipr = if m_i[i].abs() < 1e-10 {
            if !allow_underdetermined {
                return None;
            }
            0.
        } else {
            1. / m_i[i]
        };
        let m_i: Vec<f64> = m_i[..i].iter().map(|v| v * recipr).collect();
        let res_i: Vec<f64> = res[i].iter().map(|v| v * recipr).collect();
        m[i] = m_i.clone();
        res[i] = res_i.clone();
        // Zero-out the last column in rows prior to i, and remove last column
        for j in 0..i {
            let c = m[j][i];
            m[j] = m[j].iter().zip(&m_i).map(|(m_j_k, m_i_k)| m_j_k - c * m_i_k).collect();
            res[j] = res[j].iter().zip(&res_i).map(|(r_j_k, r_i_k)| r_j_k - c * r_i_k).collect();
        }
    }
    // Solve the system with the lower-triangular matrix
    let mut rest = mat_transp(&res);
    if rest.is_empty() {
        return Some(res);
    }
    for rest_k in rest.iter_mut() {
        for i in 1..rows_m {
            let s = dot(&m[i], &rest_k[..i]);
            rest_k[i] -= s;
        }
    }
    Some(mat_transp(&rest))
}

/// pseudo_inverse
pub fn pseudo_inverse(m: &[Vec<f64>]) -> Option<Vec<Vec<f64>>> {
    let mt = mat_transp(m);
    let mtm = mat_mul_transp(&mt);
    gaussian_solve(&mtm, &mt)
}

// ---- shaper_defs.py ----

pub fn get_none_shaper() -> AT {
    (Vec::new(), Vec::new())
}

pub fn get_zv_shaper(shaper_freq: f64, damping_ratio: f64) -> Result<AT, String> {
    let df = (1. - py::pow2(damping_ratio)).sqrt();
    let k = (-damping_ratio * std::f64::consts::PI / df).exp();
    let t_d = 1. / (shaper_freq * df);
    Ok((vec![1., k], vec![0., 0.5 * t_d]))
}

pub fn get_zvd_shaper(shaper_freq: f64, damping_ratio: f64) -> Result<AT, String> {
    let df = (1. - py::pow2(damping_ratio)).sqrt();
    let k = (-damping_ratio * std::f64::consts::PI / df).exp();
    let t_d = 1. / (shaper_freq * df);
    Ok((vec![1., 2. * k, py::pow2(k)], vec![0., 0.5 * t_d, t_d]))
}

/// get_mzv_coeffs(n, t)
pub fn get_mzv_coeffs(n: i64, t: f64) -> Result<AT, String> {
    let nf = n as f64;
    if n < 3 {
        return Err(format!("Too small n={n}, must be at least 3"));
    }
    if nf <= 2. * t + 1. + 1e-7 {
        return Err(format!(
            "Too large t={} for n={}, must be less than {}",
            py::fmt_f(t, 6), n, py::fmt_f(0.5 * (nf - 1.), 6)
        ));
    }
    // Projected shaper duration with n -> \infinity for computing shaper zeros
    let tau = t * (nf - 2.) / (nf - 2. * t - 1.);
    let tt: Vec<f64> = (0..n).map(|i| i as f64 * t / (nf - 1.)).collect();
    // Build a system of equations for A. The first equation is sum(A) = 1
    let mut m: Vec<Vec<f64>> = vec![vec![1.; n as usize]];
    let mut f: Vec<f64> = vec![1.];
    for i in 0..n - 1 {
        let w: Vec<f64> =
            tt.iter().map(|tj| 2. * std::f64::consts::PI * (1. + i as f64 / tau) * tj).collect();
        m.push(w.iter().map(|w| w.cos()).collect());
        m.push(w.iter().map(|w| w.sin()).collect());
        f.push(0.);
        f.push(0.);
    }
    let m_inv = pseudo_inverse(&m)
        .ok_or_else(|| format!("Ill-formed shaper with n={}, t={}", n, py::fmt_f(t, 6)))?;
    let a = mat_mat_mul(&[f], &mat_transp(&m_inv)).unwrap().remove(0);
    if a.iter().any(|&v| v < -0.00001) {
        return Err(format!("Negative-valued shaper with n={}, t={}", n, py::fmt_f(t, 6)));
    }
    Ok((a, tt))
}

/// get_mzv_shaper(shaper_freq, damping_ratio, n=3, t=0.0, tau=0.0)
pub fn get_mzv_shaper(shaper_freq: f64, damping_ratio: f64) -> Result<AT, String> {
    let n: i64 = 3;
    // not tau and not t
    let t = 0.75;
    let (mut a, mut tt) = get_mzv_coeffs(n, t)?;
    // Apply damping
    let df = (1. - py::pow2(damping_ratio)).sqrt();
    let k = (-2. * t * damping_ratio * std::f64::consts::PI / ((n as f64 - 1.) * df)).exp();
    let t_d = 1. / (shaper_freq * df);
    let mut kp = k;
    for i in 1..n as usize {
        tt[i] *= t_d;
        a[i] *= kp;
        kp *= k;
    }
    Ok((a, tt))
}

pub fn get_ei_shaper(shaper_freq: f64, damping_ratio: f64) -> Result<AT, String> {
    let v_tol = 1. / SHAPER_VIBRATION_REDUCTION;
    let df = (1. - py::pow2(damping_ratio)).sqrt();
    let t_d = 1. / (shaper_freq * df);
    let dr = damping_ratio;
    let a1 = (0.24968 + 0.24961 * v_tol) + ((0.80008 + 1.23328 * v_tol) + (0.49599 + 3.17316 * v_tol) * dr) * dr;
    let a3 = (0.25149 + 0.21474 * v_tol) + ((-0.83249 + 1.41498 * v_tol) + (0.85181 - 4.90094 * v_tol) * dr) * dr;
    let a2 = 1. - a1 - a3;
    let t2 = 0.4999
        + (((0.46159 + 8.57843 * v_tol) * v_tol)
            + (((4.26169 - 108.644 * v_tol) * v_tol) + ((1.75601 + 336.989 * v_tol) * v_tol) * dr) * dr)
            * dr;
    Ok((vec![a1, a2, a3], vec![0., t2 * t_d, t_d]))
}

fn from_expansion_coeffs(shaper_freq: f64, damping_ratio: f64, t: &[[f64; 4]], a: &[[f64; 4]]) -> AT {
    let tau = 1. / shaper_freq;
    let mut tt = Vec::new();
    let mut aa = Vec::new();
    let k = 4;
    for i in 0..a.len() {
        let mut u = t[i][k - 1];
        let mut v = a[i][k - 1];
        for j in 0..k - 1 {
            u = u * damping_ratio + t[i][k - j - 2];
            v = v * damping_ratio + a[i][k - j - 2];
        }
        tt.push(u * tau);
        aa.push(v);
    }
    (aa, tt)
}

pub fn get_2hump_ei_shaper(shaper_freq: f64, damping_ratio: f64) -> Result<AT, String> {
    let t = [
        [0., 0., 0., 0.],
        [0.49890, 0.16270, -0.54262, 6.16180],
        [0.99748, 0.18382, -1.58270, 8.17120],
        [1.49920, -0.09297, -0.28338, 1.85710],
    ];
    let a = [
        [0.16054, 0.76699, 2.26560, -1.22750],
        [0.33911, 0.45081, -2.58080, 1.73650],
        [0.34089, -0.61533, -0.68765, 0.42261],
        [0.15997, -0.60246, 1.00280, -0.93145],
    ];
    Ok(from_expansion_coeffs(shaper_freq, damping_ratio, &t, &a))
}

pub fn get_3hump_ei_shaper(shaper_freq: f64, damping_ratio: f64) -> Result<AT, String> {
    let t = [
        [0., 0., 0., 0.],
        [0.49974, 0.23834, 0.44559, 12.4720],
        [0.99849, 0.29808, -2.36460, 23.3990],
        [1.49870, 0.10306, -2.01390, 17.0320],
        [1.99960, -0.28231, 0.61536, 5.40450],
    ];
    let a = [
        [0.11275, 0.76632, 3.29160, -1.44380],
        [0.23698, 0.61164, -2.57850, 4.85220],
        [0.30008, -0.19062, -2.14560, 0.13744],
        [0.23775, -0.73297, 0.46885, -2.08650],
        [0.11244, -0.45439, 0.96382, -1.46000],
    ];
    Ok(from_expansion_coeffs(shaper_freq, damping_ratio, &t, &a))
}

pub static INPUT_SHAPERS: [ShaperCfg; 6] = [
    ShaperCfg { name: "zv", init_func: get_zv_shaper, min_freq: 21., max_damping_ratio: 0.99 },
    ShaperCfg { name: "mzv", init_func: get_mzv_shaper, min_freq: 23., max_damping_ratio: 0.99 },
    ShaperCfg { name: "zvd", init_func: get_zvd_shaper, min_freq: 29., max_damping_ratio: 0.99 },
    ShaperCfg { name: "ei", init_func: get_ei_shaper, min_freq: 29., max_damping_ratio: 0.4 },
    ShaperCfg { name: "2hump_ei", init_func: get_2hump_ei_shaper, min_freq: 39., max_damping_ratio: 0.3 },
    ShaperCfg { name: "3hump_ei", init_func: get_3hump_ei_shaper, min_freq: 48., max_damping_ratio: 0.2 },
];

/// `NAME(args)`: the regex `(\w+)\s*\((.*)\)$`; (name, args)
fn split_args(shaper_name: &str) -> (&str, Option<&str>) {
    if let Some(open) = shaper_name.find('(')
        && shaper_name.ends_with(')')
    {
        let name = shaper_name[..open].trim_end();
        if !name.is_empty() && name.chars().all(|c| c.is_alphanumeric() || c == '_') {
            return (name, Some(&shaper_name[open + 1..shaper_name.len() - 1]));
        }
    }
    (shaper_name, None)
}

/// get_shaper_cfg
pub fn get_shaper_cfg(shaper_name: &str) -> Option<&'static ShaperCfg> {
    let (name, _) = split_args(shaper_name);
    INPUT_SHAPERS.iter().find(|s| s.name == name)
}

/// init_shaper(shaper_name, shaper_freq, damping_ratio): the error is
/// "Failed to initialize shaper: ...". Named or positional shaper
/// arguments (`mzv(n=4)`) are not ported.
pub fn init_shaper(shaper_name: &str, shaper_freq: f64, damping_ratio: f64) -> Result<Option<AT>, String> {
    let (name, args) = split_args(shaper_name);
    if args.is_some_and(|a| !a.trim().is_empty()) {
        return Err(format!("Failed to initialize shaper: arguments not supported by kiln-host ({shaper_name})"));
    }
    for s in &INPUT_SHAPERS {
        if s.name == name {
            return (s.init_func)(shaper_freq, damping_ratio)
                .map(Some)
                .map_err(|e| format!("Failed to initialize shaper: {e}"));
        }
    }
    Ok(None)
}

// ---- input_shaper.py ----

/// `InputShaperParams`
#[derive(Clone, Debug)]
pub struct InputShaperParams {
    pub axis: char,
    pub shaper_type: String,
    pub damping_ratio: f64,
    pub shaper_freq: f64,
}

impl InputShaperParams {
    /// InputShaperParams.__init__ after its config reads (kiln-config's
    /// input_shaper shape: shaper_type, damping_ratio, shaper_freq)
    pub fn from_values(axis: char, shaper_type: &str, damping_ratio: f64, shaper_freq: f64) -> Result<InputShaperParams, String> {
        get_shaper_cfg(shaper_type).ok_or_else(|| format!("Unsupported shaper type: {shaper_type}"))?;
        let p = InputShaperParams { axis, shaper_type: shaper_type.to_string(), damping_ratio, shaper_freq };
        // Validate input shaper
        p.get_shaper(None, None, None)?;
        Ok(p)
    }

    /// update(gcmd)
    pub fn update(&mut self, gcmd: &GCodeCommand) -> Result<(), String> {
        let axis = self.axis.to_ascii_uppercase();
        let shaper_type = match gcmd.get_command_parameters().get("SHAPER_TYPE") {
            Some(s) => s.clone(),
            None => gcmd.get(&format!("SHAPER_TYPE_{axis}"), Some(&self.shaper_type)).map_err(|e| e.0)?.unwrap(),
        };
        let sconfig = get_shaper_cfg(&shaper_type.to_lowercase())
            .ok_or_else(|| format!("Unsupported shaper type: {shaper_type}"))?;
        let damping_ratio = gcmd
            .get_float(&format!("DAMPING_RATIO_{axis}"), Some(Some(self.damping_ratio)), Check::minval(0.))
            .map_err(|e| e.0)?
            .unwrap();
        if damping_ratio > sconfig.max_damping_ratio {
            return Err(format!(
                "Too high value of damping_ratio={} for shaper {} on axis {}",
                py::fmt_f(damping_ratio, 3), shaper_type, axis
            ));
        }
        let shaper_freq = gcmd
            .get_float(&format!("SHAPER_FREQ_{axis}"), Some(Some(self.shaper_freq)), Check::minval(0.))
            .map_err(|e| e.0)?
            .unwrap();
        // Validate input shaper
        self.get_shaper(Some(&shaper_type.to_lowercase()), Some(shaper_freq), Some(damping_ratio))?;
        self.damping_ratio = damping_ratio;
        self.shaper_type = shaper_type.to_lowercase();
        self.shaper_freq = shaper_freq;
        Ok(())
    }

    /// get_shaper(shaper_type=None, shaper_freq=None, damping_ratio=None)
    /// (Python's `or` fallbacks: a 0 argument takes the stored value)
    pub fn get_shaper(&self, shaper_type: Option<&str>, shaper_freq: Option<f64>, damping_ratio: Option<f64>)
        -> Result<AT, String> {
        if !py::truthy(self.shaper_freq) {
            return Ok(get_none_shaper());
        }
        let st = shaper_type.filter(|s| !s.is_empty()).unwrap_or(&self.shaper_type);
        let sf = shaper_freq.filter(|&f| py::truthy(f)).unwrap_or(self.shaper_freq);
        let dr = damping_ratio.filter(|&d| py::truthy(d)).unwrap_or(self.damping_ratio);
        // init_shaper returns None for an unknown name: get_shaper's
        // `A, T = None` would raise; get_shaper_cfg already checked it
        Ok(init_shaper(st, sf, dr)?.expect("shaper checked by get_shaper_cfg"))
    }

    /// get_status, as AxisInputShaper.report prints it
    pub fn report(&self) -> String {
        let a = self.axis;
        format!(
            "shaper_type_{a}:{} shaper_freq_{a}:{} damping_ratio_{a}:{}",
            self.shaper_type,
            py::fmt_f(self.shaper_freq, 3),
            py::fmt_f(self.damping_ratio, 6)
        )
    }
}

/// `AxisInputShaper`
#[derive(Clone, Debug)]
pub struct AxisInputShaper {
    pub params: InputShaperParams,
    pub a: Vec<f64>,
    pub t: Vec<f64>,
    pub saved: Option<AT>,
}

impl AxisInputShaper {
    pub fn from_values(axis: char, shaper_type: &str, damping_ratio: f64, shaper_freq: f64) -> Result<AxisInputShaper, String> {
        let params = InputShaperParams::from_values(axis, shaper_type, damping_ratio, shaper_freq)?;
        let (a, t) = params.get_shaper(None, None, None)?;
        Ok(AxisInputShaper { params, a, t, saved: None })
    }
    pub fn get_name(&self) -> String {
        format!("shaper_{}", self.params.axis)
    }
    pub fn n(&self) -> usize {
        self.a.len()
    }
    pub fn update(&mut self, gcmd: &GCodeCommand) -> Result<(), String> {
        self.params.update(gcmd)?;
        let (a, t) = self.params.get_shaper(None, None, None)?;
        self.a = a;
        self.t = t;
        Ok(())
    }
    pub fn is_enabled(&self) -> bool {
        self.n() > 0
    }
    pub fn disable_shaping(&mut self) {
        if self.saved.is_none() && self.n() != 0 {
            self.saved = Some((self.a.clone(), self.t.clone()));
        }
        let (a, t) = get_none_shaper();
        self.a = a;
        self.t = t;
    }
    pub fn enable_shaping(&mut self) {
        if let Some((a, t)) = self.saved.take() {
            self.a = a;
            self.t = t;
        }
    }
    /// set_shaper_kinematics(sk): input_shaper_set_shaper_params; on
    /// failure shaping off for this axis
    pub fn set_shaper_kinematics(&mut self, sk: &kiln_chelper::StepperKinematics) -> bool {
        let axis = self.params.axis;
        let success = sk.input_shaper_set_params(axis, &self.a, &self.t).is_ok();
        if !success {
            self.disable_shaping();
            let _ = sk.input_shaper_set_params(axis, &self.a, &self.t);
        }
        success
    }
}

/// `kiln-host --shaper-table`: A and T (IEEE bits) of every shaper over a
/// grid of frequencies and damping ratios, the same lines as
/// tools/edge-oracle/host_shapers.py prints from klippy's shaper_defs.py.
pub fn print_table() {
    for s in &INPUT_SHAPERS {
        for &freq in &[21.0, 33.3, 45.0, 55.0, 60.4, 70.0, 98.765, 150.0] {
            for &dr in &[0.0, 0.05, 0.1, 0.15, 0.2] {
                if dr > s.max_damping_ratio {
                    continue;
                }
                let line = match (s.init_func)(freq, dr) {
                    Ok((a, t)) => {
                        let h = |v: &[f64]| v.iter().map(|x| format!("{:016x}", x.to_bits())).collect::<Vec<_>>().join(",");
                        format!("A={} T={}", h(&a), h(&t))
                    }
                    Err(e) => format!("error {e}"),
                };
                println!("{} {} {} {}", s.name, py::repr(freq), py::repr(dr), line);
            }
        }
    }
}
