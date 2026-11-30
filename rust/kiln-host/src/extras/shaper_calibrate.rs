//! extras/shaper_calibrate.py at the pin (Klipper 29d4ec2d): the
//! accelerometer data's frequency response (Welch's PSD), the shaper fit
//! and selection, the CSV files. Stage 7 package V (decision D6).
//!
//! numpy is done as numpy does it where that can be matched: sums of
//! 1-D arrays and axis-0 reductions are numpy's pairwise sum, the mean
//! over the windows a plain sum, `x**2` on arrays a square, np.arange and
//! np.interp as their C code. The FFT, numpy's own exp and its SIMD
//! complex multiply can't be matched bit for bit: the PSDs, vibrations,
//! scores and shaper values are within D6's tolerance of the oracle
//! (tools/edge-oracle/shaper), the frequencies, smoothing, max_accel and
//! every printed line exact. Python-level float maths (the smoothing, the
//! bisection) is the Python's, operation for operation.

use kiln_motion::py;

use crate::shaper::{self, AT};

pub const MIN_FREQ: f64 = 5.;
pub const MAX_FREQ: f64 = 200.;
pub const WINDOW_T_SEC: f64 = 0.5;
pub const MAX_SHAPER_FREQ: f64 = 150.;
pub const TEST_DAMPING_RATIOS: [f64; 3] = [0.075, 0.1, 0.15];
pub const AUTOTUNE_SHAPERS: [&str; 5] = ["zv", "mzv", "ei", "2hump_ei", "3hump_ei"];

/// numpy's algorithms where their order of operations matters
pub mod npy {
    /// numpy's pairwise_sum (DOUBLE_pairwise_sum, PW_BLOCKSIZE 128): the
    /// sum of a 1-D array and of an axis-0 reduction
    pub fn pairwise_sum(a: &[f64]) -> f64 {
        let n = a.len();
        if n < 8 {
            let mut res = 0.;
            for &v in a {
                res += v;
            }
            res
        } else if n <= 128 {
            let mut r = [0f64; 8];
            r.copy_from_slice(&a[..8]);
            let mut i = 8;
            while i < n - (n % 8) {
                for j in 0..8 {
                    r[j] += a[i + j];
                }
                i += 8;
            }
            let mut res = ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
            while i < n {
                res += a[i];
                i += 1;
            }
            res
        } else {
            let mut n2 = n / 2;
            n2 -= n2 % 8;
            pairwise_sum(&a[..n2]) + pairwise_sum(&a[n2..])
        }
    }

    /// np.arange(start, stop, step) for floats: ceil((stop - start) /
    /// step) values, `start + i*delta` with delta = (start + step) - start
    /// (PyArray_ArangeObj, DOUBLE_fill)
    pub fn arange(start: f64, stop: f64, step: f64) -> Vec<f64> {
        let len = ((stop - start) / step).ceil();
        if !(len > 0.) {
            return Vec::new();
        }
        let len = len as usize;
        let mut out = Vec::with_capacity(len);
        out.push(start);
        if len > 1 {
            out.push(start + step);
        }
        let delta = if len > 1 { out[1] - start } else { 0. };
        for i in 2..len {
            out.push(start + i as f64 * delta);
        }
        out
    }

    /// np.interp(x, xp, fp) (arr_interp; xp increasing): fp[0] left of
    /// xp, fp[-1] right of it, the slopes computed first when xp is not
    /// longer than x
    pub fn interp(x: &[f64], xp: &[f64], fp: &[f64]) -> Vec<f64> {
        let n = xp.len();
        let (lval, rval) = (fp[0], fp[n - 1]);
        if n == 1 {
            return x.iter().map(|&v| if v < xp[0] { lval } else if v > xp[0] { rval } else { fp[0] }).collect();
        }
        let slopes: Option<Vec<f64>> =
            (n <= x.len()).then(|| (0..n - 1).map(|i| (fp[i + 1] - fp[i]) / (xp[i + 1] - xp[i])).collect());
        x.iter()
            .map(|&xv| {
                if xv.is_nan() {
                    return xv;
                }
                // binary_search_with_guess: the last j with xp[j] <= xv
                if xv < xp[0] {
                    return lval;
                }
                if xv > xp[n - 1] {
                    return rval;
                }
                let j = xp.partition_point(|&v| v <= xv) - 1;
                if j == n - 1 {
                    return fp[j];
                }
                if xp[j] == xv {
                    return fp[j];
                }
                let slope = match &slopes {
                    Some(s) => s[j],
                    None => (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]),
                };
                let mut r = slope * (xv - xp[j]) + fp[j];
                if r.is_nan() {
                    r = slope * (xv - xp[j + 1]) + fp[j + 1];
                    if r.is_nan() && fp[j] == fp[j + 1] {
                        r = fp[j];
                    }
                }
                r
            })
            .collect()
    }

    /// np.maximum: NaN if either is NaN
    pub fn maximum(a: f64, b: f64) -> f64 {
        if a.is_nan() || b.is_nan() {
            f64::NAN
        } else if b > a {
            b
        } else {
            a
        }
    }

    /// ndarray.max() (NaN propagates)
    pub fn max(a: &[f64]) -> f64 {
        let mut r = a[0];
        for &v in &a[1..] {
            r = maximum(r, v);
        }
        r
    }

    /// ndarray.min() (NaN propagates)
    pub fn min(a: &[f64]) -> f64 {
        let mut r = a[0];
        for &v in &a[1..] {
            if r.is_nan() || v.is_nan() {
                r = f64::NAN;
            } else if v < r {
                r = v;
            }
        }
        r
    }

    // numpy's i0 Chebyshev coefficients (_i0A, interval [0, 8])
    const I0A: [f64; 30] = [
        -4.41534164647933937950e-18,
        3.33079451882223809783e-17,
        -2.43127984654795469359e-16,
        1.71539128555513303061e-15,
        -1.16853328779934516808e-14,
        7.67618549860493561688e-14,
        -4.85644678311192946090e-13,
        2.95505266312963983461e-12,
        -1.72682629144155570723e-11,
        9.67580903537323691224e-11,
        -5.18979560163526290666e-10,
        2.65982372468238665035e-9,
        -1.30002500998624804212e-8,
        6.04699502254191894932e-8,
        -2.67079385394061173391e-7,
        1.11738753912010371815e-6,
        -4.41673835845875056359e-6,
        1.64484480707288970893e-5,
        -5.75419501008210370398e-5,
        1.88502885095841655729e-4,
        -5.76375574538582365885e-4,
        1.63947561694133579842e-3,
        -4.32430999505057594430e-3,
        1.05464603945949983183e-2,
        -2.37374148058994688156e-2,
        4.93052842396707084878e-2,
        -9.49010970480476444210e-2,
        1.71620901522208775349e-1,
        -3.04682672343198398683e-1,
        6.76795274409476084995e-1,
    ];
    // _i0B, interval (8, inf)
    const I0B: [f64; 25] = [
        -7.23318048787475395456e-18,
        -4.83050448594418207126e-18,
        4.46562142029675999901e-17,
        3.46122286769746109310e-17,
        -2.82762398051658348494e-16,
        -3.42548561967721913462e-16,
        1.77256013305652638360e-15,
        3.81168066935262242075e-15,
        -9.55484669882830764870e-15,
        -4.15056934728722208663e-14,
        1.54008621752140982691e-14,
        3.85277838274214270114e-13,
        7.18012445138366623367e-13,
        -1.79417853150680611778e-12,
        -1.32158118404477131188e-11,
        -3.14991652796324136454e-11,
        1.18891471078464383424e-11,
        4.94060238822496958910e-10,
        3.39623202570838634515e-9,
        2.26666899049817806459e-8,
        2.04891858946906374183e-7,
        2.89137052083475648297e-6,
        6.88975834691682398426e-5,
        3.36911647825569408990e-3,
        8.04490411014108831608e-1,
    ];

    // _chbevl(x, vals)
    fn chbevl(x: f64, vals: &[f64]) -> f64 {
        let mut b0 = vals[0];
        let mut b1 = 0.;
        let mut b2 = 0.;
        for &v in &vals[1..] {
            b2 = b1;
            b1 = b0;
            b0 = x * b1 - b2 + v;
        }
        0.5 * (b0 - b2)
    }

    /// np.i0 (_i0_1 up to 8, _i0_2 beyond)
    pub fn i0(x: f64) -> f64 {
        let x = x.abs();
        if x <= 8.0 {
            x.exp() * chbevl(x / 2.0 - 2., &I0A)
        } else {
            x.exp() * chbevl(32.0 / x - 2.0, &I0B) / x.sqrt()
        }
    }

    /// np.kaiser(m, beta)
    pub fn kaiser(m: usize, beta: f64) -> Vec<f64> {
        if m == 1 {
            return vec![1.];
        }
        let mf = m as f64;
        let alpha = (mf - 1.) / 2.0;
        let i0_beta = i0(beta);
        (0..m)
            .map(|n| {
                let r = (n as f64 - alpha) / alpha;
                i0(beta * (1. - r * r).sqrt()) / i0_beta
            })
            .collect()
    }

    /// The power spectrum |rfft(x)|^2 of real windows of a power-of-two
    /// length: an iterative radix-2 FFT with the twiddles from cos and sin
    /// of each angle (numpy's pocketfft differs in the last bits)
    pub struct Fft {
        n: usize,
        tw: Vec<(f64, f64)>,
        rev: Vec<u32>,
        buf: Vec<(f64, f64)>,
    }

    impl Fft {
        pub fn new(n: usize) -> Fft {
            assert!(n.is_power_of_two(), "Fft: {n} is not a power of two");
            let bits = n.trailing_zeros();
            let tw = (0..n / 2)
                .map(|k| {
                    let a = -2. * std::f64::consts::PI * k as f64 / n as f64;
                    (a.cos(), a.sin())
                })
                .collect();
            let rev = (0..n as u32).map(|i| if bits == 0 { 0 } else { i.reverse_bits() >> (32 - bits) }).collect();
            Fft { n, tw, rev, buf: vec![(0., 0.); n] }
        }

        /// rfft(x) into out[0..=n/2] as (re, im)
        pub fn rfft(&mut self, x: &[f64], out: &mut Vec<(f64, f64)>) {
            let n = self.n;
            for i in 0..n {
                self.buf[self.rev[i] as usize] = (x[i], 0.);
            }
            let mut len = 2;
            while len <= n {
                let half = len / 2;
                let step = n / len;
                for start in (0..n).step_by(len) {
                    for k in 0..half {
                        let (wr, wi) = self.tw[k * step];
                        let (br, bi) = self.buf[start + k + half];
                        let tr = br * wr - bi * wi;
                        let ti = br * wi + bi * wr;
                        let (ar, ai) = self.buf[start + k];
                        self.buf[start + k] = (ar + tr, ai + ti);
                        self.buf[start + k + half] = (ar - tr, ai - ti);
                    }
                }
                len *= 2;
            }
            out.clear();
            out.extend_from_slice(&self.buf[..n / 2 + 1]);
        }
    }

    /// np.fft.rfftfreq(n, d)
    pub fn rfftfreq(n: usize, d: f64) -> Vec<f64> {
        let val = 1.0 / (n as f64 * d);
        (0..n / 2 + 1).map(|i| i as f64 * val).collect()
    }
}

/// shaper_calibrate.CalibrationData (data_sets flat: add_data moves the
/// other's sets after it, as get_datasets() lists them)
#[derive(Clone, Debug)]
pub struct CalibrationData {
    pub name: Option<String>,
    pub freq_bins: Vec<f64>,
    pub psd_sum: Vec<f64>,
    pub psd_x: Vec<f64>,
    pub psd_y: Vec<f64>,
    pub psd_z: Vec<f64>,
    normalized: bool,
    pub data_sets: Vec<CalibrationData>,
}

impl CalibrationData {
    pub fn new(name: Option<String>, freq_bins: Vec<f64>, psd_sum: Vec<f64>, psd_x: Vec<f64>, psd_y: Vec<f64>, psd_z: Vec<f64>)
        -> CalibrationData {
        CalibrationData { name, freq_bins, psd_sum, psd_x, psd_y, psd_z, normalized: false, data_sets: Vec::new() }
    }

    // add_data
    pub fn add_data(&mut self, mut other: CalibrationData) {
        let more = std::mem::take(&mut other.data_sets);
        self.data_sets.push(other);
        self.data_sets.extend(more);
    }

    // normalize_to_frequencies
    pub fn normalize_to_frequencies(&mut self) {
        if !self.normalized {
            let fb = &self.freq_bins;
            for psd in [&mut self.psd_sum, &mut self.psd_x, &mut self.psd_y, &mut self.psd_z] {
                // Avoid division by zero errors
                for (p, f) in psd.iter_mut().zip(fb) {
                    *p /= f + 0.1;
                }
                // Remove low-frequency noise
                for (p, f) in psd.iter_mut().zip(fb) {
                    if *f < 2. * MIN_FREQ {
                        let r = 2. * MIN_FREQ / (f + 0.1);
                        *p *= (-(r * r) + 1.).exp();
                    }
                }
            }
            self.normalized = true;
        }
        for other in &mut self.data_sets {
            other.normalize_to_frequencies();
        }
    }

    /// get_psd(axis)
    pub fn get_psd(&self, axis: &str) -> &[f64] {
        match axis {
            "x" => &self.psd_x,
            "y" => &self.psd_y,
            "z" => &self.psd_z,
            _ => &self.psd_sum,
        }
    }

    /// get_datasets()
    pub fn get_datasets(&self) -> Vec<&CalibrationData> {
        std::iter::once(self).chain(self.data_sets.iter()).collect()
    }
}

/// shaper_calibrate.CalibrationResult (freq_bins: fit_shaper's
/// np.arange(min_freq, max_freq, 0.2); vals: on those bins)
#[derive(Clone, Debug)]
pub struct CalibrationResult {
    pub name: &'static str,
    pub freq: f64,
    pub freq_bins: Vec<f64>,
    pub vals: Vec<f64>,
    pub vibrs: f64,
    pub smoothing: f64,
    pub score: f64,
    pub max_accel: f64,
}

/// One fit_shaper result without its values (the fit keeps hundreds;
/// the values of the few that are used are computed again, the same
/// operations giving the same bits)
#[derive(Clone, Copy, Debug)]
pub struct FitPoint {
    pub freq: f64,
    pub vibrs: f64,
    pub smoothing: f64,
    pub score: f64,
    pub max_accel: f64,
}

/// Python's int(x).bit_length() for a finite float; Err: int()'s error
fn int_bit_length(x: f64) -> Result<u32, String> {
    if x.is_nan() {
        return Err("ValueError: cannot convert float NaN to integer".into());
    }
    if x.is_infinite() {
        return Err("OverflowError: cannot convert float infinity to integer".into());
    }
    let t = x.trunc().abs();
    if t >= 18446744073709551616. {
        return Ok(t.log2().floor() as u32 + 1);
    }
    let i = t as u64;
    Ok(64 - i.leading_zeros())
}

// ShaperCalibrate._psd(x, fs, nfft): (freqs, psd)
fn psd(x: &[f64], fs: f64, nfft: usize, fft: &mut npy::Fft, window: &[f64], scale: f64) -> (Vec<f64>, Vec<f64>) {
    // Split into overlapping windows of size nfft
    let overlap = nfft / 2;
    let step = nfft - overlap;
    let n_windows = (x.len() - overlap) / step;
    let nbins = nfft / 2 + 1;
    // result *= scale / fs
    let s = scale / fs;
    let mut acc = vec![0f64; nbins];
    let mut seg = vec![0f64; nfft];
    let mut out = Vec::with_capacity(nbins);
    for w in 0..n_windows {
        let xs = &x[w * step..w * step + nfft];
        // First detrend, then apply windowing function
        let mean = npy::pairwise_sum(xs) / nfft as f64;
        for i in 0..nfft {
            seg[i] = window[i] * (xs[i] - mean);
        }
        // Calculate frequency response for each window using FFT
        fft.rfft(&seg, &mut out);
        for (b, &(re, im)) in out.iter().enumerate() {
            // np.conjugate(result) * result, real part
            let mut p = re * re - (-im) * im;
            p *= s;
            // one-sided: doubled except DC and the Nyquist point
            if b >= 1 && b < nbins - 1 {
                p *= 2.;
            }
            // Welch's algorithm: the windows' mean (a plain sum)
            acc[b] += p;
        }
    }
    let psd = acc.iter().map(|a| a / n_windows as f64).collect();
    // Calculate the frequency bins
    let freqs = npy::rfftfreq(nfft, 1. / fs);
    (freqs, psd)
}

/// The frequency response's inputs: N, T, the sampling rate and the
/// window size of calc_freq_response
pub fn calc_params(data: &[[f64; 4]]) -> Result<(usize, f64, f64, usize), String> {
    let n = data.len();
    let t = data[n - 1][0] - data[0][0];
    let sampling_freq = n as f64 / t;
    // Round up to the nearest power of 2 for faster FFT
    let m = 1usize << int_bit_length(sampling_freq * WINDOW_T_SEC - 1.)?;
    Ok((n, t, sampling_freq, m))
}

/// ShaperCalibrate.calc_freq_response(name, raw_values): None when there
/// are no samples or not more than one window of them; Err: the
/// exception's text (an IndexError for an empty array, int()'s errors)
pub fn calc_freq_response(name: Option<String>, data: &[[f64; 4]]) -> Result<Option<CalibrationData>, String> {
    if data.is_empty() {
        return Ok(None);
    }
    let (n, _t, sampling_freq, m) = calc_params(data)?;
    if n <= m {
        return Ok(None);
    }
    // Calculate PSD (power spectral density) of vibrations per
    // frequency bins (the same bins for X, Y, and Z)
    let window = npy::kaiser(m, 6.);
    // Compensation for windowing loss
    let sq: Vec<f64> = window.iter().map(|w| w * w).collect();
    let scale = 1.0 / npy::pairwise_sum(&sq);
    let mut fft = npy::Fft::new(m);
    let col = |k: usize| -> Vec<f64> { data.iter().map(|r| r[k]).collect() };
    let (fx, px) = psd(&col(1), sampling_freq, m, &mut fft, &window, scale);
    let (_, py_) = psd(&col(2), sampling_freq, m, &mut fft, &window, scale);
    let (_, pz) = psd(&col(3), sampling_freq, m, &mut fft, &window, scale);
    let sum = px.iter().zip(&py_).zip(&pz).map(|((a, b), c)| a + b + c).collect();
    Ok(Some(CalibrationData::new(name, fx, sum, px, py_, pz)))
}

/// MEASURE_AXES_NOISE's means of psd_x, psd_y, psd_z (ndarray.mean:
/// the pairwise sum over the count)
pub fn psd_mean(psd: &[f64]) -> f64 {
    npy::pairwise_sum(psd) / psd.len() as f64
}

// ShaperCalibrate._estimate_shaper(shaper, test_damping_ratio, test_freqs)
fn estimate_shaper(shaper: &AT, test_damping_ratio: f64, test_freqs: &[f64]) -> Vec<f64> {
    let (a, t) = shaper;
    let inv_d = 1. / npy::pairwise_sum(a);
    let t_last = t[t.len() - 1];
    let df = (1. - py::pow2(test_damping_ratio)).sqrt();
    let two_pi = 2. * std::f64::consts::PI;
    test_freqs
        .iter()
        .map(|&f| {
            let omega = two_pi * f;
            let damping = test_damping_ratio * omega;
            let omega_d = omega * df;
            let (mut s, mut c) = (0., 0.);
            for (aj, tj) in a.iter().zip(t) {
                let w = aj * (-damping * (t_last - tj)).exp();
                s += w * (omega_d * tj).sin();
                c += w * (omega_d * tj).cos();
            }
            (s * s + c * c).sqrt() * inv_d
        })
        .collect()
}

// ShaperCalibrate._estimate_remaining_vibrations
fn estimate_remaining_vibrations(shaper: &AT, test_damping_ratio: f64, freq_bins: &[f64], psd: &[f64]) -> (f64, Vec<f64>) {
    let vals = estimate_shaper(shaper, test_damping_ratio, freq_bins);
    // The input shaper can only reduce the amplitude of vibrations by
    // SHAPER_VIBRATION_REDUCTION times, so all vibrations below that
    // threshold can be igonred
    let vibr_threshold = npy::max(psd) / shaper::SHAPER_VIBRATION_REDUCTION;
    let rem: Vec<f64> = vals.iter().zip(psd).map(|(v, p)| npy::maximum(v * p - vibr_threshold, 0.)).collect();
    let all: Vec<f64> = psd.iter().map(|p| npy::maximum(p - vibr_threshold, 0.)).collect();
    (npy::pairwise_sum(&rem) / npy::pairwise_sum(&all), vals)
}

/// ShaperCalibrate._get_shaper_smoothing(shaper, accel=5000, scv=5.):
/// sum(A) of Python floats (compensated), sum(A[i]*T[i]) of numpy
/// scalars (plain), `(T[i]-ts)**2` as libm pow
pub fn get_shaper_smoothing(shaper: &AT, accel: f64, scv: f64) -> f64 {
    let half_accel = accel * 0.5;
    let (a, t) = shaper;
    let inv_d = 1. / py::sum(a);
    let n = t.len();
    // Calculate input shaper shift
    let mut s = 0.;
    for i in 0..n {
        s += a[i] * t[i];
    }
    let ts = s * inv_d;
    // Calculate offset for 90 and 180 degrees turn
    let mut offset_90 = 0.;
    let mut offset_180 = 0.;
    for i in 0..n {
        if t[i] >= ts {
            // Calculate offset for one of the axes
            offset_90 += a[i] * (scv + half_accel * (t[i] - ts)) * (t[i] - ts);
        }
        offset_180 += a[i] * half_accel * py::pow2(t[i] - ts);
    }
    offset_90 *= inv_d * 2f64.sqrt();
    offset_180 *= inv_d;
    py::max2(offset_90, offset_180)
}

// ShaperCalibrate._bisect(func)
fn bisect(func: impl Fn(f64) -> bool) -> f64 {
    let mut left = 1.;
    let mut right = 1.;
    if !func(1e-9) {
        return 0.;
    }
    while !func(left) {
        right = left;
        left *= 0.5;
    }
    if right == left {
        while func(right) {
            right *= 2.;
        }
    }
    while right - left > 1e-8 {
        let middle = (left + right) * 0.5;
        if func(middle) {
            left = middle;
        } else {
            right = middle;
        }
    }
    left
}

/// ShaperCalibrate.find_shaper_max_accel(shaper, scv)
pub fn find_shaper_max_accel(shaper: &AT, scv: f64) -> f64 {
    // Just some empirically chosen value which produces good projections
    // for max_accel without much smoothing
    const TARGET_SMOOTHING: f64 = 0.12;
    bisect(|test_accel| get_shaper_smoothing(shaper, test_accel, scv) <= TARGET_SMOOTHING)
}

/// `x**1.5` (libm pow, as CPython's float_pow and numpy's scalar power)
fn pow(x: f64, y: f64) -> f64 {
    unsafe extern "C" {
        fn pow(x: f64, y: f64) -> f64;
    }
    unsafe { pow(x, std::hint::black_box(y)) }
}

/// fit_shaper's options (find_best_shaper's arguments)
#[derive(Clone, Debug, Default)]
pub struct FitOpts {
    pub damping_ratio: Option<f64>,
    pub scv: f64,
    pub max_smoothing: Option<f64>,
    pub max_vibrations: Option<f64>,
    pub test_damping_ratios: Option<Vec<f64>>,
    pub max_freq: Option<f64>,
}

/// fit_shaper's output: the selected point first, then every point in
/// the order computed (high to low frequency), the shared frequency bins
#[derive(Clone, Debug)]
pub struct Fit {
    pub name: &'static str,
    pub points: Vec<FitPoint>,
    pub freq_bins: Vec<f64>,
    damping_ratio: f64,
    test_damping_ratios: Vec<f64>,
    max_freq: f64,
}

fn shaper_name(name: &str) -> &'static str {
    shaper::INPUT_SHAPERS.iter().find(|s| s.name == name).map(|s| s.name).unwrap_or("?")
}

/// ShaperCalibrate.fit_shaper(shaper_name, calibration_data, None,
/// damping_ratio, scv, max_smoothing, max_vibrations,
/// test_damping_ratios, max_freq)
pub fn fit_shaper(name: &str, calibration_data: &CalibrationData, o: &FitOpts) -> Result<Fit, String> {
    let name = shaper_name(name);
    let damping_ratio = o.damping_ratio.filter(|&d| py::truthy(d)).unwrap_or(shaper::DEFAULT_DAMPING_RATIO);
    let test_damping_ratios =
        o.test_damping_ratios.clone().filter(|v| !v.is_empty()).unwrap_or_else(|| TEST_DAMPING_RATIOS.to_vec());
    // shaper_freqs (None, None, None)
    let freq_end = MAX_SHAPER_FREQ;
    let cfg_min = shaper::get_shaper_cfg(name).ok_or_else(|| format!("AttributeError: 'NoneType' object has no attribute 'min_freq'"))?.min_freq;
    let freq_start = py::min2(cfg_min, freq_end - 1e-7);
    let freq_step = 0.2;
    let test_freqs = npy::arange(freq_start, freq_end, freq_step);
    if test_freqs.is_empty() {
        return Err("ValueError: zero-size array to reduction operation maximum which has no identity".into());
    }
    let max_freq = py::max2(o.max_freq.filter(|&f| py::truthy(f)).unwrap_or(MAX_FREQ), npy::max(&test_freqs));
    let datasets = calibration_data.get_datasets();
    let mut min_freq = max_freq;
    for data in &datasets {
        min_freq = py::min2(min_freq, npy::min(&data.freq_bins));
    }
    // each data set's bins and PSD up to max_freq
    let masked: Vec<(Vec<f64>, Vec<f64>)> = datasets
        .iter()
        .map(|d| {
            let keep: Vec<usize> = (0..d.freq_bins.len()).filter(|&i| d.freq_bins[i] <= max_freq).collect();
            (keep.iter().map(|&i| d.freq_bins[i]).collect(), keep.iter().map(|&i| d.psd_sum[i]).collect())
        })
        .collect();
    let shaper_freq_bins = npy::arange(min_freq, max_freq, 0.2);
    let fit = |points: Vec<FitPoint>| Fit {
        name,
        points,
        freq_bins: shaper_freq_bins.clone(),
        damping_ratio,
        test_damping_ratios: test_damping_ratios.clone(),
        max_freq,
    };
    let mut best: Option<usize> = None;
    let mut results: Vec<FitPoint> = Vec::with_capacity(test_freqs.len());
    for &test_freq in test_freqs.iter().rev() {
        let mut shaper_vibrations = 0.;
        let sh = shaper::init_shaper(name, test_freq, damping_ratio)?.ok_or("TypeError: cannot unpack non-iterable NoneType object")?;
        let shaper_smoothing = get_shaper_smoothing(&sh, 5000., o.scv);
        if let Some(ms) = o.max_smoothing
            && py::truthy(ms)
            && shaper_smoothing > ms
            && let Some(b) = best
        {
            let mut points = vec![results[b]];
            points.extend(results);
            return Ok(fit(points));
        }
        let max_accel = find_shaper_max_accel(&sh, o.scv);
        for (freq_bins, psd) in &masked {
            // Exact damping ratio of the printer is unknown, pessimizing
            // remaining vibrations over possible damping values
            for &dr in &test_damping_ratios {
                let (vibrations, _) = estimate_remaining_vibrations(&sh, dr, freq_bins, psd);
                if vibrations > shaper_vibrations {
                    shaper_vibrations = vibrations;
                }
            }
        }
        // The score trying to minimize vibrations, but also accounting
        // the growth of smoothing. The formula itself does not have any
        // special meaning, it simply shows good results on real user data
        let shaper_score = shaper_smoothing * (pow(shaper_vibrations, 1.5) + shaper_vibrations * 0.2 + 0.01);
        results.push(FitPoint {
            freq: test_freq,
            vibrs: shaper_vibrations,
            smoothing: shaper_smoothing,
            score: shaper_score,
            max_accel,
        });
        let last = results.len() - 1;
        if best.is_none_or(|b| results[b].vibrs > results[last].vibrs) {
            // The current frequency is better for the shaper.
            best = Some(last);
        }
    }
    // Try to find an 'optimal' shapper configuration: the one that is not
    // much worse than the 'best' one, but gives much less smoothing
    let best = results[best.expect("at least one test frequency")];
    let mut selected = best;
    for res in results.iter().rev() {
        if res.vibrs < best.vibrs * 1.1 + 0.0005
            && (res.score < selected.score || o.max_vibrations.is_some_and(|mv| best.vibrs > mv))
        {
            selected = *res;
        }
    }
    let mut points = vec![selected];
    points.extend(results);
    Ok(fit(points))
}

impl Fit {
    /// A point's values on freq_bins: the maximum over the data sets and
    /// damping ratios, interpolated, as fit_shaper computes them
    pub fn vals(&self, calibration_data: &CalibrationData, p: &FitPoint) -> Vec<f64> {
        let sh = shaper::init_shaper(self.name, p.freq, self.damping_ratio).ok().flatten().expect("shaper fitted before");
        let mut shaper_vals = vec![0f64; self.freq_bins.len()];
        for d in calibration_data.get_datasets() {
            let keep: Vec<usize> = (0..d.freq_bins.len()).filter(|&i| d.freq_bins[i] <= self.max_freq).collect();
            let freq_bins: Vec<f64> = keep.iter().map(|&i| d.freq_bins[i]).collect();
            let psd: Vec<f64> = keep.iter().map(|&i| d.psd_sum[i]).collect();
            let mut vals = vec![0f64; freq_bins.len()];
            for &dr in &self.test_damping_ratios {
                let (_, v) = estimate_remaining_vibrations(&sh, dr, &freq_bins, &psd);
                for (a, b) in vals.iter_mut().zip(v) {
                    *a = npy::maximum(*a, b);
                }
            }
            for (a, b) in shaper_vals.iter_mut().zip(npy::interp(&self.freq_bins, &freq_bins, &vals)) {
                *a = npy::maximum(*a, b);
            }
        }
        shaper_vals
    }

    /// The CalibrationResult of a point
    pub fn result(&self, calibration_data: &CalibrationData, p: &FitPoint) -> CalibrationResult {
        CalibrationResult {
            name: self.name,
            freq: p.freq,
            freq_bins: self.freq_bins.clone(),
            vals: self.vals(calibration_data, p),
            vibrs: p.vibrs,
            smoothing: p.smoothing,
            score: p.score,
            max_accel: p.max_accel,
        }
    }
}

/// How find_best_shaper runs fit_shaper (resonance_tester's background
/// process, or directly) and where its logger's lines go
/// (gcmd.respond_info)
pub trait Exec {
    fn fit(&mut self, name: &str) -> Result<Fit, String>;
    fn log(&mut self, msg: &str);
}

/// ShaperCalibrate.find_best_shaper(calibration_data, shapers=None, ...)
/// with the fits' options in `ex`. Returns the best result and every
/// shaper's.
pub fn find_best_shaper(
    calibration_data: &CalibrationData,
    shapers: Option<&[&str]>,
    max_vibrations: Option<f64>,
    ex: &mut dyn Exec,
) -> Result<(CalibrationResult, Vec<CalibrationResult>), String> {
    let mut best_shaper: Option<FitPoint> = None;
    let mut best_name = "";
    let mut all: Vec<(Fit, FitPoint)> = Vec::new();
    let names: Vec<&str> = shapers.filter(|s| !s.is_empty()).map(|s| s.to_vec()).unwrap_or_else(|| AUTOTUNE_SHAPERS.to_vec());
    for shaper_name in names {
        let Some(cfg) = shaper::get_shaper_cfg(shaper_name) else {
            ex.log(&format!("Unknown shaper {shaper_name}"));
            continue;
        };
        if let Err(e) = shaper::init_shaper(shaper_name, cfg.min_freq, shaper::DEFAULT_DAMPING_RATIO) {
            ex.log(&format!("Cannot initialize shaper {shaper_name}: {e}"));
            continue;
        }
        let f = ex.fit(shaper_name)?;
        let mut shaper = f.points[0];
        let results = &f.points[1..];
        let take = match best_shaper {
            None => true,
            Some(b) => {
                shaper.score * 1.2 < b.score
                    || (shaper.score * 1.05 < b.score && shaper.smoothing * 1.1 < b.smoothing)
                    || (max_vibrations.is_some_and(|mv| b.vibrs > mv) && shaper.vibrs < b.vibrs)
            }
        };
        if take {
            // Either the shaper significantly improves the score (by 20%),
            // or it improves the score and smoothing (by 5% and 10% resp.),
            // or the previous shaper was giving more remaining vibrations
            // and the current one improves them.
            best_shaper = Some(shaper);
            best_name = f.name;
        }
        for s in results.iter().rev() {
            let b = best_shaper.unwrap();
            if s.vibrs < b.vibrs && s.smoothing < b.smoothing {
                best_shaper = Some(*s);
                best_name = f.name;
                shaper = *s;
            }
        }
        ex.log(&format!(
            "Fitted shaper '{}' frequency = {} Hz (vibrations = {}%, smoothing ~= {})",
            f.name,
            py::fmt_f(shaper.freq, 1),
            py::fmt_f(shaper.vibrs * 100., 1),
            py::fmt_f(shaper.smoothing, 3)
        ));
        ex.log(&format!(
            "To avoid too much smoothing with '{}', suggested max_accel <= {} mm/sec^2",
            f.name,
            py::fmt_f((shaper.max_accel / 100.).round_ties_even() * 100., 0)
        ));
        all.push((f, shaper));
    }
    let Some(mut best) = best_shaper else {
        return Err("AttributeError: 'NoneType' object has no attribute 'name'".into());
    };
    if best_name == "zv" {
        for (f, p) in &all {
            if f.name != "zv" && p.vibrs * 1.1 < best.vibrs {
                best = *p;
                best_name = f.name;
                break;
            }
        }
    }
    // the results with their values (the best is one of all_shapers' or
    // of the fits' points: the same values either way)
    let fit_of = |name: &str| all.iter().find(|(f, _)| f.name == name).map(|(f, _)| f).unwrap();
    let best_res = fit_of(best_name).result(calibration_data, &best);
    let all_res = all.iter().map(|(f, p)| f.result(calibration_data, p)).collect();
    Ok((best_res, all_res))
}

/// ShaperCalibrate.save_params(configfile, axis, ...): the
/// configfile.set calls, (section, option, value)
pub fn save_params(axis: &str, shaper_name: &str, shaper_freq: f64) -> Vec<(String, String, String)> {
    if axis == "xy" {
        let mut v = save_params("x", shaper_name, shaper_freq);
        v.extend(save_params("y", shaper_name, shaper_freq));
        return v;
    }
    vec![
        ("input_shaper".into(), format!("shaper_type_{axis}"), shaper_name.to_string()),
        ("input_shaper".into(), format!("shaper_freq_{axis}"), py::fmt_f(shaper_freq, 1)),
    ]
}

// ShaperCalibrate._escape_for_csv
fn escape_for_csv(name: &str) -> String {
    let name = name.replace('"', "\"\"");
    if name.contains(',') {
        return format!("\"{name}\"");
    }
    name
}

/// The text ShaperCalibrate.save_calibration_data(output, ...) writes.
/// Err: the exception (an IndexError past a shaper's values).
pub fn calibration_csv(calibration_data: &CalibrationData, shapers: Option<&[CalibrationResult]>, max_freq: Option<f64>)
    -> Result<String, String> {
    use std::fmt::Write;
    let shapers = shapers.filter(|s| !s.is_empty());
    let datasets = calibration_data.get_datasets();
    let max_freq = max_freq.filter(|&f| py::truthy(f)).unwrap_or(MAX_FREQ);
    let (freq_bins, psd_data): (Vec<f64>, Vec<Vec<f64>>) = if datasets.len() > 1 {
        let freq_bins = match shapers {
            Some(s) => s[0].freq_bins.clone(),
            None => {
                let mut min_freq = max_freq;
                for data in &datasets {
                    min_freq = py::min2(min_freq, npy::min(&data.freq_bins));
                }
                npy::arange(min_freq, max_freq, 0.2)
            }
        };
        let psd = datasets.iter().map(|d| npy::interp(&freq_bins, &d.freq_bins, &d.psd_sum)).collect();
        (freq_bins, psd)
    } else {
        let c = calibration_data;
        (c.freq_bins.clone(), vec![c.psd_x.clone(), c.psd_y.clone(), c.psd_z.clone(), c.psd_sum.clone()])
    };
    let mut out = String::from("freq,");
    if datasets.len() > 1 {
        let names: Vec<String> = datasets.iter().map(|d| escape_for_csv(d.name.as_deref().unwrap_or("None"))).collect();
        out.push_str(&names.join(","));
    } else {
        out.push_str("psd_x,psd_y,psd_z,psd_xyz");
    }
    if let Some(shapers) = shapers {
        out.push_str(",shapers:");
        for s in shapers {
            let _ = write!(out, ",{}({})", s.name, py::fmt_f(s.freq, 1));
        }
    }
    out.push('\n');
    for (i, &f) in freq_bins.iter().enumerate() {
        if f >= max_freq {
            break;
        }
        out.push_str(&py::fmt_f(f, 1));
        for psd in &psd_data {
            out.push(',');
            out.push_str(&py::fmt_e(psd[i], 3));
        }
        if let Some(shapers) = shapers {
            out.push(',');
            for s in shapers {
                let v = s.vals.get(i).ok_or("IndexError: index out of bounds")?;
                out.push(',');
                out.push_str(&py::fmt_f(*v, 3));
            }
        }
        out.push('\n');
    }
    Ok(out)
}

// ---- kiln-host --shaper-calibrate: the offline oracle's dump ----

fn floats(v: &[f64]) -> String {
    v.iter().map(|x| py::repr(*x)).collect::<Vec<_>>().join(" ")
}

/// Raw accelerometer CSV ("#..." lines skipped, float() per value)
pub fn read_raw_csv(path: &str) -> Result<Vec<[f64; 4]>, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
    let mut rows = Vec::new();
    for line in text.lines() {
        if line.starts_with('#') {
            continue;
        }
        let mut r = [0f64; 4];
        let vals: Vec<&str> = line.split(',').collect();
        if vals.len() != 4 {
            return Err(format!("{path}: not 4 values: {line}"));
        }
        for (k, v) in vals.iter().enumerate() {
            r[k] = py::parse_float(v).map_err(|_| format!("{path}: could not convert string to float: {v:?}"))?;
        }
        rows.push(r);
    }
    Ok(rows)
}

/// `kiln-host --shaper-calibrate DATA_DIR`: the dump of
/// tools/edge-oracle/shaper/oracle.py for DATA_DIR/cases.txt
#[cfg(feature = "test-harness")]
pub fn offline_main(data_dir: &str) -> Result<(), String> {
    use std::io::Write;
    let cases = std::fs::read_to_string(format!("{data_dir}/cases.txt")).map_err(|e| format!("cases.txt: {e}"))?;
    let stdout = std::io::stdout();
    let mut out = std::io::BufWriter::new(stdout.lock());
    let mut w = |s: &str| {
        let _ = out.write_all(s.as_bytes());
        let _ = out.write_all(b"\n");
    };
    w("# kiln-host");
    for line in cases.lines() {
        if line.starts_with('#') || line.trim().is_empty() {
            continue;
        }
        let f: Vec<&str> = line.split_whitespace().collect();
        let [name, files, axis, ms, scv, max_freq] = f[..] else {
            return Err(format!("cases.txt: bad line {line:?}"));
        };
        let max_smoothing = if ms == "-" { None } else { Some(py::parse_float(ms).map_err(|_| ms.to_string())?) };
        let scv = py::parse_float(scv).map_err(|_| scv.to_string())?;
        let max_freq = py::parse_float(max_freq).map_err(|_| max_freq.to_string())?;
        w(&format!(
            "case {name} axis={axis} max_smoothing={} scv={} max_freq={}",
            max_smoothing.map(py::repr).unwrap_or("None".into()),
            py::repr(scv),
            py::repr(max_freq)
        ));
        offline_case(&mut w, data_dir, &files.split('+').collect::<Vec<_>>(), axis, max_smoothing, scv, max_freq)?;
    }
    Ok(())
}

#[cfg(feature = "test-harness")]
fn offline_case(w: &mut dyn FnMut(&str), data_dir: &str, files: &[&str], axis: &str, max_smoothing: Option<f64>, scv: f64, max_freq: f64)
    -> Result<(), String> {
    let mut calibration_data: Option<CalibrationData> = None;
    for fname in files {
        let data = read_raw_csv(&format!("{data_dir}/{fname}.csv"))?;
        let (n, t, fs, m) = calc_params(&data)?;
        w(&format!("data {fname} rows={n} T={} fs={} M={m}", py::repr(t), py::repr(fs)));
        let Some(c) = calc_freq_response(Some(fname.to_string()), &data)? else {
            w("error Internal error processing accelerometer data");
            return Ok(());
        };
        w(&format!("freqs {}", floats(&c.freq_bins)));
        for k in ["x", "y", "z"] {
            w(&format!("~psd_{k} {}", floats(c.get_psd(k))));
        }
        w(&format!("~psd_sum {}", floats(&c.psd_sum)));
        let (vx, vy, vz) = (psd_mean(&c.psd_x), psd_mean(&c.psd_y), psd_mean(&c.psd_z));
        w(&format!("~noise_mean {} {} {}", py::repr(vx), py::repr(vy), py::repr(vz)));
        w(&format!("noise {}", noise_line(axis, vx, vy, vz)));
        match &mut calibration_data {
            None => calibration_data = Some(c),
            Some(cd) => cd.add_data(c),
        }
    }
    let mut cd = calibration_data.expect("one file at least");
    for line in calibration_csv(&cd, None, Some(max_freq))?.lines() {
        w(&format!("resonances_csv {line}"));
    }
    cd.normalize_to_frequencies();
    for (i, d) in cd.get_datasets().iter().enumerate() {
        w(&format!("~norm {i} psd_sum {}", floats(&d.psd_sum)));
        for k in ["x", "y", "z"] {
            w(&format!("~norm {i} psd_{k} {}", floats(d.get_psd(k))));
        }
    }
    let opts = FitOpts { scv, max_smoothing, max_freq: Some(max_freq), ..Default::default() };
    // fit_shaper's lines come before find_best_shaper's log lines of the
    // same shaper, as in the oracle
    struct Offline<'a> {
        cd: &'a CalibrationData,
        opts: &'a FitOpts,
        lines: Vec<String>,
    }
    impl Exec for Offline<'_> {
        fn fit(&mut self, name: &str) -> Result<Fit, String> {
            let f = fit_shaper(name, self.cd, self.opts)?;
            self.lines.push(format!("fit {} results={}", f.name, f.points.len()));
            for p in &f.points {
                self.lines.push(format!("r {} freq={}", f.name, py::repr(p.freq)));
                self.lines.push(format!("=r {} {}", py::repr(p.smoothing), py::repr(p.max_accel)));
                self.lines.push(format!("~r {} {}", py::repr(p.vibrs), py::repr(p.score)));
            }
            Ok(f)
        }
        fn log(&mut self, msg: &str) {
            self.lines.push(format!("log {msg}"));
        }
    }
    let mut ex = Offline { cd: &cd, opts: &opts, lines: Vec::new() };
    let (best, all) = find_best_shaper(&cd, None, None, &mut ex)?;
    for l in &ex.lines {
        w(l);
    }
    for s in &all {
        w(&format!("shaper {} freq={}", s.name, py::repr(s.freq)));
        w(&format!("=shaper {} {}", py::repr(s.smoothing), py::repr(s.max_accel)));
        w(&format!("~shaper {} {}", py::repr(s.vibrs), py::repr(s.score)));
        w(&format!("~vals {}", floats(&s.vals)));
    }
    w(&format!("freq_bins {}", floats(&all[0].freq_bins)));
    w(&format!("best {} {}", best.name, py::repr(best.freq)));
    w(&format!("recommended {}", recommended_line(axis, &best)));
    for line in calibration_csv(&cd, Some(&all), Some(max_freq))?.lines() {
        w(&format!("calibration_csv {line}"));
    }
    Ok(())
}

/// cmd_MEASURE_AXES_NOISE's line
pub fn noise_line(chip_axis: &str, vx: f64, vy: f64, vz: f64) -> String {
    format!(
        "Axes noise for {chip_axis}-axis accelerometer: {} (x), {} (y), {} (z)",
        py::fmt_f(vx, 6),
        py::fmt_f(vy, 6),
        py::fmt_f(vz, 6)
    )
}

/// cmd_SHAPER_CALIBRATE's "Recommended ..." line
pub fn recommended_line(axis_name: &str, best: &CalibrationResult) -> String {
    format!(
        "Recommended shaper_type_{axis_name} = {}, shaper_freq_{axis_name} = {} Hz",
        best.name,
        py::fmt_f(best.freq, 1)
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    // np.arange(21.0, 150.0, 0.2), np.arange(0.0, 202.5, 0.2): lengths
    // and the elements printed by numpy 2.5.5
    #[test]
    fn arange_as_numpy() {
        let a = npy::arange(21.0, 150.0, 0.2);
        assert_eq!(a.len(), 645);
        assert_eq!(py::repr(a[1]), "21.2");
        assert_eq!(py::repr(a[644]), "149.79999999999956");
        let b = npy::arange(0.0, 202.5, 0.2);
        assert_eq!(b.len(), 1013);
        assert_eq!(py::repr(b[3]), "0.6000000000000001");
        assert_eq!(py::repr(b[1012]), "202.4");
    }

    // numpy's pairwise order (numpy 2.5.5 prints 1.0000000000000188e+16)
    #[test]
    fn pairwise_sum_order() {
        let mut v = vec![1.0; 200];
        v[0] = 1e16;
        // plain: 1e16 + 1 + 1 ... stays 1e16; pairwise adds the ones apart
        assert_eq!(npy::pairwise_sum(&v), 1.0000000000000188e16);
        assert_eq!(v.iter().fold(0., |s, x| s + x), 1e16);
    }

    #[test]
    fn interp_ends_and_inside() {
        let r = npy::interp(&[-1., 0., 0.5, 1., 2.5, 3.], &[0., 1., 2.], &[1., 3., 7.]);
        assert_eq!(r, vec![1., 1., 2., 3., 7., 7.]);
    }

    #[test]
    fn fmt_bits() {
        assert_eq!(int_bit_length(799.0625).unwrap(), 10);
        assert_eq!(int_bit_length(-0.5).unwrap(), 0);
        assert!(int_bit_length(f64::INFINITY).is_err());
    }
}
