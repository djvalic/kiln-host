//! CPython float semantics the planner depends on, so the Rust port gives
//! the same f64 bits as klippy:
//!
//! - `x**2` is libm's `pow(x, 2.0)` (CPython's float_pow calls pow(); LLVM
//!   would turn a visible `powf(x, 2.)` into `x*x`, which can differ from
//!   glibc's pow in the last bit).
//! - `sum()` of floats uses Neumaier compensated summation (Python >= 3.12,
//!   bltinmodule.c builtin_sum_impl).
//! - `min()`/`max()` keep the first of equal items (so `min(0.0, -0.0)` is
//!   `0.0`) and compare with `<` / `>` only (NaN handling as Python's).
//! - `float()` / `int()` parsing of strings, `repr()` and `"%.Nf"` text:
//!   kiln-py's (re-exported here), the one copy every crate uses.

use std::hint::black_box;

pub use kiln_py::*;

unsafe extern "C" {
    fn pow(x: f64, y: f64) -> f64;
}

/// Python `x**2` for floats: libm pow, as CPython's float_pow.
#[inline]
pub fn pow2(x: f64) -> f64 {
    // black_box keeps LLVM from folding pow(x, 2.0) into x*x
    unsafe { pow(x, black_box(2.0)) }
}

/// Python `sum(list_of_floats)` (start 0): Neumaier compensated sum, as
/// CPython >= 3.12 builtin_sum_impl.
pub fn sum(items: &[f64]) -> f64 {
    let mut f_result = 0.0f64;
    let mut c = 0.0f64;
    for &x in items {
        let t = f_result + x;
        if f_result.abs() >= x.abs() {
            c += (f_result - t) + x;
        } else {
            c += (x - t) + f_result;
        }
        f_result = t;
    }
    if c != 0.0 && c.is_finite() {
        f_result += c;
    }
    f_result
}

/// Python `min(a, b)`: b only if `b < a`.
#[inline]
pub fn min2(a: f64, b: f64) -> f64 {
    if b < a { b } else { a }
}

/// Python `max(a, b)`: b only if `b > a`.
#[inline]
pub fn max2(a: f64, b: f64) -> f64 {
    if b > a { b } else { a }
}

/// Python `min(iterable)` of floats (first minimal item).
pub fn min_of(items: &[f64]) -> f64 {
    let mut it = items.iter();
    let mut r = *it.next().expect("min() arg is an empty sequence");
    for &x in it {
        if x < r {
            r = x;
        }
    }
    r
}

/// Python `max(iterable)` of floats (first maximal item).
pub fn max_of(items: &[f64]) -> f64 {
    let mut it = items.iter();
    let mut r = *it.next().expect("max() arg is an empty sequence");
    for &x in it {
        if x > r {
            r = x;
        }
    }
    r
}

/// Python truthiness of a float (`if x:`): nonzero or NaN.
#[inline]
pub fn truthy(x: f64) -> bool {
    x != 0.0
}

/// Python float `a // b` (floatobject.c float_floor_div: fmod, then the
/// rounding fix-ups)
pub fn floordiv(a: f64, b: f64) -> f64 {
    let m = a % b;
    let mut div = (a - m) / b;
    if m != 0. && ((b < 0.) != (m < 0.)) {
        div -= 1.;
    }
    if div == 0. {
        return 0f64.copysign(a / b);
    }
    let mut fd = div.floor();
    if div - fd > 0.5 {
        fd += 1.;
    }
    fd
}

#[cfg(test)]
mod tests {
    use super::floordiv as fdiv;

    #[test]
    fn floordiv_values() {
        // CPython: 64000000 // 3.3333333333333335, 7 // 2.5, 1e6 // 0.1, -7 // 2.
        assert_eq!(fdiv(64000000., 1. / 0.3), 19199999.0);
        assert_eq!(fdiv(7., 2.5), 2.0);
        assert_eq!(fdiv(1e6, 0.1), 9999999.0);
        assert_eq!(fdiv(-7., 2.), -4.0);
    }

    use super::*;

    #[test]
    fn neumaier_sum() {
        assert_eq!(sum(&[1e100, 1.0, -1e100]), 1.0);
        assert_eq!(sum(&[0.1, 0.2, 0.3]), 0.6);
        assert_eq!(sum(&[]), 0.0);
    }

    #[test]
    fn min_max_zero_sign() {
        assert!(min2(0.0, -0.0).is_sign_positive());
        assert!(min2(-0.0, 0.0).is_sign_negative());
        assert_eq!(min_of(&[3.0, 1.0, 2.0]), 1.0);
        assert_eq!(max_of(&[3.0, 1.0, 4.0]), 4.0);
        assert!(max2(f64::NAN, 1.0).is_nan());
        assert_eq!(max2(1.0, f64::NAN), 1.0);
    }

    #[test]
    fn pow2_is_libm() {
        assert_eq!(pow2(3.0), 9.0);
        assert_eq!(pow2(-0.5), 0.25);
    }
}
