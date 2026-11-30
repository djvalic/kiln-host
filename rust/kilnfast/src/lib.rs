use pyo3::prelude::*;

/// Sum of sqrt(i) for i < n: a CPU-bound loop to compare with Python.
#[pyfunction]
fn sqrt_sum(n: u32) -> f64 {
    (0..n).map(|i| (i as f64).sqrt()).sum()
}

#[pymodule]
fn kilnfast(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(sqrt_sum, m)?)
}
