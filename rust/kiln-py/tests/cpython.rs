//! kiln-py against CPython's own output (tests/gen_py.py writes the
//! vectors): repr(float) of exact decimal ties, edge values, random
//! doubles and powers of ten; repr(str) at every boundary of the
//! str.isprintable() table.

use std::path::Path;

fn data(name: &str) -> String {
    let p = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data").join(name);
    std::fs::read_to_string(&p).unwrap_or_else(|e| panic!("{}: {e}", p.display()))
}

#[test]
fn float_repr_equals_cpython() {
    let (mut n, mut ties, mut bad) = (0, 0, Vec::new());
    let text = data("repr.txt");
    let nties: usize = text
        .lines()
        .next()
        .and_then(|l| l.split(':').nth(1))
        .and_then(|l| l.split_whitespace().next())
        .and_then(|w| w.parse().ok())
        .expect("tie count in the header");
    for l in text.lines().filter(|l| !l.starts_with('#')) {
        let (b, want) = l.split_once(' ').unwrap();
        let x = f64::from_bits(u64::from_str_radix(b, 16).unwrap());
        let got = kiln_py::repr(x);
        if got != want {
            bad.push(format!("{b}: {got} (CPython {want})"));
        }
        if n < nties {
            ties += 1;
        }
        n += 1;
    }
    assert!(n > 5000 && ties >= 50, "{n} vectors, {ties} ties");
    assert!(bad.is_empty(), "{} of {n} differ, e.g. {:?}", bad.len(), &bad[..bad.len().min(5)]);
}

#[test]
fn str_repr_equals_cpython() {
    let (mut n, mut bad) = (0, Vec::new());
    for l in data("repr_str.txt").lines().filter(|l| !l.starts_with('#')) {
        let (h, want) = l.split_once(' ').unwrap();
        let bytes: Vec<u8> = if h == "-" {
            vec![]
        } else {
            (0..h.len()).step_by(2).map(|i| u8::from_str_radix(&h[i..i + 2], 16).unwrap()).collect()
        };
        let s = String::from_utf8(bytes).unwrap();
        let got = kiln_py::repr_str(&s);
        if got != want {
            bad.push(format!("{h}: {got} (CPython {want})"));
        }
        n += 1;
    }
    assert!(n > 1000, "{n} vectors");
    assert!(bad.is_empty(), "{} of {n} differ, e.g. {:?}", bad.len(), &bad[..bad.len().min(5)]);
}
