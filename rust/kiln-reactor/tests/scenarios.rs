//! The reactor oracle's scenarios (tools/edge-oracle/reactor-py) against
//! the traces klippy's reactor.py printed for them (tests/data/*.trace,
//! made by reactor_ref.py; tools/edge-oracle/reactor-py/check.sh runs
//! reactor.py itself).

use std::path::PathBuf;

fn dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
}

fn check(name: &str, force_nesting: bool) -> bool {
    let sc = dir().join("../../data/reactor-scenarios").join(format!("{name}.json"));
    let sc: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(sc).unwrap()).unwrap();
    let want = std::fs::read_to_string(dir().join("tests/data").join(format!("{name}.trace"))).unwrap();
    let got: String = kiln_reactor::scenario::run(sc, force_nesting).iter().map(|l| format!("{l}\n")).collect();
    got == want
}

const ALL: &[&str] = &[
    "s01-same-waketimes",
    "s02-reg-unreg-in-callback",
    "s03-pause-timer",
    "s04-pause-fd",
    "s05-non-nested",
    "s06-completion",
    "s07-mutex",
    "s08-async",
    "s09-no-pause",
    "s10-end-finalize",
];

#[test]
fn scenarios_equal_reactor_py() {
    for n in ALL {
        assert!(check(n, false), "{n}: trace differs from reactor.py's");
    }
}

#[test]
fn forced_nesting_breaks_non_nested() {
    assert!(!check("s05-non-nested", true));
    assert!(!check("s07-mutex", true));
}

#[test]
fn fp64_across_switches() {
    let (ok, n, _) = kiln_reactor::selftest::fp64(20_000);
    assert!(ok);
    assert!(n >= 19_000);
}

#[test]
fn guard_page() {
    let (segv, err) = kiln_reactor::selftest::guard_hit(false);
    assert!(segv && err.contains("greenlet stack overflow"), "{err}");
}
