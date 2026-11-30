//! ClockSync / SecondarySync against klippy's clocksync.py on the recorded
//! get_clock samples of the bench reference session (tests/data, made by
//! tests/clocksync_ref.py): every set_clock_est, clock_est and (secondary)
//! clock_adj must have the same float bits as Python's. The samples cover
//! 10 minutes per board, 32-bit clock wraps, and the FIRMWARE_RESTART and
//! RESTART of that session (a board clock starting again from zero:
//! outliers ignored, then the prediction variance reset).

use std::sync::Arc;

use kiln_serial::clocksync::ClockSync;

fn bits(x: f64) -> String {
    format!("{:016x}", x.to_bits())
}

fn samples(board: &str) -> Vec<(f64, u64, f64)> {
    let p = format!("{}/tests/data/{board}.samples.txt", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(p)
        .unwrap()
        .lines()
        .map(|l| {
            let v: Vec<&str> = l.split_whitespace().collect();
            (v[0].parse().unwrap(), v[1].parse().unwrap(), v[2].parse().unwrap())
        })
        .collect()
}

fn expect(board: &str) -> Vec<String> {
    let p = format!("{}/tests/data/{board}.expect.txt", env!("CARGO_MANIFEST_DIR"));
    std::fs::read_to_string(p).unwrap().lines().map(str::to_string).collect()
}

/// Replays what clocksync_ref.py does with Python's ClockSync.
fn run(cs: &Arc<ClockSync>, board: &str) -> (usize, usize) {
    let smp = samples(board);
    let exp = expect(board);
    assert_eq!(smp.len(), exp.len() + 1);
    let (a, c, _) = smp[0];
    cs.state.lock().unwrap().start(50000000., c, a);
    if cs.is_secondary() {
        cs.secondary.lock().unwrap().clock_adj = (0., 50000000.);
    }
    let mut ignored = 0;
    for (i, ((a, c, r), want)) in smp[1..].iter().zip(&exp).enumerate() {
        let mut st = cs.state.lock().unwrap();
        if i < 8 {
            st.last_prediction_time = -9999.;
        }
        let est = st.handle_clock(*c as u32, *a, *r);
        let mut line = match est {
            None => {
                ignored += 1;
                "none".to_string()
            }
            Some(e) => format!("est {} {} {}", bits(e.freq), bits(e.conv_time), e.conv_clock),
        };
        let (x, y, z) = st.clock_est;
        line += &format!(" clock_est {} {} {}", bits(x), bits(y), bits(z));
        drop(st);
        if cs.is_secondary() {
            let (o, f) = cs.calibrate_clock(0., a + 0.5);
            line += &format!(" adj {} {}", bits(o), bits(f));
        }
        assert_eq!(&line, want, "{board} sample {} (sent {a})", i + 1);
    }
    (exp.len(), ignored)
}

#[test]
fn clocksync_matches_python_bit_for_bit() {
    let main = ClockSync::new();
    let (n, ign) = run(&main, "mcu");
    assert!(n > 600 && ign > 0, "{n} samples, {ign} ignored");
    // the 50 MHz board clock as the laptop's NTP-slewed CLOCK_MONOTONIC
    let f = main.state.lock().unwrap().clock_est.2;
    assert!((f - 50000000.).abs() < 50000000. * 100e-6, "freq {f}");
    for b in ["eboard", "ifs"] {
        let cs = ClockSync::new_secondary(main.clone());
        let (n, _) = run(&cs, b);
        assert!(n > 600);
    }
}

#[test]
fn clock32_to_clock64_and_conversions() {
    let cs = ClockSync::new();
    {
        let mut st = cs.state.lock().unwrap();
        st.start(50000000., (1u64 << 32) + 100, 10.);
    }
    // clocksync.py clock32_to_clock64: nearest 64-bit clock, both ways
    assert_eq!(cs.clock32_to_clock64(200), (1u64 << 32) + 200);
    assert_eq!(cs.clock32_to_clock64(0xffffff00), 0xffffff00);
    // primary: print_time_to_clock = int(print_time * mcu_freq)
    assert_eq!(cs.print_time_to_clock(1.5), 75000000);
    assert_eq!(cs.clock_to_print_time(75000000.), 1.5);
    assert_eq!(cs.calibrate_clock(3., 4.), (0., 50000000.));
    // get_clock from clock_est (sample_time, clock, freq)
    cs.state.lock().unwrap().clock_est = (10., 1000., 50000000.);
    assert_eq!(cs.get_clock(11.), 50001000);
    assert_eq!(cs.estimate_clock_systime(50001000), 11.);
    assert_eq!(cs.stats(), "freq=50000000");
}

#[test]
fn is_active_after_five_unanswered_queries() {
    // clocksync.py is_active: queries_pending <= 4 (mcu.py check_timeout
    // reports "Lost communication" once it is false)
    let cs = ClockSync::new();
    let mut st = cs.state.lock().unwrap();
    for n in 0..=4 {
        st.queries_pending = n;
        assert!(st.is_active());
    }
    st.queries_pending = 5;
    assert!(!st.is_active());
    st.handle_clock(0, 0., 0.); // any clock answer resets it
    assert!(st.is_active());
}
