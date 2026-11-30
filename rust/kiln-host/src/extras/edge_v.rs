//! The oracle's test accelerometer tools/edge-oracle/kiln/edge_v.py
//! (stage 7 V): an object with start_internal_client whose samples are
//! made up with plain arithmetic (an integer LCG, a biquad per axis), so
//! the bits are klippy's on every machine. Not for printers.

use std::rc::Rc;

use kiln_config::configfile::{ConfigWrapper, ListParser};
use kiln_config::modules::probe::OtherAccelerometer;
use kiln_config::printer::{Object, Printer};
use kiln_motion::CommandError;
use kiln_serial::log;

use super::resonance_tester::{Chip, Client};
use crate::printer::Host;

/// edge_v.EdgeV
pub struct EdgeV {
    pub full_name: String,
    pub name: String,
    rate: f64,
    count: i64,
    /// the LCG's state (mod 2**31 from the first step on)
    state: u64,
    measurements: Vec<Vec<f64>>,
    next: usize,
}

// edge_v.EdgeV.__init__
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let full_name = config.get_name().to_string();
    let name = full_name.split_whitespace().last().unwrap_or("").to_string();
    let rate = config.getfloat("rate").d(1000.).above(0.).f()?;
    let count = config.getint("samples").d(2000).minval(0).i()?;
    let seed = config.getint("seed").d(1).minval(0).i()?;
    let m = config.getlists("measurements").seps(&[",", "\n"]).parser(ListParser::Float).count(15).val()?;
    let measurements: Vec<Vec<f64>> = m
        .items()
        .unwrap_or(&[])
        .iter()
        .map(|r| r.items().unwrap_or(&[]).iter().filter_map(|v| v.as_f64()).collect())
        .collect();
    // (seed * 1103515245 + 12345) % 2**31 only needs seed % 2**31
    let state = (seed as i128).rem_euclid(1 << 31) as u64;
    super::modules(p).borrow_mut().x.pkg_v.edge =
        Some(EdgeV { full_name, name, rate, count: count as i64, state, measurements, next: 0 });
    Ok(Rc::new(OtherAccelerometer))
}

impl EdgeV {
    // EdgeV._rand
    fn rand(&mut self) -> f64 {
        self.state = (self.state * 1103515245 + 12345) % 2147483648;
        self.state as f64 / 2147483648.
    }

    // EdgeV._make(m)
    fn make(&mut self, m: &[f64]) -> Vec<[f64; 4]> {
        let mut hist = [[0f64; 4]; 3];
        let mut samples = Vec::with_capacity(self.count.max(0) as usize);
        for i in 0..self.count.max(0) {
            let mut row = [100. + i as f64 / self.rate, 0., 0., 0.];
            for k in 0..3 {
                let (noise, b0, a1, a2, base) = (m[k * 5], m[k * 5 + 1], m[k * 5 + 2], m[k * 5 + 3], m[k * 5 + 4]);
                let v = noise * (self.rand() - 0.5);
                let h = &mut hist[k];
                let y = b0 * (v - h[1]) - a1 * h[2] - a2 * h[3];
                h[1] = h[0];
                h[0] = v;
                h[3] = h[2];
                h[2] = y;
                row[k + 1] = y + v * 0.1 + base;
            }
            samples.push(row);
        }
        samples
    }
}

// EdgeV.start_internal_client (the client's __init__ asks the toolhead
// for its last move time, as AccelQueryHelper does)
pub fn start_internal_client(h: &mut Host) -> Result<Client, CommandError> {
    let e = h.pkg_v.edge.as_mut().unwrap();
    let m = e.measurements[e.next % e.measurements.len()].clone();
    e.next += 1;
    log::info(&format!("edge_v: measurement {}", e.next));
    let samples = e.make(&m);
    let print_time = h.mh.th.get_last_move_time();
    Ok(Client { chip: Chip::Edge, request_start_time: print_time, request_end_time: print_time, samples, is_finished: false, valid: false, aq: None })
}
