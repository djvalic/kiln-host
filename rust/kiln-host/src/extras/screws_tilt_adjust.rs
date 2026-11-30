//! extras/screws_tilt_adjust.py: SCREWS_TILT_CALCULATE (Kiln renames it
//! `_SCREWS_TILT_CALCULATE_BASE` under its Jinja macro) through the
//! probe's ProbePointsHelper, the result texts and the status.

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::probe as sprobe;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::py;

use super::probe::ProbeResult;
use crate::gcode::{cerr, CResult};
use crate::load;
use crate::printer::Host;
use crate::pyval::PyVal;

/// `class ScrewsTiltAdjust`
pub struct ScrewsTiltAdjust {
    pub screws: Vec<(Vec<f64>, String)>,
    pub thread: i64,
    pub probe_helper: sprobe::ProbePoints,
    /// results: screwN -> (z, sign, adjust, is_base), in insertion order
    pub results: Vec<(String, f64, &'static str, String, bool)>,
    pub max_diff: Option<f64>,
    pub max_diff_error: bool,
    pub direction: Option<String>,
}

// screws_tilt_adjust.ScrewsTiltAdjust.__init__
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = (p.registry.shape("screws_tilt_adjust").load_config.unwrap())(p, config)?;
    let s = c.downcast_ref::<sprobe::ScrewsTiltAdjust>().expect("screws_tilt_adjust shape");
    load::ported(p, &["SCREWS_TILT_CALCULATE"])?;
    load::build(p).borrow_mut().x.pkg_m2.screws = Some(ScrewsTiltAdjust {
        screws: s.screws.clone(),
        thread: s.thread,
        probe_helper: s.probe_helper.clone(),
        results: Vec::new(),
        max_diff: None,
        max_diff_error: false,
        direction: None,
    });
    Ok(c)
}

/// Python `"%02d" % x` for an int-valued float or int
fn fmt_02d(x: f64) -> Result<String, kiln_motion::CommandError> {
    let s = py::fmt_d_float(x).map_err(crate::gcode::internal)?;
    Ok(if s.len() < 2 { format!("0{s}") } else { s })
}

impl ScrewsTiltAdjust {
    // ScrewsTiltAdjust.probe_finalize
    pub fn probe_finalize(&mut self, positions: &[ProbeResult], out: &mut Vec<String>) -> CResult {
        let st = self;
        st.results.clear();
        st.max_diff_error = false;
        // Factors used for CW-M3, CCW-M3, CW-M4, CCW-M4, CW-M5, CCW-M5, CW-M6
        // and CCW-M6
        let threads_factor = |t: i64| match t {
            0 | 1 => 0.5,
            2 | 3 => 0.7,
            4 | 5 => 0.8,
            6 | 7 => 1.0,
            _ => 0.5,
        };
        let thread = st.thread;
        let is_clockwise_thread = (thread & 1) == 0;
        let mut screw_diff = Vec::new();
        // Process the read Z values
        let (i_base, z_base) = match st.direction.as_deref() {
            Some(d) => {
                // Lowest or highest screw is the base position used for comparison
                let use_max = (is_clockwise_thread && d == "CW") || (!is_clockwise_thread && d == "CCW");
                // min()/max() with key: the first of equal items
                let mut best = (0, positions[0].bed_z);
                for (i, p) in positions.iter().enumerate().skip(1) {
                    if (use_max && p.bed_z > best.1) || (!use_max && p.bed_z < best.1) {
                        best = (i, p.bed_z);
                    }
                }
                best
            }
            // First screw is the base position used for comparison
            None => (0, positions[0].bed_z),
        };
        let screws = st.screws.clone();
        // Provide the user some information on how to read the results
        out.push("01:20 means 1 full turn and 20 minutes, CW=clockwise, CCW=counter-clockwise".into());
        let mut results = Vec::new();
        for (i, (coord, name)) in screws.iter().enumerate() {
            let z = positions[i].bed_z;
            if i == i_base {
                // Show the results
                out.push(
                    format!(
                        "{} : x={}, y={}, z={}",
                        format!("{name} (base)"),
                        py::fmt_f(coord[0], 1),
                        py::fmt_f(coord[1], 1),
                        py::fmt_f(z, 5)
                    ),
                );
                let sign = if is_clockwise_thread { "CW" } else { "CCW" };
                results.push((format!("screw{}", i + 1), z, sign, "00:00".to_string(), true));
            } else {
                // Calculate how knob must be adjusted for other positions
                let diff = z_base - z;
                screw_diff.push(diff.abs());
                let adjust = if diff.abs() < 0.001 { 0. } else { diff / threads_factor(thread) };
                let sign = if is_clockwise_thread {
                    if adjust >= 0. { "CW" } else { "CCW" }
                } else if adjust >= 0. {
                    "CCW"
                } else {
                    "CW"
                };
                let adjust = adjust.abs();
                let full_turns = adjust.trunc();
                let decimal_part = adjust - full_turns;
                let minutes = py::round_ndigits(decimal_part * 60., 0);
                let adj = format!("{}:{}", fmt_02d(full_turns)?, fmt_02d(minutes)?);
                // Show the results
                out.push(
                    format!(
                        "{name} : x={}, y={}, z={} : adjust {sign} {adj}",
                        py::fmt_f(coord[0], 1),
                        py::fmt_f(coord[1], 1),
                        py::fmt_f(z, 5)
                    ),
                );
                results.push((format!("screw{}", i + 1), z, sign, adj, false));
            }
        }
        st.results = results;
        if let Some(m) = st.max_diff
            && py::truthy(m)
            && screw_diff.iter().any(|&d| d > m)
        {
            st.max_diff_error = true;
            return Err(cerr(format!("bed level exceeds configured limits ({}mm)! Adjust screws and restart print.", py::repr(m))));
        }
        Ok(())
    }

}

impl Host {
    fn screws(&mut self) -> &mut ScrewsTiltAdjust {
        self.pkg_m2.screws.as_mut().expect("screws_tilt_adjust")
    }

    /// SCREWS_TILT_CALCULATE
    // ScrewsTiltAdjust.cmd_SCREWS_TILT_CALCULATE
    pub fn cmd_screws_tilt_calculate(&mut self, gcmd: &GCodeCommand) -> CResult {
        let max_diff = gcmd.get_float("MAX_DEVIATION", Some(None), Check::NONE)?;
        self.screws().max_diff = max_diff;
        // Option to force all turns to be in the given direction (CW or CCW)
        let direction = gcmd.get_command_parameters().get("DIRECTION").map(|d| d.to_uppercase());
        if let Some(d) = &direction
            && d != "CW"
            && d != "CCW"
        {
            return Err(cerr(format!("Error on '{}': DIRECTION must be either CW or CCW", gcmd.commandline)));
        }
        self.screws().direction = direction;
        let helper = self.screws().probe_helper.clone();
        self.probe_points_start(&helper, false, gcmd, |h, positions| h.screws_probe_finalize(&positions))
    }

    // ScrewsTiltAdjust.probe_finalize (its respond_info texts in order)
    fn screws_probe_finalize(&mut self, positions: &[ProbeResult]) -> CResult {
        let mut out = Vec::new();
        let r = self.screws().probe_finalize(positions, &mut out);
        for m in out {
            self.respond_info(&m, true);
        }
        r
    }

    // ScrewsTiltAdjust.get_status
    pub fn screws_status(&mut self) -> PyVal {
        let st = self.screws();
        let results = st
            .results
            .iter()
            .map(|(k, z, sign, adjust, is_base)| {
                (
                    PyVal::str(k),
                    PyVal::dict(vec![
                        ("z", PyVal::Float(*z)),
                        ("sign", PyVal::str(sign)),
                        ("adjust", PyVal::str(adjust)),
                        ("is_base", PyVal::Bool(*is_base)),
                    ]),
                )
            })
            .collect();
        PyVal::dict(vec![
            ("error", PyVal::Bool(st.max_diff_error)),
            ("max_deviation", st.max_diff.map(PyVal::Float).unwrap_or(PyVal::None)),
            ("results", PyVal::Dict(results)),
        ])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// tools/edge-oracle/mesh/screws.json (make_screws.py: the pinned
    /// screws_tilt_adjust.py's probe_finalize)
    #[test]
    fn finalize_cases() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../../data/mesh/screws.json");
        let cases: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
        let f = |v: &serde_json::Value| f64::from_bits(u64::from_str_radix(v.as_str().unwrap(), 16).unwrap());
        let hx = |x: f64| format!("{:016x}", x.to_bits());
        let screws = vec![
            (vec![12.5, 12.5], "front left".to_string()),
            (vec![202.0, 12.5], "front right".to_string()),
            (vec![202.0, 202.0], "back right".to_string()),
            (vec![12.5, 202.0], "back left".to_string()),
        ];
        let mut n = 0;
        for c in cases.as_array().unwrap() {
            let mut st = ScrewsTiltAdjust {
                screws: screws.clone(),
                thread: c["thread"].as_i64().unwrap(),
                probe_helper: sprobe::ProbePoints { name: "screws_tilt_adjust".into(), probe_points: Vec::new(), default_horizontal_move_z: 5., speed: 50. },
                results: Vec::new(),
                max_diff: if c["max_diff"].is_null() { None } else { Some(f(&c["max_diff"])) },
                max_diff_error: false,
                direction: c["direction"].as_str().map(str::to_string),
            };
            let positions: Vec<ProbeResult> =
                c["z"].as_array().unwrap().iter().map(|z| super::super::probe::create_probe_result(&[0., 0., f(z)], (0., 0., 0.))).collect();
            let mut out = Vec::new();
            let r = st.probe_finalize(&positions, &mut out);
            let want: Vec<String> = serde_json::from_value(c["out"].clone()).unwrap();
            assert_eq!(out, want, "case {n}");
            assert_eq!(r.err().map(|e| e.0), c["error"].as_str().map(str::to_string), "case {n}");
            assert_eq!(st.max_diff_error, c["max_diff_error"].as_bool().unwrap(), "case {n}");
            let res: Vec<serde_json::Value> = st
                .results
                .iter()
                .map(|(k, z, s, a, b)| serde_json::json!([k, hx(*z), s, a, b]))
                .collect();
            assert_eq!(serde_json::Value::Array(res), c["results"], "case {n}");
            n += 1;
        }
        assert_eq!(n, 78);
    }
}
