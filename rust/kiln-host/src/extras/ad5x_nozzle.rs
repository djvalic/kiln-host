//! Kiln's klipper/extras/ad5x_nozzle.py (ported from Kiln v1.0.1-next
//! c783e3df, v1.1.0's 0521888b since stage 8 S0): SET_NOZZLE_SIZE writes nozzle.cfg (then RESTART unless
//! RESTART=0), nozzle.cfg's and local.cfg's nozzle_diameter read at start
//! and after the command (read_size: the regexes as hand matchers),
//! printer.ad5x_nozzle. The config read is kiln-config's shape.

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::kiln::{self as shape, Plain};
use kiln_config::printer::{Object, Printer};
use kiln_config::pyos;
use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_serial::log;

use crate::gcode::{cerr, CResult};
use crate::load;
use crate::printer::Host;
use crate::pyval::PyVal;

pub const SIZES: [f64; 6] = [0.2, 0.25, 0.4, 0.6, 0.8, 1.0];
const HEADER: &str = "# This printer's nozzle size (docs/print-start.md). Written by
# SET_NOZZLE_SIZE (the setup wizard's Nozzle Size step, Settings on the
# touch screen); updates never change it. local.cfg can still override it.
";

/// ad5x_nozzle.AD5XNozzle (Host.pkg_km2.nozzle)
pub struct Nozzle {
    pub file: String,
    pub local: String,
    pub saved: Option<f64>,
    pub local_size: Option<f64>,
}

#[optimize(size)]
fn is_s(c: char) -> bool {
    kiln_py::text::is_re_space(c)
}

/// The byte offsets where `^` matches with re.M: 0 and after each "\n"
#[optimize(size)]
fn line_starts(t: &str) -> impl Iterator<Item = usize> + '_ {
    std::iter::once(0).chain(t.match_indices('\n').map(|(i, _)| i + 1))
}

/// `\s*` from i: the end of the whitespace run
#[optimize(size)]
fn skip_s(t: &str, i: usize) -> usize {
    t[i..].char_indices().find(|(_, c)| !is_s(*c)).map_or(t.len(), |(j, _)| i + j)
}

/// SECTION_RE.search(text) (`^\s*\[extruder\]\s*$`, re.M): its end
#[optimize(size)]
fn section_end(t: &str) -> Option<usize> {
    for p in line_starts(t) {
        let i = skip_s(t, p);
        let Some(rest) = t[i..].strip_prefix("[extruder]") else { continue };
        let a = t.len() - rest.len();
        let b = skip_s(t, a);
        // `\s*$`: the longest whitespace prefix that ends before a "\n"
        // or at the end
        let mut end = None;
        for (j, c) in t[a..b].char_indices().map(|(j, c)| (a + j, c)).chain(std::iter::once((b, '\0'))) {
            if j == t.len() || (c == '\n' && j < b) {
                end = Some(j);
            }
        }
        if let Some(e) = end {
            return Some(e);
        }
    }
    None
}

/// re.search(r"^\s*\[", rest, re.M): its start
#[optimize(size)]
fn next_section(t: &str) -> Option<usize> {
    line_starts(t).find(|&p| t[skip_s(t, p)..].starts_with('['))
}

/// LINE_RE.search(body) (`^\s*nozzle_diameter\s*[:=]\s*([0-9.]+)`, re.M):
/// the group
#[optimize(size)]
fn line_value(t: &str) -> Option<&str> {
    for p in line_starts(t) {
        let i = skip_s(t, p);
        let Some(rest) = t[i..].strip_prefix("nozzle_diameter") else { continue };
        let j = skip_s(t, t.len() - rest.len());
        let Some(rest) = t[j..].strip_prefix([':', '=']) else { continue };
        let k = skip_s(t, t.len() - rest.len());
        let n = t[k..].find(|c: char| !(c.is_ascii_digit() || c == '.')).map_or(t.len() - k, |n| n);
        if n > 0 {
            return Some(&t[k..k + n]);
        }
    }
    None
}

/// read_size(text): nozzle_diameter in the [extruder] section, else None
#[optimize(size)]
pub fn size_in(text: &str) -> Option<f64> {
    let end = section_end(text)?;
    let rest = &text[end..];
    let body = match next_section(rest) {
        Some(n) => &rest[..n],
        None => rest,
    };
    kiln_py::parse_float(line_value(body)?).ok()
}

// ad5x_nozzle.read_size
#[optimize(size)]
pub fn read_size(path: &str) -> Option<f64> {
    let b = std::fs::read(path).ok()?;
    let text = String::from_utf8_lossy(&b).replace("\r\n", "\n").replace('\r', "\n");
    size_in(&text)
}

/// "%g" % x
#[optimize(size)]
fn g(x: f64) -> String {
    kiln_template::pyfmt::fmt_g(x, 6, false, false)
}

// ad5x_nozzle.nozzle_text
#[optimize(size)]
pub fn nozzle_text(size: f64) -> String {
    format!("{HEADER}[extruder]\nnozzle_diameter: {}\n", g(size))
}

// ad5x_nozzle.load_config (AD5XNozzle.__init__)
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = shape::ad5x_nozzle_load_config(p, config)?;
    let c = o.clone().downcast::<Plain>().map_err(|_| load::not_ported("ad5x_nozzle object"))?;
    let cdir = c.values.iter().find(|(n, _)| n == "config_dir").map(|(_, v)| v.py_str()).unwrap_or_default();
    let file = pyos::join(&cdir, "nozzle.cfg");
    let local = pyos::join(&cdir, "local.cfg");
    let n = Nozzle { saved: read_size(&file), local_size: read_size(&local), file, local };
    super::modules(p).borrow_mut().x.pkg_km2.nozzle = Some(n);
    load::ported(p, &["SET_NOZZLE_SIZE"])?;
    Ok(o)
}

// AD5XNozzle._running_size
#[optimize(size)]
fn running_size(h: &mut Host) -> Option<f64> {
    if !h.printer.has_object("configfile") {
        return None;
    }
    // the one setting, not the whole status tree (stage 14: this ran every
    // subscription round)
    let v = h.printer.configfile().borrow().setting_json("extruder", "nozzle_diameter")?;
    match &v {
        serde_json::Value::Number(n) => n.as_f64(),
        serde_json::Value::String(s) => kiln_py::parse_float(s).ok(),
        _ => None,
    }
}

// AD5XNozzle.cmd_SET_NOZZLE_SIZE
#[optimize(size)]
pub fn cmd_set_nozzle_size(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let size = gcmd.get_float("SIZE", None, Check::NONE)?.unwrap();
    let Some(size) = SIZES.iter().copied().find(|s| (s - size).abs() < 0.001) else {
        let all: Vec<String> = SIZES.iter().map(|s| g(*s)).collect();
        return Err(cerr(format!("SIZE is one of {} (mm)", all.join(", "))));
    };
    // more than one extruder: each tool's size in its own section (Kiln
    // 240fc9fc)
    if h.printer.lookup_object_opt("extruder1").is_some() {
        return Err(cerr("This printer has more than one extruder: set each one's nozzle_diameter in its own section of printer.cfg"));
    }
    // print_stats works out its durations from the time it is given while
    // printing (Kiln 0521888b: the reactor's time, not None)
    let now = h.monotonic();
    if matches!(h.print_stats_state(now).as_deref(), Some("printing" | "paused")) {
        return Err(cerr("The nozzle size can't change during a print"));
    }
    let file = h.pkg_km2.nozzle.as_ref().unwrap().file.clone();
    let tmp = format!("{file}.tmp");
    if let Err(e) = std::fs::write(&tmp, nozzle_text(size)) {
        return Err(cerr(format!("Can't write {file}: {}", kiln_serial::sys::py_oserror(&e, &tmp))));
    }
    if let Err(e) = std::fs::rename(&tmp, &file) {
        let m = match e.raw_os_error() {
            Some(n) => format!("[Errno {n}] {}: {} -> {}", kiln_serial::sys::py_strerror(n), kiln_py::repr_str(&tmp), kiln_py::repr_str(&file)),
            None => e.to_string(),
        };
        return Err(cerr(format!("Can't write {file}: {m}")));
    }
    let n = h.pkg_km2.nozzle.as_mut().unwrap();
    n.saved = Some(size);
    n.local_size = read_size(&n.local);
    let mut msg = format!("Nozzle size {} mm saved (nozzle.cfg)", g(size));
    if let Some(local) = n.local_size
        && (local - size).abs() > 0.001
    {
        msg.push_str(&format!("; local.cfg sets nozzle_diameter: {}, which wins: remove it there", g(local)));
    }
    h.respond_info(&msg, true);
    log::info(&format!("ad5x_nozzle: {msg}"));
    if gcmd.get_int("RESTART", Some(Some(1)), Check::NONE)?.unwrap() != 0 {
        h.run_script_from_command("RESTART")?;
    }
    Ok(())
}

// AD5XNozzle.get_status
#[optimize(size)]
pub fn get_status(h: &mut Host) -> Option<PyVal> {
    let size = running_size(h);
    let n = h.pkg_km2.nozzle.as_ref()?;
    Some(PyVal::dict(vec![
        ("size", size.map_or(PyVal::None, PyVal::Float)),
        ("saved", n.saved.map_or(PyVal::None, PyVal::Float)),
        ("local", PyVal::Bool(n.local_size.is_some())),
        ("sizes", PyVal::floats(&SIZES)),
    ]))
}

#[cfg(test)]
mod tests {
    use super::*;

    // ad5x_nozzle.read_size on texts against CPython's re (3.14):
    // test_ad5x_nozzle.py's parse, a commented-out line, the next section
    #[test]
    #[optimize(size)]
    fn nozzle_read_size_as_python() {
        assert_eq!(size_in("[extruder]\nnozzle_diameter: 0.6\n"), Some(0.6));
        assert_eq!(size_in("  [extruder]  \n\n  nozzle_diameter = 0.25"), Some(0.25));
        assert_eq!(size_in("[extruder]\n#nozzle_diameter: 0.6\n"), None);
        assert_eq!(size_in("[extruder]\n[x]\nnozzle_diameter: 0.6\n"), None);
        assert_eq!(size_in("[extruder] x\nnozzle_diameter: 0.6\n"), None);
        assert_eq!(size_in("[extruder]\nnozzle_diameter:\n0.8\n[y]"), Some(0.8));
        assert_eq!(size_in("[extruder]\nnozzle_diameter: 1.2.3\nnozzle_diameter: 0.4"), None);
        assert_eq!(size_in("[extruder]\n  nozzle_diameter :  .5mm"), Some(0.5));
        assert_eq!(size_in("[extruder]nozzle_diameter: 0.6"), None);
        assert_eq!(size_in("nozzle_diameter: 0.6\n"), None);
        assert_eq!(size_in("x\n[extruder]\nmax: 1\n  [stepper]\nnozzle_diameter: 0.6"), None);
        assert_eq!(nozzle_text(0.25).lines().last(), Some("nozzle_diameter: 0.25"));
        assert_eq!(nozzle_text(1.0).lines().last(), Some("nozzle_diameter: 1"));
    }
}
