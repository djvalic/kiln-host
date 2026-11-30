//! The spoolman plugin's klippy module, kiln-spoolman 1.1.1 (690c6eb)
//! extras/spoolman_slots.py: a Spoolman spool per IFS slot, the loaded
//! slot's spool made Moonraker's active spool. Native in kiln-host
//! (stage 8 tier N): kiln-config's kiln_plugins loader maps the plugin's
//! module here (Registry::override_plugin) only while the plugin's file
//! has the sha256 this port follows (kiln_plugins::NATIVE_SHA256); any
//! other version is refused as not ported. Stage 8 package N1.

use kiln_config::configfile::ConfigWrapper;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_serial::log;

use crate::events;
use crate::gcode::CResult;
use kiln_motion::CommandError;
use crate::load;
use crate::printer::Host;
use crate::pyval::{self, PyVal};

/// SLOTS = (1, 2, 3, 4)
const SLOTS: [i64; 4] = [1, 2, 3, 4];
/// VARIABLE
const VARIABLE: &str = "spoolman_slots";

/// SpoolmanSlots' state (Host.pkg_n1.slots): self.spools, each None or
/// a Python int above 0 (Int, or BigInt beyond i128)
pub struct Slots {
    spools: [Option<PyVal>; 4],
}

// spoolman_slots.load_config (SpoolmanSlots.__init__): kiln-config's
// shape (lookup gcode, the traced handlers, the commands), then the
// runtime handlers in the Python's order
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("spoolman_slots").load_config.unwrap())(p, config)?;
    super::modules(p).borrow_mut().x.pkg_n1.slots = Some(Slots { spools: [None, None, None, None] });
    load::on(p, "klippy:connect", |h, _| {
        load_saved(h);
        Ok(())
    });
    load::on(p, events::IFS_LOADED, |h, args| {
        let slot = events::ifs_loaded(args).expect("ifs:loaded's channel");
        activate(h, slot, false);
        Ok(())
    });
    load::ported(p, &["SPOOLMAN_SET_SLOT", "SPOOLMAN_SLOTS"])?;
    Ok(o)
}

#[optimize(size)]
fn st(h: &mut Host) -> &mut Slots {
    h.pkg_n1.slots.as_mut().expect("[spoolman_slots]")
}

/// `s if isinstance(s, int) and not isinstance(s, bool) and s > 0 else
/// None` (_load's filter of a saved value)
#[optimize(size)]
fn saved_spool(s: &PyVal) -> Option<PyVal> {
    match s {
        PyVal::Int(i) if *i > 0 => Some(s.clone()),
        PyVal::BigInt(d) if !d.starts_with('-') => Some(s.clone()),
        _ => None,
    }
}

/// _load's reading of the saved value: a list or tuple of 4, filtered;
/// None: the spools stay as they are
#[optimize(size)]
fn saved_spools(v: Option<&PyVal>) -> Option<[Option<PyVal>; 4]> {
    match v {
        Some(PyVal::List(l) | PyVal::Tuple(l)) if l.len() == SLOTS.len() => {
            Some([saved_spool(&l[0]), saved_spool(&l[1]), saved_spool(&l[2]), saved_spool(&l[3])])
        }
        _ => None,
    }
}

// SpoolmanSlots._load
#[optimize(size)]
fn load_saved(h: &mut Host) {
    let v = h.savevars.as_ref().and_then(|s| s.all.iter().find(|(k, _)| k == VARIABLE).map(|(_, v)| v.clone()));
    if let Some(spools) = saved_spools(v.as_ref()) {
        st(h).spools = spools;
    }
}

// SpoolmanSlots._activate (also _loaded, which only calls it); force:
// the loaded slot's own spool was just changed or cleared
#[optimize(size)]
fn activate(h: &mut Host, slot: i64, force: bool) {
    // not force and not any(self.spools): every spool is None or above 0
    if !force && st(h).spools.iter().all(Option::is_none) {
        return;
    }
    let sid = if slot != 0 {
        // self.spools[slot - 1]: Python's negative index from the end
        let i = slot - 1;
        let i = if i < 0 { i + SLOTS.len() as i64 } else { i };
        match st(h).spools.get(i as usize) {
            Some(s) => s.clone().unwrap_or(PyVal::None),
            None => panic!("kiln-host: spoolman_slots: ifs:loaded slot {slot}: IndexError: list index out of range"),
        }
    } else {
        PyVal::None
    };
    let kwargs = PyVal::dict(vec![("spool_id", sid)]);
    let r = super::pkg_w::with_api(h, |a, h| a.call_remote_method(h, "spoolman_set_active_spool", kwargs));
    if let Err(e) = r {
        // Moonraker without [spoolman], or not connected
        log::info(&format!("spoolman_slots: active spool not set: {e}"));
    }
}

/// `"%d" % spool` of a spool id
#[optimize(size)]
fn id_text(v: &PyVal) -> String {
    pyval::repr(v)
}

/// int(raw) of SPOOL= as a Python int (Int, BigInt beyond i128);
/// None: ValueError
#[optimize(size)]
fn parse_spool(raw: &str) -> Option<PyVal> {
    let s = kiln_py::int_str(raw).ok()?;
    Some(match s.parse::<i128>() {
        Ok(i) => PyVal::Int(i),
        Err(_) => PyVal::BigInt(s),
    })
}

/// `sid <= 0` of a parsed spool
#[optimize(size)]
fn not_above_zero(v: &PyVal) -> bool {
    match v {
        PyVal::Int(i) => *i <= 0,
        PyVal::BigInt(d) => d.starts_with('-'),
        _ => unreachable!(),
    }
}

#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    h.pkg_n1.slots.as_ref()?;
    match name {
        "SPOOLMAN_SET_SLOT" => Some(cmd_set_slot(h, gcmd)),
        "SPOOLMAN_SLOTS" => Some(cmd_slots(h)),
        _ => None,
    }
}

// SpoolmanSlots.cmd_SPOOLMAN_SET_SLOT
#[optimize(size)]
fn cmd_set_slot(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let c = Check { minval: Some(Num::I(SLOTS[0] as i128)), maxval: Some(Num::I(SLOTS[3] as i128)), ..Check::NONE };
    let slot = gcmd.get_int("SLOT", None, c)?.unwrap() as i64;
    let raw = kiln_py::strip(&gcmd.get("SPOOL", Some(""))?.unwrap()).to_string();
    let bad = || CommandError(format!("SPOOLMAN_SET_SLOT: bad SPOOL '{raw}'"));
    let sid = if raw.is_empty() { None } else { Some(parse_spool(&raw).ok_or_else(bad)?) };
    if sid.as_ref().is_some_and(not_above_zero) {
        return Err(bad());
    }
    let old = st(h).spools[(slot - 1) as usize].take();
    st(h).spools[(slot - 1) as usize] = sid.clone();
    if h.savevars.is_some() {
        let list = PyVal::List(st(h).spools.iter().map(|s| s.clone().unwrap_or(PyVal::None)).collect());
        h.run_script_from_command(&format!("SAVE_VARIABLE VARIABLE={VARIABLE} VALUE=\"{}\"", pyval::repr(&list)))?;
    }
    if h.printer.has_object("ifs") {
        let status = match h.get_status("ifs", 0.) {
            Some(Ok(v)) => v,
            Some(Err(e)) => return Err(CommandError(e)),
            None => panic!("kiln-host: spoolman_slots: no status of the ifs object"),
        };
        // ifs.get_status(0.)['channel'] == slot
        let chan = match &status {
            PyVal::Dict(d) => d.iter().find(|(k, _)| matches!(k, PyVal::Str(s) if s == "channel")).map(|(_, v)| v.clone()),
            _ => None,
        };
        if matches!(chan, Some(PyVal::Int(c)) if c == slot as i128) {
            // self._activate(slot, force=old is not None)
            activate(h, slot, old.is_some());
        }
    }
    let what = match &sid {
        Some(s) => format!("spool {}", id_text(s)),
        None => "no spool".to_string(),
    };
    h.respond_info(&format!("Spoolman: slot {slot} -> {what}"), true);
    Ok(())
}

// SpoolmanSlots.cmd_SPOOLMAN_SLOTS
#[optimize(size)]
fn cmd_slots(h: &mut Host) -> CResult {
    let lines: Vec<String> = SLOTS
        .iter()
        .map(|&s| match &st(h).spools[(s - 1) as usize] {
            Some(id) => format!("slot {s}: spool {}", id_text(id)),
            None => format!("slot {s}: -"),
        })
        .collect();
    h.respond_info(&lines.join("\n"), true);
    Ok(())
}

// SpoolmanSlots.get_status
#[optimize(size)]
pub fn get_status(h: &Host, _eventtime: f64) -> Option<PyVal> {
    let s = h.pkg_n1.slots.as_ref()?;
    let slots = SLOTS.iter().map(|&n| (PyVal::Str(n.to_string()), s.spools[(n - 1) as usize].clone().unwrap_or(PyVal::None))).collect();
    Some(PyVal::dict(vec![("slots", PyVal::Dict(slots))]))
}

#[cfg(test)]
mod tests {
    use super::*;

    // _load's filter (CPython 3.14: isinstance(True, int), s > 0) and
    // the list or tuple of exactly 4
    #[test]
    #[optimize(size)]
    fn saved_as_python() {
        let l = |v: Vec<PyVal>| PyVal::List(v);
        let got = saved_spools(Some(&l(vec![PyVal::Bool(true), PyVal::Int(-2), PyVal::Int(7), PyVal::BigInt("340282366920938463463374607431768211456".into())]))).unwrap();
        assert_eq!(got.iter().map(|s| s.as_ref().map(pyval::repr)).collect::<Vec<_>>(), [None, None, Some("7".into()), Some("340282366920938463463374607431768211456".into())]);
        let got = saved_spools(Some(&PyVal::Tuple(vec![PyVal::Int(0), PyVal::Float(3.), PyVal::str("4"), PyVal::None]))).unwrap();
        assert!(got.iter().all(Option::is_none));
        assert!(saved_spools(Some(&l(vec![PyVal::Int(1), PyVal::Int(2), PyVal::Int(3)]))).is_none());
        assert!(saved_spools(Some(&PyVal::str("[1, 2, 3, 4]"))).is_none());
        assert!(saved_spools(Some(&PyVal::Dict(vec![]))).is_none());
        assert!(saved_spools(None).is_none());
        assert!(saved_spool(&PyVal::BigInt("-340282366920938463463374607431768211457".into())).is_none());
    }

    // int(raw) and sid <= 0 as Python's
    #[test]
    #[optimize(size)]
    fn spool_ids() {
        let r = |s: &str| parse_spool(s).map(|v| (pyval::repr(&v), not_above_zero(&v)));
        assert_eq!(r("12"), Some(("12".into(), false)));
        assert_eq!(r("0_7"), Some(("7".into(), false)));
        assert_eq!(r("-0"), Some(("0".into(), true)));
        assert_eq!(r("-3"), Some(("-3".into(), true)));
        assert_eq!(r("99999999999999999999"), Some(("99999999999999999999".into(), false)));
        assert_eq!(r("1".repeat(40).as_str()), Some(("1".repeat(40), false)));
        assert_eq!(r(&format!("-{}", "1".repeat(40))), Some((format!("-{}", "1".repeat(40)), true)));
        assert_eq!(r("1.5"), None);
        assert_eq!(r("x"), None);
    }
}
