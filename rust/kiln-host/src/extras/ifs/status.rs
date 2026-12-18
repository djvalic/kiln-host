//! klipper/extras/ifs.py's status objects: IFS.get_status (printer.ifs,
//! cached values only, with _catch_print_start) and
//! IfsMaterials.get_status (materials_status, printer.ifs_materials),
//! the slot texts of the replies (_slot_status, _slot_spool_text).

use super::state::ifs;
use crate::printer::Host;
use crate::pyval::PyVal;

#[optimize(size)]
fn opt_f(v: Option<f64>) -> PyVal {
    v.map_or(PyVal::None, PyVal::Float)
}

#[optimize(size)]
fn opt_i(v: Option<i128>) -> PyVal {
    v.map_or(PyVal::None, PyVal::Int)
}

#[optimize(size)]
fn ints(v: &[i64]) -> PyVal {
    PyVal::List(v.iter().map(|c| PyVal::Int(*c as i128)).collect())
}

/// IFS._slot_status(chan): type, color, temp (with the material's), the
/// spool fields
#[optimize(size)]
pub fn slot_status(h: &mut Host, chan: i64) -> PyVal {
    let s = ifs(h);
    let m = &s.materials[(chan - 1) as usize];
    let mut d = vec![
        ("type", m.mtype.as_ref().map_or(PyVal::None, |t| PyVal::str(t))),
        ("color", m.color.as_ref().map_or(PyVal::None, |t| PyVal::str(t))),
        ("temp", opt_f(s.slot_temp(chan))),
    ];
    d.extend(m.spool_items());
    PyVal::dict(d)
}

// IFS._slot_spool_text: the spool details of a slot for a reply, "" none
#[optimize(size)]
pub fn slot_spool_text(h: &mut Host, chan: i64) -> String {
    let m = &ifs(h).materials[(chan - 1) as usize];
    let mut parts: Vec<String> = Vec::new();
    if let Some(id) = m.spool_id {
        parts.push(format!("spool {id}"));
    }
    for t in [&m.vendor, &m.name].into_iter().flatten() {
        if !t.is_empty() {
            parts.push(t.clone());
        }
    }
    if let Some(f) = m.filament_id.as_ref().filter(|f| !f.is_empty()) {
        parts.push(format!("[{f}]"));
    }
    if let Some(b) = m.bed_temp.filter(|b| *b != 0) {
        parts.push(format!("bed {b}C"));
    }
    if parts.is_empty() { String::new() } else { format!(" {}", parts.join(" ")) }
}

/// `" %.0fC" % st['temp'] if st['temp'] else ""`
#[optimize(size)]
pub fn temp_text(t: Option<f64>) -> String {
    match t {
        Some(t) if t != 0. => format!(" {}C", kiln_py::fmt_f(t, 0)),
        _ => String::new(),
    }
}

// IFS.materials_status (IfsMaterials.get_status)
#[optimize(size)]
pub fn materials_status(h: &mut Host) -> PyVal {
    let slots: Vec<(PyVal, PyVal)> = ifs(h).channels().map(|c| (PyVal::Str(c.to_string()), slot_status(h, c))).collect();
    let chan = ifs(h).channel;
    let loaded = if chan != 0 { slot_status(h, chan) } else { PyVal::None };
    let temps = ifs(h).cfg.material_temps.iter().map(|(k, v)| (PyVal::str(k), PyVal::Float(*v))).collect();
    PyVal::dict(vec![
        ("available", PyVal::Bool(true)),
        ("channel_count", PyVal::Int(ifs(h).count as i128)),
        ("slots", PyVal::Dict(slots)),
        ("loaded", loaded),
        ("temperatures", PyVal::Dict(temps)),
    ])
}

// IFS.get_status: cached values only (never the serial link or the
// toolhead); a print start the 1 s poll has not seen yet is taken first
#[optimize(size)]
pub fn get_status(h: &mut Host, eventtime: f64) -> Result<PyVal, String> {
    h.ifs_catch_print_start(eventtime)?;
    let s = ifs(h);
    let inserted = s.st("ffs_channels_insert").unwrap_or(0);
    let (selected, mut activity, mut activity_channel) = if s.is_mcu_mode {
        // No board state of its own: the selector position as we moved
        // it (the loaded slot until it is homed), the activity from the
        // steps
        let sel = if s.mcu_selected != 0 { s.mcu_selected } else { s.channel };
        (Some(sel as i128), Some("ready".to_string()), Some(0))
    } else {
        let (a, c) = s.activity();
        (s.st("chan"), a, c)
    };
    if s.busy && s.step_activity.as_ref().is_some_and(|a| !a.is_empty()) && matches!(activity.as_deref(), Some("ready") | None) {
        // The step running now (F13 reads ready between the board's own
        // moves: a cut, a template, the extruder)
        activity = s.step_activity.clone();
        activity_channel = Some(s.step_channel);
    } else if s.driver_fault && !s.busy && activity.as_deref() == Some("ready") {
        activity = Some("driver_error".into());
        activity_channel = Some(s.error_channel);
    }
    let backups = s.refill_backups();
    let s = ifs(h);
    let count = s.count;
    let inserted_list = s.channels().map(|c| PyVal::Bool((inserted >> (c - 1)) & 1 != 0)).collect();
    let pending = s.mask(Some(inserted as i64));
    let loaded_channels = s.present();
    let i128s = |v: &[i128]| PyVal::List(v.iter().map(|x| PyVal::Int(*x)).collect());
    let t = &s.tuned;
    let tune = PyVal::dict(vec![
        ("speed", opt_f(t.speed)),
        ("load_dist", PyVal::Dict(s.channels().map(|c| (PyVal::Str(c.to_string()), opt_f(t.load_dist[(c - 1) as usize]))).collect())),
        ("unload_dist", opt_f(t.unload_dist)),
        ("tube_unload", opt_f(t.tube_unload)),
        ("flush", opt_f(t.flush)),
        ("running", PyVal::Bool(s.tune_progress.is_some())),
        ("progress", PyVal::Float(s.tune_progress.filter(|p| *p != 0.).unwrap_or(0.))),
        ("message", PyVal::str(&s.tune_message)),
    ]);
    let opt_s = |v: &Option<String>| v.as_ref().map_or(PyVal::None, |x| PyVal::str(x));
    Ok(PyVal::dict(vec![
        ("connected", PyVal::Bool(s.is_mcu_mode || s.connected)),
        ("mode", PyVal::str(if s.is_mcu_mode { "mcu" } else { "serial" })),
        ("version", opt_s(&s.version)),
        ("busy", PyVal::Bool(s.busy)),
        ("channel", PyVal::Int(s.channel as i128)),
        // How the slot in the nozzle is known (LOADED_SOURCES, "")
        ("loaded_source", PyVal::str(&s.channel_source)),
        ("state", opt_i(s.st("FFS_state"))),
        ("selected", opt_i(selected)),
        ("inserted", PyVal::List(inserted_list)),
        ("silk", i128s(&s.silk[..count as usize])),
        ("stall", i128s(&s.stall[..count as usize])),
        ("colors", PyVal::List(s.colors().iter().map(opt_s).collect())),
        // FX "module" contract, read by HelixScreen
        ("channel_count", PyVal::Int(count as i128)),
        // Reported by a splitter in F13, None for a plain IFS
        ("board_channels", opt_i(s.board_channels.map(|c| c as i128))),
        ("active_channel", opt_i(selected)),
        ("loaded_channels", ints(&loaded_channels)),
        ("pending_insert_channels", ints(&pending)),
        ("activity", opt_s(&activity)),
        ("activity_channel", opt_i(activity_channel.map(|c| c as i128))),
        ("operation", PyVal::str(&s.operation)),
        ("phase", PyVal::str(if s.operation.is_empty() { "" } else { &s.phase })),
        ("target_channel", PyVal::Int(s.target_channel as i128)),
        ("error", opt_s(&s.error)),
        ("error_channel", PyVal::Int(s.error_channel as i128)),
        ("auto_refill", PyVal::Bool(s.auto_refill)),
        ("map_mode", PyVal::str(&s.map_mode)),
        ("refill", PyVal::str(&s.refill_note)),
        ("refill_match", PyVal::str(&s.refill_match)),
        ("refill_backups", PyVal::Dict(backups.iter().map(|(c, b)| (PyVal::Str(c.to_string()), ints(b))).collect())),
        ("refill_notice", PyVal::str(&s.refill_notice)),
        // An armed auto-refill: the slot that ran out at the IFS and the
        // one that takes over at the toolhead runout; null none
        (
            "refill_pending",
            s.refill_pending.map_or(PyVal::None, |(o, b)| PyVal::dict(vec![("slot", PyVal::Int(o as i128)), ("backup", PyVal::Int(b as i128))])),
        ),
        ("tool_map", PyVal::Dict(s.tools().map(|t| (PyVal::Str(t.to_string()), PyVal::Int(s.tool_map[t] as i128))).collect())),
        // IFS_FIND_HEAD_SLOT: the last outcome, its slot, a blocked tube
        ("find_result", PyVal::str(&s.find_result)),
        ("head_found", PyVal::Int(s.head_found as i128)),
        ("tube_blocked", PyVal::Bool(s.tube_blocked)),
        ("tune", tune),
    ]))
}
