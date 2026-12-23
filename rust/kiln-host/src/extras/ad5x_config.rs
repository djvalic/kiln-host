//! Kiln's klipper/extras/ad5x_config.py (ported from Kiln v1.0.1-next
//! c783e3df): the update notices (config-updates.txt) and the backups of
//! edited macros/ files (CONFIG_BACKUPS, printer.ad5x_config), and the
//! "one mesh and one prime line per print" guards: BED_MESH_CALIBRATE,
//! LINE_PURGE and VORON_PURGE wrapped at klippy:ready (kiln-config's
//! `GCodeCommands::wrap`, the stage 7 runtime wrapping hook; pkg_km2's
//! `wrapped`), the marks in gcode_macro _KILN_START_DONE, the override
//! warnings with the file that set the gcode (configparser's include
//! order). The config read is kiln-config's `ad5x_config_read`. The
//! [save_variables] file warning and the skipped messages' wording from
//! Kiln v1.2.1-zfix 13275345.

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Entry;
use kiln_config::modules::kiln::{self as shape, Plain};
use kiln_config::printer::{Object, Printer};
use kiln_config::pyos;
use kiln_motion::gcode::GCodeCommand;
use kiln_serial::log;
use kiln_template::value::{Dict, Value};

use crate::gcode::{cerr, CResult};
use crate::load;
use crate::printer::Host;
use crate::pyval::PyVal;

const NOTICE_FILE: &str = "config-updates.txt";
/// Kiln's [save_variables] file (ifs.cfg), in the config directory
const VARIABLES_FILE: &str = "variables.cfg";
/// The printer's data folder under its two names: DATA_LINK is a link to
/// it (rootfs-overlay), so a path may name either
const DATA_DIR: &str = "/data/ad5x/printer_data";
const DATA_LINK: &str = "/home/klipper/printer_data";
const MARKS: &str = "gcode_macro _KILN_START_DONE";
pub const GUARDED: [&str; 3] = ["BED_MESH_CALIBRATE", "LINE_PURGE", "VORON_PURGE"];
/// the runtime wrapper's name (Cmd::Wrapped)
pub const WRAPPER: &str = "ad5x_config";

/// STEP: the _KILN_START_DONE variable of each guarded command
#[optimize(size)]
fn step(cmd: &str) -> &'static str {
    if cmd == "BED_MESH_CALIBRATE" { "mesh" } else { "line" }
}

/// ad5x_config.AD5XConfig (Host.pkg_km2.config)
pub struct AdConfig {
    pub config_dir: String,
    pub notice_path: String,
    pub macros_dir: String,
    /// self.status
    pub notices: Vec<String>,
    pub backups: Vec<String>,
    /// the file whose BED_MESH_CALIBRATE replaced Kiln's
    pub mesh_owner: Option<String>,
}

// ad5x_config.skipped_message
#[optimize(size)]
pub fn skipped_message(cmd: &str, mesh_owner: Option<&str>) -> String {
    if cmd == "BED_MESH_CALIBRATE" {
        let mut msg = String::from("BED_MESH_CALIBRATE skipped: PRINT_START already meshed the bed for this print (Kiln OS, issue #73). ");
        match mesh_owner.filter(|o| !o.is_empty()) {
            Some(o) => msg.push_str(&format!(
                "This BED_MESH_CALIBRATE comes from {o}: remove that include (Kiln's PRINT_START meshes the print area itself) rather than KILN_Z_MODE MODE=stock or MODE=auto, as with it no full mesh saves the bed centre, so the centre check compares against an old one, stops the start (no bed centre saved) or (auto) meshes every print. "
            )),
            None => msg.push_str(
                "To have the slicer's mesh instead, run KILN_Z_MODE MODE=stock (or MODE=auto, or MODE=none: no probing by Kiln) once, or remove BED_MESH_CALIBRATE from the slicer's start G-code. With KAMP's Adaptive_Meshing.cfg included, remove that include instead: with its BED_MESH_CALIBRATE no full mesh saves the bed centre, and the stock Z check stops the start (no bed centre saved) or uses an old one. ",
            ),
        }
        return msg + "BED_MESH_CALIBRATE FORCE=1 meshes anyway.";
    }
    format!(
        "{cmd} skipped: this print already has its purge line (PRINT_START's prime line, or a purge line run earlier in the print; Kiln OS, issue #73). To have this purge line instead of the prime line, set variable_prime_line: 0 under [gcode_macro _PRIME_LINE] in local.cfg, or remove {cmd} from the slicer's start G-code. {cmd} FORCE=1 draws it anyway."
    )
}

/// Python's `\s` in a str pattern
#[optimize(size)]
fn is_s(c: char) -> bool {
    kiln_py::text::is_re_space(c)
}

/// COMMENT_RE.sub('', line): `#.*|(?:^|(?<=\s));.*` (a line has no "\n")
#[optimize(size)]
pub fn strip_comment(line: &str) -> &str {
    let mut prev: Option<char> = None;
    for (i, c) in line.char_indices() {
        if c == '#' || (c == ';' && prev.is_none_or(is_s)) {
            return &line[..i];
        }
        prev = Some(c);
    }
    line
}

/// SECTION_RE.match(line): `\[(?P<header>.+)\]`, the header up to the
/// last ']' (greedy)
#[optimize(size)]
pub fn section_header(line: &str) -> Option<&str> {
    let rest = line.strip_prefix('[')?;
    let end = rest.rfind(']')?;
    (end > 0).then(|| &rest[..end])
}

/// OPTION_RE.match(line): `(?P<key>[^:=\s][^:=]*?)\s*[:=]`, the key
#[optimize(size)]
pub fn option_key(line: &str) -> Option<&str> {
    let first = line.chars().next()?;
    if first == ':' || first == '=' || is_s(first) {
        return None;
    }
    let idx = line.find([':', '='])?;
    Some(line[..idx].trim_end_matches(is_s))
}

/// ' '.join(s.split()).lower()
#[optimize(size)]
fn norm_name(s: &str) -> String {
    kiln_py::split(s).join(" ").to_lowercase()
}

// ad5x_config.config_origins: the files whose [section] sets option
#[optimize(size)]
pub fn config_origins(path: &str, section: &str, visited: &mut Vec<String>, option: &str) -> Vec<String> {
    let path = pyos::abspath(path);
    if visited.contains(&path) {
        return Vec::new();
    }
    visited.push(path.clone());
    let Some(text) = read_text(&path) else {
        visited.retain(|p| *p != path);
        return Vec::new();
    };
    let want = norm_name(section);
    let mut found = Vec::new();
    let mut cur: Option<String> = None;
    for line in text.split('\n') {
        let line = strip_comment(line);
        if let Some(h) = section_header(line) {
            let header = kiln_py::strip(h);
            if let Some(spec) = header.strip_prefix("include ") {
                let spec = pyos::join(&pyos::dirname(&path), kiln_py::strip(spec));
                let mut names = pyos::glob(&spec);
                kiln_py::sort(&mut names);
                for name in names {
                    found.extend(config_origins(&name, section, visited, option));
                }
                cur = None;
            } else {
                cur = Some(norm_name(header));
            }
            continue;
        }
        if cur.as_deref() == Some(want.as_str())
            && let Some(k) = option_key(line)
            && kiln_py::strip(k).to_lowercase() == option
        {
            found.push(path.clone());
        }
    }
    visited.retain(|p| *p != path);
    found
}

/// open(path).read() in text mode (UTF-8, universal newlines); None on
/// an OSError. A file that isn't UTF-8 is read with U+FFFD (Python raises
/// UnicodeDecodeError: not modelled)
#[optimize(size)]
fn read_text(path: &str) -> Option<String> {
    let b = std::fs::read(path).ok()?;
    let s = String::from_utf8_lossy(&b).into_owned();
    Some(s.replace("\r\n", "\n").replace('\r', "\n"))
}

/// BACKUP_RE.match(name): `^(?P<name>.+\.cfg)\.bak-(?P<stamp>[0-9-]+)$`
#[optimize(size)]
pub fn is_backup(n: &str) -> bool {
    let n = n.strip_suffix('\n').unwrap_or(n);
    let Some(i) = n.rfind(".bak-") else { return false };
    let (name, stamp) = (&n[..i], &n[i + 5..]);
    !stamp.is_empty()
        && stamp.chars().all(|c| c.is_ascii_digit() || c == '-')
        && name.len() > 4
        && name.ends_with(".cfg")
        && !name.contains('\n')
}

impl AdConfig {
    // AD5XConfig._notices
    #[optimize(size)]
    pub fn read_notices(&self) -> Vec<String> {
        let Some(text) = read_text(&self.notice_path) else { return Vec::new() };
        let mut out = Vec::new();
        for l in text.split_inclusive('\n') {
            if !kiln_py::strip(l).is_empty() {
                out.push(l.trim_end_matches('\n').to_string());
            }
        }
        out
    }

    // AD5XConfig._backups
    #[optimize(size)]
    pub fn read_backups(&self) -> Vec<String> {
        let Ok(rd) = std::fs::read_dir(&self.macros_dir) else { return Vec::new() };
        let mut out: Vec<String> = rd
            .flatten()
            .map(|e| e.file_name().to_string_lossy().into_owned())
            .filter(|n| is_backup(n))
            .map(|n| format!("macros/{n}"))
            .collect();
        kiln_py::sort(&mut out);
        out
    }

    // AD5XConfig._refresh
    #[optimize(size)]
    fn refresh(&mut self) {
        self.notices = self.read_notices();
        self.backups = self.read_backups();
    }
}

// ad5x_config.load_config (AD5XConfig.__init__)
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = shape::ad5x_config_read(p, config)?;
    let c = o.clone().downcast::<Plain>().map_err(|_| load::not_ported("ad5x_config object"))?;
    let config_dir = c.values.iter().find(|(n, _)| n == "config_dir").map(|(_, v)| v.py_str()).unwrap_or_default();
    let ac = AdConfig {
        notice_path: pyos::join(&config_dir, NOTICE_FILE),
        macros_dir: pyos::join(&config_dir, "macros"),
        config_dir,
        notices: Vec::new(),
        backups: Vec::new(),
        mesh_owner: None,
    };
    super::modules(p).borrow_mut().x.pkg_km2.config = Some(ac);
    load::ported(p, &["CONFIG_BACKUPS"])?;
    load::on(p, "klippy:ready", |h, _| {
        handle_ready(h);
        Ok(())
    });
    load::on(p, "klippy:ready", |h, _| {
        ready_guards(h);
        Ok(())
    });
    // A file loaded for printing: a new print, nothing of its start done
    load::on(p, "virtual_sdcard:reset_file", |h, _| {
        if h.pkg_km2.config.is_some() {
            set_marks(h, &[("mesh", -1.), ("line", -1.), ("start", -1.)]);
        }
        Ok(())
    });
    Ok(o)
}

#[optimize(size)]
fn cfg(h: &mut Host) -> &mut AdConfig {
    h.pkg_km2.config.as_mut().expect("[ad5x_config]")
}

// AD5XConfig._ready
#[optimize(size)]
fn handle_ready(h: &mut Host) {
    let c = cfg(h);
    c.refresh();
    let notices = c.notices.clone();
    if notices.is_empty() {
        return;
    }
    for line in &notices {
        log::info(&format!("ad5x_config: {line}"));
    }
    h.reactor.register_callback("_announce", move |h: &mut Host, _| announce(h, &notices), kiln_reactor::NOW);
}

// AD5XConfig._announce
#[optimize(size)]
fn announce(h: &mut Host, notices: &[String]) {
    let mut lines = vec!["Macros updated by a system update:".to_string()];
    lines.extend(notices.iter().cloned());
    lines.push("Merge your changes from the .bak file (Fluidd, Configuration), lasting ones into local.cfg. CONFIG_BACKUPS ACK=1 hides this.".into());
    h.respond_info(&lines.join("\n"), true);
    if let Err(e) = h.run_script("M117 Macros updated: see CONFIG_BACKUPS") {
        log::exception("ad5x_config: M117", "Exception", &e.0);
    }
}

// AD5XConfig._ready_guards
#[optimize(size)]
fn ready_guards(h: &mut Host) {
    if let Err(e) = install_guards(h) {
        log::exception("ad5x_config: start step guards", "Exception", &e.msg);
    }
    let mut warnings = override_warnings(h);
    warnings.extend(save_variables_warnings(h));
    warnings.extend(miscased_warnings(h));
    if warnings.is_empty() {
        return;
    }
    for msg in &warnings {
        log::warning(&format!("ad5x_config: {msg}"));
        if h.printer.has_object("configfile") {
            h.printer_runtime_warning(msg);
        }
    }
    let text = warnings.iter().map(|m| format!("!! {m}")).collect::<Vec<_>>().join("\n");
    h.reactor.register_callback("<lambda>", move |h: &mut Host, _| h.respond_raw(&text), kiln_reactor::NOW);
}

// AD5XConfig._install_guards (klippy:ready: after every rename_existing)
#[optimize(size)]
fn install_guards(h: &mut Host) -> kiln_config::Result<()> {
    for cmd in GUARDED {
        let sh = h.printer.shared.clone();
        h.printer.gcode.wrap(&sh, cmd, WRAPPER)?;
    }
    Ok(())
}

/// print_stats.get_status(reactor.monotonic()): (state, total_duration)
#[optimize(size)]
fn print_state(h: &mut Host) -> Option<(String, PyVal)> {
    h.pstats.as_ref()?;
    let now = h.monotonic();
    let st = h.print_stats_status(now);
    let PyVal::Dict(items) = st else { return None };
    let get = |k: &str| items.iter().find(|(n, _)| matches!(n, PyVal::Str(s) if s == k)).map(|(_, v)| v.clone());
    let state = match get("state") {
        Some(PyVal::Str(s)) => s,
        _ => String::new(),
    };
    Some((state, get("total_duration").unwrap_or(PyVal::Float(0.))))
}

#[optimize(size)]
fn macro_index(h: &Host, object: &str) -> Option<usize> {
    h.pkg_j.by_object.get(object).copied()
}

#[optimize(size)]
fn macro_var(h: &Host, i: usize, name: &str) -> Option<Value> {
    match &h.pkg_j.macros[i].variables {
        Value::Dict(d) => d.borrow().get_str(name).cloned(),
        _ => None,
    }
}

/// float() of a status value
#[optimize(size)]
fn pyval_float(v: &PyVal) -> Option<f64> {
    match v {
        PyVal::Float(f) => Some(*f),
        PyVal::Int(i) => Some(*i as f64),
        PyVal::Bool(b) => Some(*b as i32 as f64),
        PyVal::Str(s) => kiln_py::parse_float(s).ok(),
        _ => None,
    }
}

// AD5XConfig._set_marks: a new dict, as SET_GCODE_VARIABLE
#[optimize(size)]
fn set_marks(h: &mut Host, values: &[(&str, f64)]) {
    let Some(i) = macro_index(h, MARKS) else { return };
    let mut d = Dict::new();
    if let Value::Dict(old) = &h.pkg_j.macros[i].variables {
        for (k, v) in &old.borrow().entries {
            d.set(k.clone(), v.clone());
        }
    }
    for (k, v) in values {
        d.set(Value::str(k), Value::Float(*v));
    }
    h.pkg_j.macros[i].variables = Value::dict(d);
}

// AD5XConfig.note_done
#[optimize(size)]
fn note_done(h: &mut Host, cmd: &str) {
    if let Some((state, total)) = print_state(h)
        && state == "printing"
    {
        // float(st.get('total_duration', 0.))
        if let Some(t) = pyval_float(&total) {
            set_marks(h, &[(step(cmd), t)]);
        }
    }
}

// AD5XConfig.skip_reason
#[optimize(size)]
pub fn skip_reason(h: &mut Host, cmd: &str, gcmd: &GCodeCommand) -> Option<String> {
    let params: Vec<(String, String)> = gcmd.get_command_parameters().iter().map(|(k, v)| (k.to_uppercase(), kiln_py::strip(v).to_string())).collect();
    let get = |k: &str| params.iter().rev().find(|(n, _)| n == k).map(|(_, v)| v.as_str());
    if ["1", "true", "yes"].contains(&get("FORCE").unwrap_or("").to_lowercase().as_str()) {
        return None;
    }
    if cmd == "BED_MESH_CALIBRATE" && (get("PROFILE").is_some() || get("ADAPTIVE") == Some("0")) {
        return None;
    }
    let marks = macro_index(h, MARKS)?;
    let (state, total) = print_state(h)?;
    if state != "printing" {
        return None;
    }
    // float(marks.variables.get(STEP[cmd], -1.)), float(total_duration)
    let mark = match macro_var(h, marks, step(cmd)) {
        Some(v) => kiln_template::filters::py_float(&v).ok()?,
        None => -1.,
    };
    let now = pyval_float(&total)?;
    // -1: not this print; later than now: an earlier print's
    if mark < 0. || now < mark {
        return None;
    }
    Some(skipped_message(cmd, h.pkg_km2.config.as_ref().and_then(|c| c.mesh_owner.as_deref())))
}

/// The guard around a wrapped command (AD5XConfig._guarded's handler)
#[optimize(size)]
pub fn guarded(h: &mut Host, prev: &Entry, gcmd: &mut GCodeCommand) -> CResult {
    let cmd = gcmd.command.clone();
    if let Some(reason) = skip_reason(h, &cmd, gcmd) {
        h.respond_info(&reason, true);
        return Ok(());
    }
    h.call(prev, gcmd)?;
    // Ran during a print: noted, whoever defines it
    note_done(h, &cmd);
    Ok(())
}

/// configfile's settings (the status' "settings" dict, lower-case names)
#[optimize(size)]
fn settings(h: &mut Host) -> serde_json::Value {
    let st = h.printer.configfile().borrow().get_status();
    st.get("settings").cloned().unwrap_or(serde_json::Value::Null)
}

/// str(sec.get(key)) of a settings section
#[optimize(size)]
fn sec_str(sec: Option<&serde_json::Value>, key: &str) -> String {
    match sec.and_then(|s| s.get(key)) {
        Some(serde_json::Value::String(s)) => s.clone(),
        Some(v) => crate::pyval::str_of(&super::pkg_w::from_json(v)),
        None => "None".into(),
    }
}

// AD5XConfig.override_warnings
#[optimize(size)]
pub fn override_warnings(h: &mut Host) -> Vec<String> {
    if !h.printer.has_object("configfile") {
        return Vec::new();
    }
    let settings = settings(h);
    let mut out = Vec::new();
    // Kiln's (ad5x.cfg) tares and calls the renamed Klipper command
    let sec = settings.get("gcode_macro bed_mesh_calibrate");
    let gcode = if sec.is_some() { sec_str(sec, "gcode") } else { String::new() };
    if sec.is_some() && !(gcode.contains("WEIGHT_TARE") && gcode.contains("_BED_MESH_CALIBRATE_BASE")) {
        let where_ = origin(h, "gcode_macro bed_mesh_calibrate", "Adaptive_Meshing.cfg");
        cfg(h).mesh_owner = Some(where_.clone());
        out.push(format!(
            "BED_MESH_CALIBRATE is replaced by {where_} (issue #73). Kiln OS already meshes the print area at every PRINT_START; with this macro that mesh (and every other one: console, screen, setup wizard) runs without Kiln's strain gauge tare before probing, and a full mesh no longer saves the centre Z that the stock and auto Z checks need (so keep KILN_Z_MODE at mesh or none while it is included). A BED_MESH_CALIBRATE from the slicer after PRINT_START's mesh is skipped during the print. Remove that include (or the section) to get Kiln's macro back."
        ));
    }
    let sec = settings.get("gcode_macro line_purge");
    let prime_on = match macro_index(h, "gcode_macro _PRIME_LINE") {
        Some(i) => macro_var(h, i, "prime_line").is_some_and(|v| v.truthy().unwrap_or(false)),
        None => false,
    };
    if sec.is_some() && prime_on && !sec_str(sec, "gcode").contains("_PRIME_LINE") {
        let where_ = origin(h, "gcode_macro line_purge", "Line_Purge.cfg");
        // The prime line notes itself (macros/prime_line.cfg since issue
        // #73); an older edited copy doesn't
        let pgcode = sec_str(settings.get("gcode_macro _prime_line"), "gcode");
        let then = if pgcode.contains("_KILN_START_DONE") {
            "PRINT_START already draws a prime line, and a LINE_PURGE after it in the same print is skipped"
        } else {
            "PRINT_START already draws a prime line, and a LINE_PURGE after it draws a second one: your macros/prime_line.cfg is older than the one that notes its line (merge it from the system's, CONFIG_BACKUPS)"
        };
        out.push(format!(
            "LINE_PURGE comes from {where_}, while Kiln's prime line is on (issue #73). {then}. To use that purge line instead, set variable_prime_line: 0 under [gcode_macro _PRIME_LINE] in local.cfg."
        ));
    }
    out
}

/// os.path.realpath
#[optimize(size)]
fn realpath(p: &str) -> String {
    pyos::realpath(p)
}

// ad5x_config.data_path: one name for comparing (user folder expanded,
// links resolved, the data folder named DATA_LINK either way)
#[optimize(size)]
pub fn data_path(path: &str) -> String {
    let path = realpath(&super::save_variables::expanduser(path));
    for name in [DATA_DIR.to_string(), realpath(DATA_LINK)] {
        if path == name || path.starts_with(&format!("{name}/")) {
            return format!("{DATA_LINK}{}", &path[name.len()..]);
        }
    }
    path
}

// ad5x_config.save_variables_message
#[optimize(size)]
pub fn save_variables_message(filename: &str, kiln_file: &str, where_: Option<&str>) -> String {
    let set_in = where_.filter(|w| !w.is_empty()).map(|w| format!(" (set in {w})")).unwrap_or_default();
    format!(
        "[save_variables] reads and writes {filename}{set_in}, not Kiln's {VARIABLES_FILE}. Kiln OS keeps its saved values with [save_variables], so they are read from that file now, and the ones in {VARIABLES_FILE} are not used: the Z offset (zoffset), the bed centre saved with the full bed mesh that the auto and stock Z checks before a print compare with (ad5x_center_z), the Z mode (kiln_z_mode), the IFS state (loaded slot, slot materials and tuning), the purge position (trash_offset), the setup wizard's progress, and the sound, bed soak, heater idle and log settings. Until they are saved again there, the Z offset is the factory one from unit.cfg and the Z mode is the default. To go on with that file: run a full BED_MESH_CALIBRATE once (it saves the bed centre), then check the Z offset and KILN_Z_MODE. Or set [save_variables] filename back to {kiln_file}, or remove that section (one file can hold every add-on's values; copy the other file's lines into it first to keep them)."
    )
}

// AD5XConfig.save_variables_warnings: [save_variables] reading another
// file than Kiln's variables.cfg in the config directory
#[optimize(size)]
pub fn save_variables_warnings(h: &mut Host) -> Vec<String> {
    let Some(filename) = h.savevars.as_ref().map(|s| s.filename.clone()).filter(|f| !f.is_empty()) else {
        return Vec::new();
    };
    let kiln_file = pyos::join(&cfg(h).config_dir, VARIABLES_FILE);
    if data_path(&filename) == data_path(&kiln_file) {
        return Vec::new();
    }
    let where_ = origin_of(h, "save_variables", "filename");
    vec![save_variables_message(&filename, &kiln_file, where_.as_deref())]
}

// ad5x_config.miscased_sections: (name, right name) of the sections
// Klipper reads nothing from because of their capitals ([Ifs] beside
// [ifs]); only the module name counts (the first word)
#[optimize(size)]
fn miscased_sections(sections: &[&str]) -> Vec<(String, String)> {
    let mut out = Vec::new();
    for &name in sections {
        let right = match name.split_once(' ') {
            Some((module, rest)) => format!("{} {rest}", module.to_lowercase()),
            None => name.to_lowercase(),
        };
        if right != name && (sections.contains(&right.as_str()) || sections.contains(&right.to_lowercase().as_str())) {
            out.push((name.to_string(), right));
        }
    }
    out
}

// AD5XConfig.miscased_warnings
#[optimize(size)]
fn miscased_warnings(h: &mut Host) -> Vec<String> {
    if !h.printer.has_object("configfile") {
        return Vec::new();
    }
    let st = h.printer.configfile().borrow().get_status();
    let Some(serde_json::Value::Object(config)) = st.get("config") else { return Vec::new() };
    let names: Vec<&str> = config.keys().map(String::as_str).collect();
    let options = |name: &str| match config.get(name) {
        Some(serde_json::Value::Object(o)) if !o.is_empty() => o.keys().cloned().collect::<Vec<_>>().join(", "),
        _ => "none".into(),
    };
    miscased_sections(&names)
        .iter()
        .map(|(name, right)| format!("[{name}] in the config is ignored, with its settings ({}): Klipper wants the name in small letters. Write [{right}].", options(name)))
        .collect()
}

// AD5XConfig._origin
#[optimize(size)]
fn origin(h: &mut Host, section: &str, kamp_file: &str) -> String {
    origin_of(h, section, "gcode").unwrap_or_else(|| format!("another config (for example KAMP's {kamp_file})"))
}

/// AD5XConfig._origin with kamp_file None: None when no file sets option
#[optimize(size)]
fn origin_of(h: &mut Host, section: &str, option: &str) -> Option<String> {
    let main = h.printer.get_start_args().get("config_file").cloned();
    let files = match &main {
        Some(m) if !m.is_empty() => config_origins(m, section, &mut Vec::new(), option),
        _ => Vec::new(),
    };
    let last = files.last()?;
    // Relative to the config directory (a link: /home/klipper/... is
    // /data/ad5x/... on the printer)
    let path = realpath(last);
    let base = realpath(&cfg(h).config_dir) + "/";
    Some(match path.strip_prefix(&base) {
        Some(rel) => rel.to_string(),
        None => last.clone(),
    })
}

// AD5XConfig.cmd_CONFIG_BACKUPS
#[optimize(size)]
pub fn cmd_config_backups(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let ack = gcmd.get_int("ACK", Some(Some(0)), kiln_motion::gcode::Check::NONE)?.unwrap();
    let c = cfg(h);
    let notices = c.read_notices();
    let backups = c.read_backups();
    let mut lines = Vec::new();
    if !notices.is_empty() {
        lines.push(format!("Update notices ({NOTICE_FILE}):"));
        lines.extend(notices.iter().map(|l| format!("  {l}")));
    } else {
        lines.push("No update notices.".into());
    }
    if !backups.is_empty() {
        lines.push("Backups of edited macros files (delete them in Fluidd when merged):".into());
        lines.extend(backups.iter().map(|b| format!("  {b}")));
    } else {
        lines.push("No backups in macros/.".into());
    }
    if ack != 0 && !notices.is_empty() {
        match std::fs::remove_file(&c.notice_path) {
            Ok(()) => lines.push("Notice cleared (backups kept).".into()),
            Err(e) => {
                return Err(cerr(format!("CONFIG_BACKUPS: can't remove {}: {}", c.notice_path, kiln_serial::sys::py_oserror(&e, &c.notice_path))));
            }
        }
    }
    c.refresh();
    h.respond_info(&lines.join("\n"), true);
    Ok(())
}

// AD5XConfig.get_status
#[optimize(size)]
pub fn get_status(c: &AdConfig) -> PyVal {
    PyVal::dict(vec![
        ("notices", PyVal::List(c.notices.iter().map(|n| PyVal::str(n)).collect())),
        ("backups", PyVal::List(c.backups.iter().map(|b| PyVal::str(b)).collect())),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    // ad5x_config.py's regexes against CPython re (values printed by
    // CPython 3.14: COMMENT_RE.sub, SECTION_RE.match, OPTION_RE.match,
    // BACKUP_RE.match)
    #[test]
    #[optimize(size)]
    fn config_regexes_as_python() {
        assert_eq!(strip_comment("gcode: G28 # home"), "gcode: G28 ");
        assert_eq!(strip_comment("a;b ;c"), "a;b ");
        assert_eq!(strip_comment(";x"), "");
        assert_eq!(strip_comment("a\t;x"), "a\t");
        assert_eq!(section_header("[gcode_macro X] ]tail"), Some("gcode_macro X] "));
        assert_eq!(section_header("[]"), None);
        assert_eq!(section_header(" [x]"), None);
        assert_eq!(option_key("gcode :"), Some("gcode"));
        assert_eq!(option_key("gcode=1"), Some("gcode"));
        assert_eq!(option_key(" gcode: x"), None);
        assert_eq!(option_key("gcode"), None);
        assert_eq!(option_key("a b = c"), Some("a b"));
        assert!(is_backup("printer_macros.cfg.bak-2026-11-01"));
        assert!(is_backup("a.cfg.bak-1.cfg.bak-2"));
        assert!(is_backup("x.cfg.bak-1\n"));
        assert!(!is_backup(".cfg.bak-1"));
        assert!(!is_backup("x.cfg.bak-"));
        assert!(!is_backup("x.cfg.bak-1a"));
        assert!(!is_backup("x.txt.bak-1"));
    }

    // skipped_message and save_variables_message: CPython's output of
    // Kiln's ad5x_config.py (13275345)
    #[test]
    #[optimize(size)]
    fn config_messages_as_python() {
        assert_eq!(skipped_message("BED_MESH_CALIBRATE", None), "BED_MESH_CALIBRATE skipped: PRINT_START already meshed the bed for this print (Kiln OS, issue #73). To have the slicer's mesh instead, run KILN_Z_MODE MODE=stock (or MODE=auto, or MODE=none: no probing by Kiln) once, or remove BED_MESH_CALIBRATE from the slicer's start G-code. With KAMP's Adaptive_Meshing.cfg included, remove that include instead: with its BED_MESH_CALIBRATE no full mesh saves the bed centre, and the stock Z check stops the start (no bed centre saved) or uses an old one. BED_MESH_CALIBRATE FORCE=1 meshes anyway.");
        assert_eq!(skipped_message("BED_MESH_CALIBRATE", Some("local.cfg")), "BED_MESH_CALIBRATE skipped: PRINT_START already meshed the bed for this print (Kiln OS, issue #73). This BED_MESH_CALIBRATE comes from local.cfg: remove that include (Kiln's PRINT_START meshes the print area itself) rather than KILN_Z_MODE MODE=stock or MODE=auto, as with it no full mesh saves the bed centre, so the centre check compares against an old one, stops the start (no bed centre saved) or (auto) meshes every print. BED_MESH_CALIBRATE FORCE=1 meshes anyway.");
        assert_eq!(save_variables_message("/x/v.cfg", "/k/variables.cfg", None), "[save_variables] reads and writes /x/v.cfg, not Kiln's variables.cfg. Kiln OS keeps its saved values with [save_variables], so they are read from that file now, and the ones in variables.cfg are not used: the Z offset (zoffset), the bed centre saved with the full bed mesh that the auto and stock Z checks before a print compare with (ad5x_center_z), the Z mode (kiln_z_mode), the IFS state (loaded slot, slot materials and tuning), the purge position (trash_offset), the setup wizard's progress, and the sound, bed soak, heater idle and log settings. Until they are saved again there, the Z offset is the factory one from unit.cfg and the Z mode is the default. To go on with that file: run a full BED_MESH_CALIBRATE once (it saves the bed centre), then check the Z offset and KILN_Z_MODE. Or set [save_variables] filename back to /k/variables.cfg, or remove that section (one file can hold every add-on's values; copy the other file's lines into it first to keep them).");
        assert!(save_variables_message("A", "B", Some("C")).starts_with("[save_variables] reads and writes A (set in C), not Kiln's variables.cfg. "));
        assert_eq!(save_variables_message("A", "B", Some("")), save_variables_message("A", "B", None));
    }

    // miscased_sections: CPython's answers
    #[test]
    #[optimize(size)]
    fn config_miscased_sections() {
        let m = |s: &[&str]| miscased_sections(s).into_iter().map(|(a, b)| format!("{a}>{b}")).collect::<Vec<_>>().join(",");
        assert_eq!(m(&["ifs", "Ifs"]), "Ifs>ifs");
        assert_eq!(m(&["bed_mesh", "Bed_Mesh Auto", "bed_mesh auto"]), "Bed_Mesh Auto>bed_mesh Auto");
        assert_eq!(m(&["AFC", "AFC_lane x"]), "");
        assert_eq!(m(&["gcode_macro PRINT_START", "Gcode_Macro X", "gcode_macro x"]), "Gcode_Macro X>gcode_macro X");
        assert_eq!(m(&["IFS"]), "");
        assert_eq!(m(&["Ifs", "IFS", "ifs"]), "Ifs>ifs,IFS>ifs");
    }

    // data_path: the data folder under either name is DATA_LINK
    #[test]
    #[optimize(size)]
    fn config_data_path() {
        assert_eq!(data_path("/data/ad5x/printer_data/config/variables.cfg"), "/home/klipper/printer_data/config/variables.cfg");
        assert_eq!(data_path("/data/ad5x/printer_data"), "/home/klipper/printer_data");
        assert_eq!(data_path("/data/ad5x/printer_data2/v.cfg"), "/data/ad5x/printer_data2/v.cfg");
        assert_eq!(data_path("/home/klipper/printer_data/config/./x/../variables.cfg"), "/home/klipper/printer_data/config/variables.cfg");
    }

    #[test]
    #[optimize(size)]
    fn config_skipped_messages() {
        assert!(skipped_message("LINE_PURGE", None).starts_with("LINE_PURGE skipped: this print already has its purge line"));
        assert!(skipped_message("LINE_PURGE", None).ends_with("LINE_PURGE FORCE=1 draws it anyway."));
        assert!(skipped_message("BED_MESH_CALIBRATE", Some("local.cfg")).contains("This BED_MESH_CALIBRATE comes from local.cfg: remove"));
        assert!(skipped_message("BED_MESH_CALIBRATE", Some("")).contains("To have the slicer's mesh instead"));
    }

    // config_origins: includes relative to the including file, patterns
    // sorted, comments cut, the same file twice from two includes
    #[test]
    #[optimize(size)]
    fn config_origins_includes() {
        let d = std::env::temp_dir().join(format!("kiln-ad5x-config-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(d.join("kamp")).unwrap();
        std::fs::write(d.join("printer.cfg"), "[include kamp/*.cfg]\n[gcode_macro LINE_PURGE]\n#gcode: x\ngcode:\n  G1\n[include self.cfg]\n").unwrap();
        std::fs::write(d.join("kamp/b.cfg"), "[gcode_macro  line_purge ]\ngcode = y\n").unwrap();
        std::fs::write(d.join("kamp/a.cfg"), "[gcode_macro line_purge]\nvariable_x: 1\n").unwrap();
        std::fs::write(d.join("self.cfg"), "[include printer.cfg]\n[gcode_macro LINE_PURGE]\ngcode: z\n").unwrap();
        let p = |n: &str| d.join(n).to_string_lossy().into_owned();
        let f = config_origins(&p("printer.cfg"), "gcode_macro LINE_PURGE", &mut Vec::new(), "gcode");
        assert_eq!(f, vec![p("kamp/b.cfg"), p("printer.cfg"), p("self.cfg")]);
        assert!(config_origins(&p("none.cfg"), "x", &mut Vec::new(), "gcode").is_empty());
        let _ = std::fs::remove_dir_all(&d);
    }
}
