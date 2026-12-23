//! Config shape of Kiln's klipper/extras/ad5x_plugins.py while the config
//! loads: AD5XPlugins.__init__'s reads, the plugin scan and plan, the
//! warnings for skipped and colliding plugins, the IFS owner checks, and
//! the plugin extras modules it loads with their config sections. Plus
//! the plugins' modules: nozzle-guard's ad5x_nozzle_guard (shipped) and
//! spoolman's spoolman_slots (catalog). A plugin module's event handlers
//! are traced (config_trace.py records those of modules outside klippy).
//!
//! The commands (ENABLE/DISABLE/INSTALL/UPDATE/REMOVE/LIST_PLUGINS) are
//! kiln-host's runtime (extras/ad5x_plugins.rs, stage 7 P), which uses
//! the helpers here (scan, plan, read_enabled, write_if_changed, ...).
//! kiln-config alone (kiln-config-check) writes no file: it expects
//! plugins-active.cfg already written from plugins.cfg (Kiln's klippy
//! patch calls ad5x_plugins.before_config_read before the config read;
//! S61klipper and tools/edge-oracle.sh run `ad5x_plugins.py klipper`
//! before klippy) and only compares it, and sync_ifs_mcu's link is
//! checked, not changed. With `set_runtime(true)` (kiln-host) the load
//! writes plugins-active.cfg and changes the link as _start_active and
//! _check_ifs_owner do. A plugin module this crate has no port of stops
//! the load as not ported (it can't import Python).

use super::kiln::PyNone;
use crate::configfile::ConfigWrapper;
use crate::error::{Error, Result};
use crate::klippy_modules::KLIPPY_MODULES;
use crate::printer::{Handler, Level, LoadFn, Module, Object, Printer, Registry};
use crate::py;
use crate::pyconf::{OrderedMap, RawConfigParser};
use crate::pyos;
use serde_json::Value as Json;
use std::cell::{Cell, RefCell};
use std::path::Path;
use std::rc::Rc;

#[optimize(size)]
pub fn register(r: &mut Registry) {
    r.register("ad5x_plugins", super::lc(load_config));
    // ---- D1 ----
    // ---- D1 end ----
}

/// The plugin modules ported: name -> init (plugins' extras/). Public for
/// kiln-host's live replay, which loads a scenario's plugin modules as
/// klippy/extras ones (the printer links them there).
#[optimize(size)]
pub fn plugin_module(name: &str) -> Option<Module> {
    match name {
        "ad5x_nozzle_guard" => Some(super::lc(nozzle_guard_load_config)),
        "spoolman_slots" => Some(super::lc(spoolman_slots_load_config)),
        _ => None,
    }
}

/// The plugin modules ported natively, keyed by the sha256 of the file
/// the port follows (stage 8 tier N): another version of the file (a
/// plugin update) is refused as not ported, never run with the old
/// port's logic. kiln-spoolman 1.1.1 (690c6eb) extras/spoolman_slots.py;
/// Kiln's nozzle-guard 1.2.0 (master 624195f3) extras/ad5x_nozzle_guard.py (since
/// stage 8 H1: a Kiln merge that changes the file refuses until it is
/// ported again; rust test native_sha_tree checks it against the tree).
pub const NATIVE_SHA256: [(&str, &str); 2] = [
    ("spoolman_slots", "120132586efc1d5e7dc947f849e0bbead0fda1c6bec2c70f8ee1f580a3e7d14a"),
    ("ad5x_nozzle_guard", "26b14df4c4821c6aa51ce97f603b457aff0012f48d8e4f25e34d11d86b8e3de1"),
];

// ---- Stage 8 ----
// One block per stage 8 package that changes this file (docs/bleeding-edge.md,
// "Stage 8 S0"; the plugin API 1.13 draft, docs/plugin-api-1.13-draft.md):
// each adds lines inside its own block only.
// ---- H1 ----
// Host selection (stage 8 H1; Kiln's ad5x_plugins.py, plugin API 1.13):
// plugin.json `hosts`, the native-port table's export (kiln-host
// --native-ports, which the Python CLI reads before Klipper starts),
// S61klipper's record of the host it started, and kiln_host_problem for
// ENABLE_PLUGIN's warning.

/// HOSTS: the Klipper hosts' names
pub const HOSTS: [&str; 2] = ["klippy", "kiln-host"];
/// HOST_FILE: S61klipper's record of the host it started
pub const HOST_FILE: &str = "/run/ad5x/klipper-host";
/// NATIVE_SHA256's modules: (module, plugin, plugin version)
pub const NATIVE_INFO: [(&str, &str, &str); 2] = [("spoolman_slots", "spoolman", "1.1.1"), ("ad5x_nozzle_guard", "nozzle-guard", "1.2.0")];
/// KLIPPY_ONLY: catalog plugins that run on Python klippy only
pub const KLIPPY_ONLY: [(&str, &str); 2] = [
    ("afc", "AFC changes klippy's and Kiln's IFS objects at run time"),
    ("happy-hare", "Happy Hare drives its own steppers through klippy's motion code"),
];

/// `kiln-host --native-ports`: NATIVE_SHA256 as JSON, module ->
/// {"plugin", "sha256", "version"} (ad5x_plugins.py native_ports reads it)
#[optimize(size)]
pub fn native_ports_json() -> String {
    let mut m = serde_json::Map::new();
    for (module, sha) in NATIVE_SHA256 {
        let (_, plugin, version) = NATIVE_INFO.iter().find(|(n, _, _)| *n == module).copied().unwrap_or((module, "", ""));
        let mut e = serde_json::Map::new();
        e.insert("plugin".into(), Json::String(plugin.into()));
        e.insert("sha256".into(), Json::String(sha.into()));
        e.insert("version".into(), Json::String(version.into()));
        m.insert(module.into(), Json::Object(e));
    }
    Json::Object(m).to_string()
}

// ad5x_plugins.py parse_hosts: the known names in order, each once; None
// when absent, not a list or without a known one
#[optimize(size)]
pub fn parse_hosts(val: Option<&Json>) -> Option<Vec<String>> {
    let list = val?.as_array()?;
    let mut out: Vec<String> = Vec::new();
    for v in list {
        if let Some(h) = v.as_str()
            && HOSTS.contains(&h)
            && !out.iter().any(|o| o == h)
        {
            out.push(h.to_string());
        }
    }
    if out.is_empty() { None } else { Some(out) }
}

/// One entry of a native-port table: (module, plugin, sha256, version)
pub type Port = (String, String, String, String);

// ad5x_plugins.py record_ports: the well-formed entries
#[optimize(size)]
pub fn record_ports(ports: Option<&Json>) -> Vec<Port> {
    let mut out = Vec::new();
    let Some(Json::Object(m)) = ports else { return out };
    for (module, e) in m {
        let Json::Object(e) = e else { continue };
        let st = |k: &str| e.get(k).and_then(Json::as_str);
        let sha_ok = st("sha256").is_some_and(|x| x.len() == 64 && x.bytes().all(|c| c.is_ascii_digit() || (b'a'..=b'f').contains(&c)));
        if module_ok(module) && e.len() == 3 && sha_ok && st("plugin").is_some() && st("version").is_some() {
            out.push((module.clone(), st("plugin").unwrap().into(), st("sha256").unwrap().into(), st("version").unwrap().into()));
        }
    }
    out
}

/// ad5x_plugins.py read_host: S61klipper's record, (host, reason, record);
/// ("klippy", "", None) without a usable one
#[optimize(size)]
pub fn read_host(path: &str) -> (String, String, Option<Json>) {
    let none = ("klippy".to_string(), String::new(), None);
    let Ok(text) = read_regular(path, READ_LIMIT) else { return none };
    let Ok(rec) = crate::pyjson::loads(&text) else { return none };
    let Some(o) = rec.as_object() else { return none };
    let Some(host) = o.get("host").and_then(Json::as_str).filter(|h| HOSTS.contains(h)) else { return none };
    let reason = match o.get("reason") {
        None => String::new(),
        Some(Json::String(r)) => r.clone(),
        Some(_) => return none,
    };
    (host.to_string(), reason, Some(rec))
}

// ---- the config section check (Kiln v1.2.0-rc5, 6a746fd5) ----

/// ad5x_plugins.py HOST_ERR_FILE: kiln-host's error output of its last
/// start (S61klipper's watcher)
pub const HOST_ERR_FILE: &str = "/run/ad5x/kiln-host.err";
/// ad5x_plugins.py UNPORTED_KEYS
pub const UNPORTED_KEYS: [&str; 3] = ["modules", "sensor_types", "heater_sensor_types"];
/// ad5x_plugins.py CONFIG_FILES_MAX
const CONFIG_FILES_MAX: usize = 256;
/// ad5x_plugins.py AUTOSAVE_MARKER
const AUTOSAVE_MARKER: &str = "#*# <---------------------- SAVE_CONFIG";

/// record_unported's table: the sorted names of each of UNPORTED_KEYS
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Unported {
    pub modules: Vec<String>,
    pub sensor_types: Vec<String>,
    pub heater_sensor_types: Vec<String>,
}

/// ad5x_plugins.py record_unported: a well-formed --unported table
/// (format 1: a list of names under each of UNPORTED_KEYS); None otherwise
#[optimize(size)]
pub fn record_unported(table: Option<&Json>) -> Option<Unported> {
    let o = table?.as_object()?;
    // table.get('format', 1) != 1 (True and 1.0 equal 1 in Python)
    if let Some(f) = o.get("format") {
        let one = match f {
            Json::Number(n) => n.as_f64() == Some(1.0),
            Json::Bool(b) => *b,
            _ => false,
        };
        if !one {
            return None;
        }
    }
    let mut lists: Vec<Vec<String>> = Vec::new();
    for key in UNPORTED_KEYS {
        let names = o.get(key)?.as_array()?;
        let mut out = Vec::new();
        for n in names {
            // isinstance(n, str) and n and len(n) <= 64 and no isspace()
            let n = n.as_str()?;
            if n.is_empty() || n.chars().count() > 64 || n.chars().any(kiln_py::is_space) {
                return None;
            }
            out.push(n.to_string());
        }
        // sorted(set(names))
        kiln_py::sort(&mut out);
        out.dedup();
        lists.push(out);
    }
    let heater_sensor_types = lists.pop().unwrap();
    let sensor_types = lists.pop().unwrap();
    let modules = lists.pop().unwrap();
    Some(Unported { modules, sensor_types, heater_sensor_types })
}

/// One section of read_config_sections: where its header first is and
/// its sensor_type option (value, file, line), the only one the check reads
#[derive(Clone, Debug, PartialEq)]
pub struct CfgSection {
    pub at: (String, usize),
    pub sensor_type: Option<(String, String, usize)>,
    /// device_file, device_features_file, features_file (config_device_files)
    pub device_opts: [Option<String>; 3],
}

/// The options config_device_files reads, in read_device's order
const DEVICE_OPTS: [&str; 3] = ["device_file", "device_features_file", "features_file"];

/// ad5x_plugins.py CONFIG_HEADER_RE `^\[(?P<header>.+)\]` (greedy: to
/// the last ']' with at least one character before it)
#[optimize(size)]
fn config_header(line: &str) -> Option<&str> {
    let rest = line.strip_prefix('[')?;
    let j = rest.rfind(']')?;
    if j == 0 { None } else { Some(&rest[..j]) }
}

/// ad5x_plugins.py CONFIG_OPTION_RE
/// `^(?P<key>[^:=\s][^:=]*?)\s*[:=]\s*(?P<value>.*)$`: (key, value)
#[optimize(size)]
fn config_option(line: &str) -> Option<(&str, &str)> {
    let first = line.chars().next()?;
    if first == ':' || first == '=' || kiln_py::is_space(first) {
        return None;
    }
    // the first ':' or '=' ends the key (the key can't hold either)
    let sep = line.find([':', '='])?;
    let key = line[..sep].trim_end_matches(kiln_py::is_space);
    let value = line[sep + 1..].trim_start_matches(kiln_py::is_space);
    Some((key, value))
}

/// ad5x_plugins.py _config_lines: one config file's lines (text) into
/// sections, following includes; first: text's first line number
#[optimize(size)]
fn config_lines(path: &str, text: &str, sections: &mut OrderedMap<CfgSection>, seen: &mut Vec<String>, autosave: bool, first: usize) {
    let mut cur: Option<String> = None;
    for (i, raw) in text.split('\n').enumerate() {
        let lineno = first + i;
        let mut raw = raw;
        if autosave {
            let Some(r) = raw.strip_prefix("#*#") else { continue };
            raw = kiln_py::strip(r);
        }
        let line = raw.split('#').next().unwrap_or("");
        if kiln_py::strip(line).is_empty() || kiln_py::text::lstrip(line).starts_with(';') {
            continue;
        }
        if let Some(header) = config_header(line) {
            let header = kiln_py::strip(header);
            if header.is_empty() {
                cur = None;
                continue;
            }
            if let Some(spec) = header.strip_prefix("include ") {
                cur = None;
                let spec = pyos::join(&pyos::dirname(path), kiln_py::strip(spec));
                let mut files = pyos::glob(&spec);
                kiln_py::sort(&mut files);
                for f in files {
                    config_file(&f, sections, seen);
                }
                continue;
            }
            if sections.get(header).is_none() {
                sections.insert(header, CfgSection { at: (path.to_string(), lineno), sensor_type: None, device_opts: [None, None, None] });
            }
            cur = Some(header.to_string());
            continue;
        }
        let Some(name) = &cur else { continue };
        if line.chars().next().is_some_and(kiln_py::is_space) {
            continue;
        }
        if let Some((key, value)) = config_option(line) {
            // re.split(r"\s;", value, 1)[0].strip()
            let mut end = value.len();
            let mut prev_space = false;
            for (j, c) in value.char_indices() {
                if c == ';' && prev_space {
                    end = j - value[..j].chars().next_back().map_or(0, char::len_utf8);
                    break;
                }
                prev_space = kiln_py::is_space(c);
            }
            let value = kiln_py::strip(&value[..end]);
            let key = kiln_py::strip(key).to_lowercase();
            let sec = sections.get_mut(name).unwrap();
            if key == "sensor_type" {
                sec.sensor_type = Some((value.to_string(), path.to_string(), lineno));
            } else if let Some(k) = DEVICE_OPTS.iter().position(|o| *o == key) {
                sec.device_opts[k] = Some(value.to_string());
            }
        }
    }
}

/// ad5x_plugins.py _config_file
#[optimize(size)]
fn config_file(path: &str, sections: &mut OrderedMap<CfgSection>, seen: &mut Vec<String>) {
    let real = realpath(path);
    if seen.contains(&real) || seen.len() >= CONFIG_FILES_MAX {
        return;
    }
    seen.push(real);
    let Ok(text) = read_regular(path, READ_LIMIT) else { return };
    config_lines(path, &text, sections, seen, false, 1);
}

/// ad5x_plugins.py read_config_sections: the sections Klipper would read
/// from config_file and its includes, then from each of extra_files not
/// read already, in Klipper's order (a section read again keeps its place)
#[optimize(size)]
pub fn read_config_sections(config_file_: &str, extra_files: &[String]) -> OrderedMap<CfgSection> {
    let mut sections = OrderedMap::new();
    let mut seen = Vec::new();
    config_file(config_file_, &mut sections, &mut seen);
    let text = read_regular(config_file_, READ_LIMIT).unwrap_or_default();
    if let Some(at) = text.find(AUTOSAVE_MARKER) {
        let (before, after) = (&text[..at], &text[at + AUTOSAVE_MARKER.len()..]);
        let first = before.matches('\n').count() + 1;
        config_lines(config_file_, after, &mut sections, &mut seen, true, first);
    }
    for f in extra_files {
        config_file(f, &mut sections, &mut seen);
    }
    sections
}

/// ad5x_plugins.py config_device_files: the device files config_file's
/// [ad5x_plugins] section, else its [kiln_plugins] one, names (each the
/// default when not set)
#[optimize(size)]
pub fn config_device_files(config_file_: &str) -> (String, String, String) {
    let sections = read_config_sections(config_file_, &[]);
    let opts = sections.get("ad5x_plugins").or_else(|| sections.get("kiln_plugins")).map(|s| s.device_opts.clone()).unwrap_or_default();
    let pick = |i: usize, d: &str| opts[i].clone().unwrap_or_else(|| d.to_string());
    (pick(0, DEVICE_JSON), pick(1, DEVICE_FEATURES), pick(2, FEATURES_FILE))
}

/// ad5x_plugins.py _ACTIVE_SOURCE: plugins.cfg, the shipped and user dir,
/// the factory config, the catalog, the IFS flag and the device files of
/// the last start in this process (_start_active sets it)
#[derive(Clone, Default)]
struct ActiveSource {
    plugins_file: String,
    shipped_dir: String,
    user_dir: String,
    factory_cfg: String,
    catalog_file: String,
    ifs_flag: String,
    device_files: (String, String, String),
}

thread_local! {
    static ACTIVE_SOURCE: RefCell<Option<ActiveSource>> = const { RefCell::new(None) };
    static BEFORE_READ: Cell<bool> = const { Cell::new(false) };
}

/// before_config_read writes plugins-active.cfg (kiln-host, as Kiln's
/// klippy patch 0009); off: kiln-config alone, nothing written
#[optimize(size)]
pub fn set_before_read(on: bool) {
    BEFORE_READ.with(|b| b.set(on));
}

/// ad5x_plugins.py before_config_read (Kiln's klippy patch 0009 calls it
/// before each config read: start and RESTART): plugins-active.cfg from
/// plugins.cfg as it is now, with the paths of the last start in this
/// process, else the defaults and the device files config_file names.
/// Only in kiln-host (set_before_read); kiln-config alone writes nothing.
#[optimize(size)]
pub fn before_config_read(config_file_: &str, log: &dyn Fn(Level, &str)) {
    if !BEFORE_READ.with(|b| b.get()) {
        return;
    }
    let src = ACTIVE_SOURCE.with(|a| a.borrow().clone());
    let last = src.is_some();
    let src = src.unwrap_or_else(|| ActiveSource {
        plugins_file: pyos::join(CONFIG_DIR, "plugins.cfg"),
        shipped_dir: SHIPPED_DIR.to_string(),
        user_dir: USER_DIR.to_string(),
        factory_cfg: FACTORY_CFG.to_string(),
        catalog_file: CATALOG_FILE.to_string(),
        // ifs_klipper(None): IFS_KLIPPER_FLAG
        ifs_flag: IFS_KLIPPER_FLAG.to_string(),
        device_files: Default::default(),
    });
    if !uses_active(&src.factory_cfg) {
        return;
    }
    let files = if last {
        src.device_files.clone()
    } else {
        // config_file or CONFIG_DIR/printer.cfg
        let cfg = if config_file_.is_empty() { pyos::join(CONFIG_DIR, "printer.cfg") } else { config_file_.to_string() };
        config_device_files(&cfg)
    };
    let device = read_device(&files.0, &files.1, &files.2);
    // write_active(**src): scan with the default roots dir, no download
    let found = scan(&src.shipped_dir, &src.user_dir, PLUGINS_ROOT_DIR, &src.catalog_file, None, &device);
    let dirs = (src.shipped_dir.as_str(), src.user_dir.as_str());
    if let Err(e) = write_active(&src.plugins_file, dirs, &found, &src.ifs_flag, &device, &|m| log(Level::Warning, m)) {
        log(Level::Info, &format!("ad5x_plugins: can't write {}: {e}", active_path(&src.plugins_file)));
    }
}

/// ad5x_plugins.py _config_place: (plugin name or None, the file as the
/// reason shows it, with :line)
#[optimize(size)]
fn config_place(path: &str, line: usize, plugin_dirs: &[(String, String)], config_dir: &str) -> (Option<String>, String) {
    let real = realpath(path);
    for (name, d) in plugin_dirs {
        let d = realpath(d);
        if inside(&real, &d) {
            return (Some(name.clone()), format!("plugins/{name}/{}:{line}", pyos::relpath(&real, &d)));
        }
    }
    let cdir = realpath(config_dir);
    if inside(&real, &cdir) {
        return (None, format!("{}:{line}", pyos::relpath(&real, &cdir)));
    }
    (None, format!("{path}:{line}"))
}

/// ad5x_plugins.py HEATER_SECTION_RE `^(extruder\d*|heater_bed|heater_generic)$`
#[optimize(size)]
fn heater_section(m: &str) -> bool {
    let m = m.strip_suffix('\n').unwrap_or(m);
    m == "heater_bed" || m == "heater_generic" || m.strip_prefix("extruder").is_some_and(|d| d.chars().all(kiln_py::text::is_re_digit))
}

/// ad5x_plugins.py section_problems: (plugin or None, why) for each
/// section kiln-host would refuse (table: --unported)
#[optimize(size)]
pub fn section_problems(sections: &OrderedMap<CfgSection>, table: &Unported, plugin_dirs: &[(String, String)], config_dir: &str) -> Vec<(Option<String>, String)> {
    let mut out = Vec::new();
    for (name, sect) in sections.iter() {
        let module = kiln_py::split(name).first().copied().unwrap_or("");
        if table.modules.iter().any(|m| m == module) {
            let (plugin, place) = config_place(&sect.at.0, sect.at.1, plugin_dirs, config_dir);
            out.push((plugin, format!("[{name}] ({place}) is not ported to kiln-host yet")));
            continue;
        }
        let Some((value, path, line)) = &sect.sensor_type else { continue };
        let what = if table.sensor_types.contains(value) {
            format!("sensor type {value}")
        } else if table.heater_sensor_types.contains(value) && heater_section(module) {
            format!("a heater's sensor of type {value}")
        } else {
            continue;
        };
        let (plugin, place) = config_place(path, *line, plugin_dirs, config_dir);
        out.push((plugin, format!("[{name}] ({place}): {what} is not ported to kiln-host yet")));
    }
    out
}

/// ad5x_plugins.py problem_text: "PLUGIN: why" (or why), the first
/// `limit`, then how many more
#[optimize(size)]
pub fn problem_text(problems: &[(Option<String>, String)], limit: usize) -> String {
    let mut parts: Vec<String> = problems.iter().take(limit).map(|(p, why)| match p {
        Some(p) if !p.is_empty() => format!("{p}: {why}"),
        _ => why.clone(),
    }).collect();
    if problems.len() > limit {
        parts.push(format!("and {} more", problems.len() - limit));
    }
    parts.join("; ")
}

/// ad5x_plugins.py host_warning_text: Klipper's warning when the switch
/// is on but Python klippy runs; after a fallback it points at kiln-host's
/// own output
#[optimize(size)]
pub fn host_warning_text(reason: &str, fallback: bool) -> String {
    let dot = if reason.ends_with('.') { "" } else { "." };
    let mut text = format!("kiln-host is switched on, but this printer runs on Python klippy: {reason}{dot} Printing works as usual.");
    if fallback {
        text.push_str(&format!(" Details: {HOST_ERR_FILE}"));
    }
    text
}

// ad5x_plugins.py read_bytes: a regular file's bytes, at most `limit`
#[optimize(size)]
fn read_bytes(path: &str, limit: usize) -> std::result::Result<Vec<u8>, String> {
    use std::io::Read;
    use std::os::unix::fs::OpenOptionsExt;
    let mut f = std::fs::OpenOptions::new().read(true).custom_flags(libc::O_NONBLOCK).open(path).map_err(|e| kiln_py::os_error(&e, path))?;
    let md = f.metadata().map_err(|e| kiln_py::os_error0(&e))?;
    if !md.file_type().is_file() {
        return Err("not a regular file".into());
    }
    let mut data = Vec::new();
    while data.len() < limit {
        let mut buf = vec![0u8; (1usize << 16).min(limit - data.len())];
        let n = f.read(&mut buf).map_err(|e| kiln_py::os_error0(&e))?;
        if n == 0 {
            break;
        }
        data.extend_from_slice(&buf[..n]);
    }
    Ok(data)
}

/// ad5x_plugins.py kiln_host_problem: why plugin `name` (scan's info)
/// can't run on kiln-host with these native ports; None when it can
#[optimize(size)]
pub fn kiln_host_problem(name: &str, info: &Info, ports: &[Port]) -> Option<String> {
    if let Some(hosts) = &info.hosts
        && !hosts.iter().any(|h| h == "kiln-host")
    {
        return Some(format!("its plugin.json hosts lists {} only", hosts.join(", ")));
    }
    if info.hosts.is_none()
        && let Some((_, why)) = KLIPPY_ONLY.iter().find(|(n, _)| *n == name)
    {
        return Some(why.to_string());
    }
    if !info.module_dirs.is_empty() {
        let rel: Vec<String> = info.module_dirs.iter().map(|d| d[info.dir.len()..].trim_start_matches('/').to_string()).collect();
        return Some(format!("its module_dirs ({}) run on Python klippy only", rel.join(", ")));
    }
    let ext = pyos::join(&info.dir, "extras");
    if !isdir(&ext) {
        return None;
    }
    for (m, f) in extras_modules(&ext) {
        if !module_ok(&m) {
            continue;
        }
        let path = pyos::join(&ext, &f);
        let port = ports.iter().find(|p| p.0 == m);
        let is_dir = isdir(&path);
        let Some(port) = port.filter(|_| !is_dir) else {
            return Some(format!("extras/{f}{} has no port to kiln-host", if is_dir { "/" } else { "" }));
        };
        let sha = match read_bytes(&path, READ_LIMIT) {
            Ok(b) => sha256_hex(&b),
            Err(e) => return Some(format!("extras/{f}: {e}")),
        };
        if sha != port.2 {
            return Some(format!("extras/{f} is not the version kiln-host's port follows ({} {})", port.1, port.3));
        }
    }
    None
}
// ---- H1 end ----
// ---- R1 ----
// (the remote API: a plugin's remote commands checked against its plugin.json)
// ---- R1 end ----
// ---- D1 ----
// (the command wrap: [kiln_command_wrap CMD]'s config shape)
// ---- D1 end ----
// ---- Stage 8 end ----

/// A plugin module file against NATIVE_SHA256 (a module not listed
/// passes); Err: why it is refused
#[optimize(size)]
pub fn native_check(module: &str, path: &str) -> std::result::Result<(), String> {
    let Some((_, want)) = NATIVE_SHA256.iter().find(|(m, _)| *m == module) else {
        return Ok(());
    };
    let data = std::fs::read(path).map_err(|e| format!("{path}: {e}"))?;
    let got = sha256_hex(&data);
    if got == *want { Ok(()) } else { Err(format!("sha256 {got}, the port is of {want}")) }
}

/// hashlib.sha256(data).hexdigest()
#[optimize(size)]
pub fn sha256_hex(data: &[u8]) -> String {
    let mut h = Sha256::new();
    h.update(data);
    h.hexdigest()
}

/// ad5x_plugins.py PLUGIN_API_VERSION of this tree's klipper/common/extras: the
/// version when the paired klippy's ad5x_plugins.py can't be read
pub const PLUGIN_API_VERSION: &str = "1.29";
pub const CONFIG_DIR: &str = "/home/klipper/printer_data/config";
// ad5x_plugins.py SHIPPED_DIR, USER_DIR, FACTORY_CFG, IFS_KLIPPER_FLAG,
// PLUGINS_ROOT_DIR (before_config_read's defaults)
const SHIPPED_DIR: &str = "/usr/share/ad5x/plugins";
const USER_DIR: &str = "/data/ad5x/plugins";
const FACTORY_CFG: &str = "/usr/share/ad5x/config/ad5x.cfg";
const IFS_KLIPPER_FLAG: &str = "/run/ad5x/ifs-klipper";
const PLUGINS_ROOT_DIR: &str = "/data/ad5x/plugins-root";
const IFS_NOT_KLIPPER: &str = "drives the IFS, which needs the IFS on Klipper firmware, and the IFS didn't answer as Klipper at this boot: Kiln's IFS module runs it instead. To use the plugin: /data/ad5x/ifs-klipper.enable, then reboot (docs/ad5x/mcu-flashing.md)";
const MODULE_DIRS_MAX: usize = 8;
const MODULE_DIRS_KEPT: [&str; 4] = ["extras", "python", "moonraker", "root"];
pub const RESERVED_PREFIXES: [&str; 2] = ["ad5x_", "kiln_"];
/// KILN_OWNERS: Kiln's own repositories are kiln-* of these two GitHub
/// accounts (OFFICIAL_URL_PREFIXES, official_url); one name under both is
/// the same repository (kiln_repo)
pub const KILN_OWNERS: [&str; 2] = ["djvalic", "kilnos-labs"];
pub const ACTIVE_NAME: &str = "plugins-active.cfg";
const ACTIVE_HEADER: &str = "# The plugins Klipper loads (docs/plugins.md): plugins.cfg with the\n# enabled plugins that can't run left out, and why. Written from\n# plugins.cfg when Klipper starts and when plugins change; don't edit it,\n# edit plugins.cfg.\n";
pub const READ_LIMIT: usize = 1 << 20;
/// ROOT_HOOKS: the scripts a plugin's root/ folder may hold
pub const ROOT_HOOKS: [&str; 3] = ["install.sh", "update.sh", "uninstall.sh"];
/// PIN_GIT_KEY: the git config key a pinned INSTALL_PLUGIN sets
pub const PIN_GIT_KEY: &str = "kiln.pinned";
// ---- plugin API 1.23: probe plugins (Kiln aaa33ba0, be793847) ----
/// PROVIDES_API: "provides" and "saved_sections" are read only with this
/// requires_os or later
const PROVIDES_API: (u64, u64) = (1, 23);
/// PROVIDE_ROLES: what a plugin can take over from the printer's config:
/// the probe, and (Kiln PR #125, plugin API 1.29) the lanes (Moonraker's
/// lane_data: Kiln's kiln_lanes writes none while such a plugin is on);
/// at most one enabled plugin provides each
const PROVIDE_ROLES: [&str; 2] = ["probe", "lanes"];
/// ROLE_API: the requires_os each role needs; ROLE_NAMES: its name in
/// plan's reason
const ROLE_API: [(&str, (u64, u64)); 2] = [("probe", (1, 23)), ("lanes", (1, 29))];
const ROLE_NAMES: [(&str, &str); 2] = [("probe", "probe"), ("lanes", "filament lanes")];

#[optimize(size)]
fn role_of<T: Copy>(table: &[(&str, T)], role: &str) -> T {
    table.iter().find(|(r, _)| *r == role).map(|(_, v)| *v).expect("a PROVIDE_ROLES name")
}
/// PROBE_NAME: the probe slot, next to plugins-active.cfg (only on a
/// printer whose device.json names its stock probe file; not the AD5X)
pub const PROBE_NAME: &str = "probe-active.cfg";
const PROBE_HEADER: &str = "# The printer's probe (docs/plugin-api.md \"Probe plugins\"): Kiln's stock\n# probe file, or, when an enabled plugin provides the probe, that plugin\n# (its plugin.cfg, through plugins-active.cfg). Written by Kiln's plugin\n# manager when Klipper starts and when plugins change; don't edit it.\n";
/// PROBE_ALIASES: the probe hooks' old names, aliases in the probe slot
const PROBE_ALIASES: [(&str, &str); 2] = [("_PROBE_PRINT_START_BEGIN", "KILN_PROBE_PRINT_START"), ("_PROBE_HOME_AND_MESH", "KILN_PROBE_HOME_AND_MESH")];
/// PROBE_HOOKS: macros a probe plugin may define although they start with KILN_
const PROBE_HOOKS: [&str; 2] = ["kiln_probe_print_start", "kiln_probe_home_and_mesh"];
/// SAVED_SECTIONS_MAX: most saved_sections a plugin may name
const SAVED_SECTIONS_MAX: usize = 8;
/// SAVED_DIR_NAME: where a probe plugin's SAVE_CONFIG sections go while
/// it is off (next to plugins.cfg)
pub const SAVED_DIR_NAME: &str = ".kiln-saved";
/// AUTOSAVE_HEADER: Klipper's marker of the SAVE_CONFIG block
/// (configfile.py AUTOSAVE_HEADER)
pub const AUTOSAVE_HEADER: &str = "\n#*# <---------------------- SAVE_CONFIG ---------------------->\n#*# DO NOT EDIT THIS BLOCK OR BELOW. The contents are auto-generated.\n#*#\n";
/// PRINTER_CFG_LIMIT: most printer.cfg may hold for the plugin manager to edit it
pub const PRINTER_CFG_LIMIT: usize = 4 << 20;
/// NO_PROBE_SLOT: why a probe plugin can't run on a printer without a probe slot
pub const NO_PROBE_SLOT: &str = "provides the printer's probe, and this printer's config has no probe slot (docs/plugin-api.md \"Probe plugins\")";

thread_local! {
    /// kiln-host's runtime: the load writes plugins-active.cfg and the
    /// IFS pins' link (kiln-config-check only compares)
    static RUNTIME: Cell<bool> = const { Cell::new(false) };
}

/// The load does klippy's file writes (kiln-host); off: only compares
#[optimize(size)]
pub fn set_runtime(on: bool) {
    RUNTIME.with(|r| r.set(on));
}

#[optimize(size)]
fn runtime() -> bool {
    RUNTIME.with(|r| r.get())
}

/// ad5x_plugins.py NAME_RE ^[a-z0-9][a-z0-9_-]{0,47}$
#[optimize(size)]
pub fn name_ok(s: &str) -> bool {
    let b = s.as_bytes();
    !b.is_empty()
        && b.len() <= 48
        && (b[0].is_ascii_lowercase() || b[0].is_ascii_digit())
        && b[1..].iter().all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || *c == b'_' || *c == b'-')
}

/// MODULE_RE ^[A-Za-z][A-Za-z0-9_]*$
#[optimize(size)]
pub fn module_ok(s: &str) -> bool {
    let b = s.as_bytes();
    !b.is_empty() && b[0].is_ascii_alphabetic() && b[1..].iter().all(|c| c.is_ascii_alphanumeric() || *c == b'_')
}

// MODULE_DIR_PART_RE ^[A-Za-z0-9_][A-Za-z0-9_.-]*$
#[optimize(size)]
fn dir_part_ok(s: &str) -> bool {
    let b = s.as_bytes();
    !b.is_empty()
        && (b[0].is_ascii_alphanumeric() || b[0] == b'_')
        && b[1..].iter().all(|c| c.is_ascii_alphanumeric() || matches!(c, b'_' | b'.' | b'-'))
}

/// Python str.splitlines()
#[optimize(size)]
pub fn splitlines(s: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut it = s.chars().peekable();
    while let Some(c) = it.next() {
        match c {
            '\n' | '\x0b' | '\x0c' | '\x1c' | '\x1d' | '\x1e' | '\u{85}' | '\u{2028}' | '\u{2029}' => {
                out.push(std::mem::take(&mut cur));
            }
            '\r' => {
                if it.peek() == Some(&'\n') {
                    it.next();
                }
                out.push(std::mem::take(&mut cur));
            }
            c => cur.push(c),
        }
    }
    if !cur.is_empty() {
        out.push(cur);
    }
    out
}

/// read_regular's exceptions: FileNotFoundError, or another OSError or a
/// ValueError (not UTF-8) with its str()
#[derive(Debug, PartialEq)]
pub enum ReadErr {
    NotFound(String),
    Other(String),
}

impl ReadErr {
    /// str(e)
    #[optimize(size)]
    pub fn text(&self) -> &str {
        match self {
            ReadErr::NotFound(t) | ReadErr::Other(t) => t,
        }
    }
}

/// ad5x_plugins.py read_regular: the text of a regular file, at most
/// `limit` bytes, opened without blocking (a FIFO doesn't wait) and
/// checked on the open file
#[optimize(size)]
pub fn read_regular(path: &str, limit: usize) -> std::result::Result<String, ReadErr> {
    use std::io::Read;
    use std::os::unix::fs::OpenOptionsExt;
    let f = std::fs::OpenOptions::new().read(true).custom_flags(libc::O_NONBLOCK).open(path);
    let mut f = match f {
        Ok(f) => f,
        Err(e) if e.raw_os_error() == Some(libc::ENOENT) => return Err(ReadErr::NotFound(kiln_py::os_error(&e, path))),
        Err(e) => return Err(ReadErr::Other(kiln_py::os_error(&e, path))),
    };
    let md = f.metadata().map_err(|e| ReadErr::Other(kiln_py::os_error0(&e)))?;
    if !md.file_type().is_file() {
        return Err(ReadErr::Other("not a regular file".into()));
    }
    let mut data = Vec::new();
    // os.read in chunks of at most 64 KiB until limit or EOF
    while data.len() < limit {
        let mut buf = vec![0u8; (1usize << 16).min(limit - data.len())];
        let n = f.read(&mut buf).map_err(|e| ReadErr::Other(kiln_py::os_error0(&e)))?;
        if n == 0 {
            break;
        }
        data.extend_from_slice(&buf[..n]);
    }
    crate::pyjson::decode_utf8(&data).map_err(ReadErr::Other)
}

/// parse_version: '1.2' -> (1, 2)
#[optimize(size)]
pub fn parse_version(t: &str) -> Option<(u64, u64)> {
    let t = py::strip(t);
    let (a, b) = t.split_once('.')?;
    // \d is any Unicode digit in Python's re: ASCII only here (versions)
    if a.is_empty() || b.is_empty() || !a.bytes().all(|c| c.is_ascii_digit()) || !b.bytes().all(|c| c.is_ascii_digit()) {
        return None;
    }
    Some((a.parse().ok()?, b.parse().ok()?))
}

/// ad5x_plugins.py's `PLUGIN_API_VERSION = "X.Y"` line in a klippy's
/// source: the API the paired Kiln offers (1.13 on the v1.2 line), which
/// kiln-host reports and checks plugins against. None: no such line, or
/// not a plain string literal.
#[optimize(size)]
pub fn parse_plugin_api_version(src: &str) -> Option<String> {
    for line in src.lines() {
        let Some(rest) = line.strip_prefix("PLUGIN_API_VERSION") else { continue };
        let Some(v) = rest.trim_start().strip_prefix('=') else { continue };
        let v = v.split('#').next().unwrap_or("").trim();
        let q = v.chars().next().filter(|c| *c == '"' || *c == '\'')?;
        let inner = v.strip_prefix(q)?.strip_suffix(q)?;
        if inner.contains(['"', '\'', '\\']) {
            return None;
        }
        return Some(inner.to_string());
    }
    None
}

static API_VERSION: std::sync::OnceLock<String> = std::sync::OnceLock::new();

#[optimize(size)]
fn read_api_version(klippy_dir: &str) -> String {
    std::fs::read_to_string(format!("{klippy_dir}/extras/ad5x_plugins.py"))
        .ok()
        .and_then(|s| parse_plugin_api_version(&s))
        .unwrap_or_else(|| PLUGIN_API_VERSION.to_string())
}

/// Read the plugin API version from `KLIPPY_DIR/extras/ad5x_plugins.py`
/// once (AD5XPlugins' load calls it with heaters::klippy_dir; later calls
/// keep the first value)
#[optimize(size)]
pub fn init_plugin_api_version(klippy_dir: &str) {
    API_VERSION.get_or_init(|| read_api_version(klippy_dir));
}

/// ad5x_plugins.PLUGIN_API_VERSION of the paired klippy (as mcu.py's
/// TRSYNC_TIMEOUT: endstop::trsync_timeout): read once from
/// KLIPPY_DIR/extras/ad5x_plugins.py ($KILN_KLIPPY_DIR, else the oracle
/// sandbox's /opt/klipper/klippy, when nothing called
/// init_plugin_api_version first); PLUGIN_API_VERSION when the file or
/// the line isn't there
#[optimize(size)]
pub fn plugin_api_version() -> &'static str {
    API_VERSION.get_or_init(|| {
        let d = std::env::var("KILN_KLIPPY_DIR").unwrap_or_else(|_| "/opt/klipper/klippy".into());
        read_api_version(&d)
    })
}

/// api_compatible: same major version, offered minor at least the
/// required one; no requirement: compatible (offered: the paired klippy's
/// version)
#[optimize(size)]
pub fn api_compatible(required: &str) -> bool {
    api_compatible_with(required, plugin_api_version())
}

/// api_compatible(required, offered)
#[optimize(size)]
pub fn api_compatible_with(required: &str, offered: &str) -> bool {
    if required.is_empty() {
        return true;
    }
    match (parse_version(required), parse_version(offered)) {
        (Some(r), Some(h)) => r.0 == h.0 && r.1 <= h.1,
        _ => false,
    }
}

/// One plugin as read_metadata and scan describe it (the dict's keys)
#[derive(Clone, Debug, Default)]
pub struct Info {
    /// the plugin's name (its folder)
    pub name: String,
    pub description: String,
    pub version: String,
    pub author: String,
    pub url: String,
    pub requires_os: String,
    pub requires: Vec<String>,
    pub conflicts: Vec<String>,
    pub owns_ifs: bool,
    /// plugin.json module_dirs (relative); after scan: absolute
    pub module_dirs: Vec<String>,
    pub error: Option<String>,
    pub dir: String,
    /// "shipped" or "user"
    pub source: String,
    pub official: bool,
    pub compatible: bool,
    pub extras: bool,
    pub moonraker: bool,
    pub python: bool,
    pub components: bool,
    pub root: bool,
    pub root_installed: bool,
    pub pinned: bool,
    /// plugin API 1.17: installed pinned and the catalog names another
    /// commit (UPDATE_PLUGIN moves it there)
    pub update: bool,
    /// plugin API 1.17: head_commit of a user install ('' for shipped)
    pub commit: String,
    // ---- H1 ----
    /// plugin.json hosts (parse_hosts; None: the default rules)
    pub hosts: Option<Vec<String>>,
    // ---- H1 end ----
    /// plugin API 1.22: the effective declaration (declaration) and where
    /// it comes from ("catalog", "plugin", None)
    pub devices: Option<Vec<String>>,
    pub hardware: Option<Needs>,
    pub parts: Option<Parts>,
    pub declared_by: Option<String>,
    /// written for the rules before 1.22 and not tagged by the catalog
    pub legacy: bool,
    /// it names its printers or its hardware
    pub declared: bool,
    /// on this printer: the group (sort_plugin), the confirmation it
    /// needs ('', 'undeclared', 'other'), the key of this copy and whether
    /// the owner confirmed it, why it can't run (gate_reason), the parts
    /// that load (parts_on)
    pub sort: Sort,
    pub confirm: String,
    pub confirm_key: String,
    pub confirmed: bool,
    pub blocked: Option<String>,
    pub parts_on: Vec<String>,
    /// plugin API 1.23: what it takes over from the printer's config
    /// (sorted, each once) and its SAVE_CONFIG sections (only with provides)
    pub provides: Vec<String>,
    pub saved_sections: Vec<String>,
}

/// str() of a JSON value as Python has it after json.loads
#[optimize(size)]
fn json_str(v: &Json) -> String {
    match v {
        Json::String(s) => s.clone(),
        Json::Bool(true) => "True".into(),
        Json::Bool(false) => "False".into(),
        Json::Null => "None".into(),
        Json::Number(n) if n.is_f64() => py::float_repr(n.as_f64().unwrap_or(0.)),
        Json::Number(n) => n.to_string(),
        Json::Array(a) => format!("[{}]", a.iter().map(json_repr).collect::<Vec<_>>().join(", ")),
        Json::Object(o) => format!("{{{}}}", o.iter().map(|(k, v)| format!("{}: {}", py::repr_str(k), json_repr(v))).collect::<Vec<_>>().join(", ")),
    }
}

/// repr() of a JSON value as Python has it after json.loads
#[optimize(size)]
fn json_repr(v: &Json) -> String {
    match v {
        Json::String(s) => py::repr_str(s),
        other => json_str(other),
    }
}

/// Python's truth value of a JSON value (`x or default`)
#[optimize(size)]
fn json_truthy(v: &Json) -> bool {
    match v {
        Json::Null => false,
        Json::Bool(b) => *b,
        Json::Number(n) => n.as_f64().is_some_and(|f| f != 0.),
        Json::String(s) => !s.is_empty(),
        Json::Array(a) => !a.is_empty(),
        Json::Object(o) => !o.is_empty(),
    }
}

/// ad5x_plugins.py read_metadata
#[optimize(size)]
pub fn read_metadata(plugin_dir: &str, name: &str) -> Info {
    let mut meta = Info { name: name.to_string(), ..Info::default() };
    let path = pyos::join(plugin_dir, "plugin.json");
    let data: Json = match read_regular(&path, READ_LIMIT) {
        Err(ReadErr::NotFound(_)) => {
            meta.error = Some("no plugin.json".into());
            return meta;
        }
        Err(ReadErr::Other(e)) => {
            meta.error = Some(format!("plugin.json: {e}"));
            return meta;
        }
        Ok(text) => match crate::pyjson::loads(&text) {
            Ok(d) if d.is_object() => d,
            Ok(_) => {
                meta.error = Some("plugin.json: not a JSON object".into());
                return meta;
            }
            Err(e) => {
                meta.error = Some(format!("plugin.json: {e}"));
                return meta;
            }
        },
    };
    let get = |k: &str| data.get(k).filter(|v| !v.is_null());
    for (key, slot) in [
        ("description", &mut meta.description),
        ("version", &mut meta.version),
        ("author", &mut meta.author),
        ("url", &mut meta.url),
        ("requires_os", &mut meta.requires_os),
    ] {
        if let Some(v) = get(key) {
            *slot = json_str(v);
        }
    }
    for key in ["requires", "conflicts"] {
        // data.get(key) or []
        let vals: Vec<String> = match data.get(key).filter(|v| json_truthy(v)) {
            Some(Json::String(s)) => s.split(',').map(|v| py::strip(v).to_string()).collect(),
            Some(Json::Array(a)) => a.iter().map(json_str).collect(),
            Some(Json::Object(o)) => o.keys().cloned().collect(),
            _ => Vec::new(),
        };
        let vals: Vec<String> = vals.iter().map(|v| py::strip(v).to_lowercase()).filter(|v| !v.is_empty()).collect();
        if key == "requires" {
            meta.requires = vals;
        } else {
            meta.conflicts = vals;
        }
    }
    meta.owns_ifs = data.get("owns_ifs") == Some(&Json::Bool(true));
    meta.hosts = parse_hosts(data.get("hosts"));
    let (dirs, dirs_error) = parse_module_dirs(data.get("module_dirs"));
    meta.module_dirs = dirs;
    match data.get("name") {
        Some(n) if !n.is_null() && n.as_str() != Some(name) => {
            meta.error = Some(format!("plugin.json name '{}' differs from the directory", json_str(n)));
        }
        _ => {
            if !meta.requires_os.is_empty() && parse_version(&meta.requires_os).is_none() {
                meta.error = Some(format!("requires_os '{}' is not major.minor", meta.requires_os));
            } else if let Some(e) = dirs_error {
                meta.error = Some(format!("plugin.json: module_dirs: {e}"));
            }
        }
    }
    // plugin API 1.22: which printers; a legacy plugin's fields are not
    // read (an older Kiln OS doesn't either), and a bad one is no error
    if !is_legacy(&meta.requires_os) {
        let d = declare_fields(&data);
        let first = |key: &str, err: Option<String>, meta: &mut Info| {
            if let Some(e) = err
                && meta.error.is_none()
            {
                meta.error = Some(format!("plugin.json: {key}: {e}"));
            }
        };
        meta.devices = d.devices.0;
        first("devices", d.devices.1, &mut meta);
        meta.hardware = d.hardware.0;
        first("hardware", d.hardware.1, &mut meta);
        meta.parts = d.parts.0;
        first("parts", d.parts.1, &mut meta);
    }
    // plugin API 1.23: what it takes over from the printer's config (an
    // older requires_os: not read, as an older Kiln OS doesn't)
    let req = parse_version(&meta.requires_os);
    if req.is_some_and(|r| r >= PROVIDES_API) {
        let (provides, err) = parse_provides(data.get("provides"), req);
        meta.provides = provides;
        if let Some(e) = err
            && meta.error.is_none()
        {
            meta.error = Some(format!("plugin.json: provides: {e}"));
        }
        let (saved, err) = parse_saved_sections(data.get("saved_sections"), &meta.provides, &pyos::join(plugin_dir, "plugin.cfg"));
        meta.saved_sections = saved;
        if let Some(e) = err
            && meta.error.is_none()
        {
            meta.error = Some(format!("plugin.json: saved_sections: {e}"));
        }
    }
    meta
}

/// ad5x_plugins.py section_key: a section's name as Klipper compares it
/// (lower case, one space between words)
#[optimize(size)]
pub fn section_key(name: &str) -> String {
    words_joined(name).to_lowercase()
}

/// " ".join(s.split())
#[optimize(size)]
fn words_joined(s: &str) -> String {
    s.split(py::isspace).filter(|w| !w.is_empty()).collect::<Vec<_>>().join(" ")
}

/// [a-z0-9_] under re.I on a str: ASCII letters, digits and _, and the
/// four non-ASCII letters whose case folds into a-z (İ ı ſ K)
#[optimize(size)]
fn word_char_i(c: char) -> bool {
    c.is_ascii_alphanumeric() || c == '_' || matches!(c, '\u{130}' | '\u{131}' | '\u{17f}' | '\u{212a}')
}

/// SAVED_SECTION_RE: ^[a-z0-9_]+( [a-z0-9_.-]+)?$ with re.I
#[optimize(size)]
fn saved_section_ok(s: &str) -> bool {
    let (a, b) = match s.split_once(' ') {
        Some((a, b)) => (a, Some(b)),
        None => (s, None),
    };
    !a.is_empty() && a.chars().all(word_char_i) && b.is_none_or(|b| !b.is_empty() && b.chars().all(|c| word_char_i(c) || c == '.' || c == '-'))
}

/// ad5x_plugins.py parse_saved_sections: (names, error); only with
/// provides, each a section of the plugin's own plugin.cfg
#[optimize(size)]
pub fn parse_saved_sections(val: Option<&Json>, provides: &[String], cfg_path: &str) -> (Vec<String>, Option<String>) {
    let Some(val) = val.filter(|v| !v.is_null()) else { return (Vec::new(), None) };
    let list: Vec<&str> = match val.as_array() {
        Some(a) if !a.is_empty() && a.iter().all(Json::is_string) => a.iter().map(|v| v.as_str().unwrap()).collect(),
        _ => return (Vec::new(), Some("a list of section names".into())),
    };
    if provides.is_empty() {
        return (Vec::new(), Some("only with provides".into()));
    }
    if list.len() > SAVED_SECTIONS_MAX {
        return (Vec::new(), Some(format!("at most {SAVED_SECTIONS_MAX}")));
    }
    let bad: Vec<&str> = list.iter().copied().filter(|v| !saved_section_ok(&words_joined(v))).collect();
    if !bad.is_empty() {
        return (Vec::new(), Some(format!("not a section name: {}", bad.join(", "))));
    }
    let own: Vec<String> = cfg_sections(cfg_path).iter().map(|s| section_key(s)).collect();
    let other: Vec<&str> = list.iter().copied().filter(|v| !own.contains(&section_key(v))).collect();
    if !other.is_empty() {
        return (Vec::new(), Some(format!("not a section of its plugin.cfg: {}", other.join(", "))));
    }
    let mut out = Vec::new();
    let mut seen = Vec::new();
    for v in list {
        let k = section_key(v);
        if !seen.contains(&k) {
            seen.push(k);
            out.push(words_joined(v));
        }
    }
    (out, None)
}

/// ad5x_plugins.py parse_provides: (roles, error); req, the plugin's
/// requires_os: a role newer than it is an error (PR #125)
#[optimize(size)]
pub fn parse_provides(val: Option<&Json>, req: Option<(u64, u64)>) -> (Vec<String>, Option<String>) {
    let Some(val) = val.filter(|v| !v.is_null()) else { return (Vec::new(), None) };
    let list: Vec<&str> = match val.as_array() {
        Some(a) if a.iter().all(Json::is_string) => a.iter().map(|v| v.as_str().unwrap()).collect(),
        _ => return (Vec::new(), Some("a list of names".into())),
    };
    let unknown: Vec<&str> = list.iter().copied().filter(|v| !PROVIDE_ROLES.contains(v)).collect();
    if !unknown.is_empty() {
        return (Vec::new(), Some(format!("unknown {} (this system knows {})", unknown.join(", "), PROVIDE_ROLES.join(", "))));
    }
    if let Some(req) = req
        && let Some(v) = list.iter().find(|v| role_of(&ROLE_API, v) > req)
    {
        let (major, minor) = role_of(&ROLE_API, v);
        return (Vec::new(), Some(format!("{v} needs requires_os {major}.{minor} or later")));
    }
    // sorted(set(val))
    let mut out: Vec<String> = list.iter().map(|s| s.to_string()).collect();
    kiln_py::sort(&mut out);
    out.dedup();
    (out, None)
}

// ad5x_plugins.py parse_module_dirs
#[optimize(size)]
fn parse_module_dirs(val: Option<&Json>) -> (Vec<String>, Option<String>) {
    let Some(val) = val.filter(|v| !v.is_null()) else { return (Vec::new(), None) };
    let Some(list) = val.as_array().filter(|a| a.iter().all(Json::is_string)) else {
        return (Vec::new(), Some("must be a list of folder names".into()));
    };
    if list.len() > MODULE_DIRS_MAX {
        return (Vec::new(), Some(format!("at most {MODULE_DIRS_MAX} folders")));
    }
    let mut out = Vec::new();
    for v in list {
        let v = v.as_str().unwrap();
        let parts: Vec<&str> = v.split('/').filter(|p| !p.is_empty() && *p != ".").collect();
        if v.starts_with('/') || parts.is_empty() || !parts.iter().all(|p| dir_part_ok(p)) {
            return (Vec::new(), Some(format!("'{v}' is not a folder inside the plugin")));
        }
        if MODULE_DIRS_KEPT.contains(&parts[0]) {
            return (Vec::new(), Some(format!("'{v}': {}/ has its own use in a plugin", parts[0])));
        }
        let rel = parts.join("/");
        if !out.contains(&rel) {
            out.push(rel);
        }
    }
    (out, None)
}

/// os.path.realpath
#[optimize(size)]
pub fn realpath(p: &str) -> String {
    std::fs::canonicalize(p).map(|r| r.to_string_lossy().into_owned()).unwrap_or_else(|_| pyos::abspath(p))
}

/// ad5x_plugins.py inside
#[optimize(size)]
pub fn inside(path: &str, base: &str) -> bool {
    let (real, top) = (realpath(path), realpath(base));
    real == top || real.starts_with(&format!("{}/", top.trim_end_matches('/')))
}

/// os.path.isfile
#[optimize(size)]
pub fn isfile(p: &str) -> bool {
    Path::new(p).is_file()
}

/// os.path.isdir
#[optimize(size)]
pub fn isdir(p: &str) -> bool {
    Path::new(p).is_dir()
}

/// sorted(os.listdir(d)); None when it can't be listed
#[optimize(size)]
pub fn listdir_sorted(d: &str) -> Option<Vec<String>> {
    let rd = std::fs::read_dir(d).ok()?;
    let mut v: Vec<String> = rd.flatten().map(|e| e.file_name().to_string_lossy().into_owned()).collect();
    kiln_py::sort(&mut v);
    Some(v)
}

/// ad5x_plugins.py extras_modules: (module, file name)
#[optimize(size)]
pub fn extras_modules(ext_dir: &str) -> Vec<(String, String)> {
    let mut out = Vec::new();
    for f in listdir_sorted(ext_dir).unwrap_or_default() {
        let path = pyos::join(ext_dir, &f);
        if f.ends_with(".py") && isfile(&path) {
            out.push((f[..f.len() - 3].to_string(), f.clone()));
        } else if isfile(&pyos::join(&path, "__init__.py")) {
            out.push((f.clone(), f.clone()));
        }
    }
    out
}

/// ad5x_plugins.py _module_names
#[optimize(size)]
pub fn module_names(d: &str) -> Vec<String> {
    let mut out = Vec::new();
    for f in listdir_sorted(d).unwrap_or_default() {
        if f.ends_with(".py") && module_ok(&f[..f.len() - 3]) {
            out.push(f[..f.len() - 3].to_string());
        } else if module_ok(&f) && isfile(&pyos::join(&pyos::join(d, &f), "__init__.py")) {
            out.push(f);
        }
    }
    out
}

/// A plugin.cfg's text as Klipper's parser gets it, parsed
#[optimize(size)]
fn parse_cfg(path: &str) -> std::result::Result<RawConfigParser, String> {
    let text = match read_regular(path, READ_LIMIT) {
        Ok(t) => t,
        Err(e) => return Err(format!("plugin.cfg: {}", e.text())),
    };
    let text: Vec<&str> = text.split('\n').map(|l| l.split('#').next().unwrap_or("")).collect();
    let mut parser = RawConfigParser::new();
    parser.read_string(&text.join("\n"), path).map_err(|e| e.0)?;
    Ok(parser)
}

// ad5x_plugins.py cfg_error
#[optimize(size)]
fn cfg_error(path: &str) -> Option<String> {
    match parse_cfg(path) {
        Ok(_) => None,
        Err(e) if e.starts_with("plugin.cfg: ") => Some(e),
        Err(e) => {
            let joined: String = e.split(py::isspace).filter(|s| !s.is_empty()).collect::<Vec<_>>().join(" ");
            Some(format!("plugin.cfg doesn't parse: {}", joined.chars().take(200).collect::<String>()))
        }
    }
}

/// ad5x_plugins.py _cfg_sections
#[optimize(size)]
pub fn cfg_sections(path: &str) -> Vec<String> {
    match parse_cfg(path) {
        Ok(p) => p.sections().into_iter().filter(|s| !s.starts_with("include ")).collect(),
        Err(_) => Vec::new(),
    }
}

/// One entry of read_catalog (the dict's keys in order)
#[derive(Clone, Debug, Default)]
pub struct CatalogEntry {
    pub title: String,
    pub description: String,
    pub url: String,
    pub requires_os: String,
    pub author: String,
    pub commit: String,
    pub community: bool,
    /// where the repository was before it moved or was renamed
    /// (UPDATE_PLUGIN moves a pinned install's origin from one of them to
    /// url); not in printer.ad5x_plugins
    pub old_urls: Vec<String>,
    /// plugin API 1.22: Kiln's tags for the plugin (a malformed one left
    /// out), which win over its plugin.json for a catalog install
    pub devices: Option<Vec<String>>,
    pub hardware: Option<Needs>,
    pub parts: Option<Parts>,
}

/// CATALOG_FILE: the catalog the image carries
pub const CATALOG_FILE: &str = "/usr/share/ad5x/plugin-catalog.json";
/// CATALOG_DOWNLOAD: where UPDATE_PLUGIN_CATALOG keeps a fetched catalog
/// (plugin API 1.17, docs/plugins.md "Plugin list updates")
pub const CATALOG_DOWNLOAD: &str = "/home/klipper/printer_data/kiln-catalog/plugin-catalog.json";
/// CATALOG_KEY_FILE: the public key a fetched catalog is checked with
pub const CATALOG_KEY_FILE: &str = "/usr/share/ad5x/catalog-key.json";

/// CATALOG_URL.format(line=line)
#[optimize(size)]
pub fn catalog_url(line: &str) -> String {
    format!("https://raw.githubusercontent.com/kilnos-labs/kiln-catalog/main/{line}.json")
}

/// read_catalog's and catalog_info's download=None: CATALOG_DOWNLOAD for
/// the image's catalog, none ('') for any other path (tests)
#[optimize(size)]
pub fn resolve_download(path: &str, download: Option<&str>) -> String {
    match download {
        Some(d) => d.to_string(),
        None if path == CATALOG_FILE => CATALOG_DOWNLOAD.to_string(),
        None => String::new(),
    }
}

/// COMMIT_RE.match: ^[0-9a-f]{40}$ (`$` also before a final "\n")
#[optimize(size)]
pub fn commit_ok(s: &str) -> bool {
    kiln_py::text::re_match_to_end(s, |t| t.len() == 40 && t.bytes().all(|c| c.is_ascii_digit() || (b'a'..=b'f').contains(&c)))
}

/// OS_LINE_RE.match: ^\d+\.\d+$ (\d any Unicode decimal digit)
#[optimize(size)]
fn os_line_ok(s: &str) -> bool {
    let digits = |t: &str| !t.is_empty() && t.chars().all(kiln_py::text::is_re_digit);
    kiln_py::text::re_match_to_end(s, |t| t.split_once('.').is_some_and(|(a, b)| digits(a) && digits(b)))
}

/// open(path) + json.load: None when it can't be read or isn't JSON
#[optimize(size)]
fn load_json_file(path: &str) -> Option<Json> {
    let text = std::fs::read_to_string(path).ok()?;
    crate::pyjson::loads(&text).ok()
}

/// ad5x_plugins.py catalog_meta: (os_line, serial) of a catalog file;
/// (None, 0) when it can't be read or has none. A serial is a JSON int
/// (not a bool, not a float) of at least 0. pyjson gives an int beyond
/// i64 as a string: such a serial counts as 0 here (Python keeps it).
#[optimize(size)]
pub fn catalog_meta(path: &str) -> (Option<String>, i64) {
    let Some(data) = load_json_file(path) else { return (None, 0) };
    if !data.is_object() {
        return (None, 0);
    }
    let line = data.get("os_line").and_then(Json::as_str).filter(|l| os_line_ok(l)).map(str::to_string);
    let serial = match data.get("serial") {
        Some(Json::Number(n)) if !n.is_f64() => n.as_i64().filter(|s| *s >= 0).unwrap_or(0),
        _ => 0,
    };
    (line, serial)
}

/// ad5x_plugins.py effective_catalog: the catalog file to use, download
/// when it is for the image's os_line, has a higher serial and offers
/// plugins; else image
#[optimize(size)]
pub fn effective_catalog(image: &str, download: &str) -> String {
    if download.is_empty() {
        return image.to_string();
    }
    let (line, serial) = catalog_meta(image);
    let (dline, dserial) = catalog_meta(download);
    if line.is_some() && dline == line && dserial > serial && !read_catalog_file(download).is_empty() {
        return download.to_string();
    }
    image.to_string()
}

/// ad5x_plugins.py catalog_info: printer.ad5x_plugins.catalog_info
#[derive(Clone, Debug, PartialEq)]
pub struct CatalogInfo {
    /// "image" or "download"
    pub source: String,
    pub os_line: String,
    pub serial: i64,
    /// what UPDATE_PLUGIN_CATALOG fetches ('' without the image's os_line)
    pub url: String,
}

/// ad5x_plugins.py catalog_info(image, download)
#[optimize(size)]
pub fn catalog_info(image: &str, download: Option<&str>) -> CatalogInfo {
    let download = resolve_download(image, download);
    let used = effective_catalog(image, &download);
    let (line, serial) = catalog_meta(&used);
    let image_line = catalog_meta(image).0;
    CatalogInfo {
        source: if used != image { "download" } else { "image" }.into(),
        os_line: line.unwrap_or_default(),
        serial,
        url: image_line.map(|l| catalog_url(&l)).unwrap_or_default(),
    }
}

/// ad5x_plugins.py head_commit: the commit a git install has checked
/// out, read from .git (HEAD, a loose ref, packed-refs; no git); '' when
/// it can't be told
#[optimize(size)]
pub fn head_commit(plugin_dir: &str) -> String {
    let git = pyos::join(plugin_dir, ".git");
    let Ok(head) = read_regular(&pyos::join(&git, "HEAD"), READ_LIMIT) else { return String::new() };
    let head = py::strip(&head);
    if commit_ok(head) {
        return head.to_string();
    }
    let Some(r) = head.strip_prefix("ref: refs/") else { return String::new() };
    // head[5:]: "refs/..."
    let rf = format!("refs/{r}");
    // os.path.join(git, *ref.split('/'))
    let path = rf.split('/').fold(git.clone(), |acc, part| pyos::join(&acc, part));
    if let Ok(v) = read_regular(&path, READ_LIMIT) {
        let v = py::strip(&v);
        return if commit_ok(v) { v.to_string() } else { String::new() };
    }
    if let Ok(text) = read_regular(&pyos::join(&git, "packed-refs"), READ_LIMIT) {
        for line in splitlines(&text) {
            let parts: Vec<&str> = line.split(py::isspace).filter(|s| !s.is_empty()).collect();
            if parts.len() == 2 && parts[1] == rf && commit_ok(parts[0]) {
                return parts[0].to_string();
            }
        }
    }
    String::new()
}

/// ad5x_plugins.py read_catalog: name -> entry of the valid entries
/// (https git URLs; file:// for tests; commit, when given, 40 hex digits;
/// old_urls: only the https/file:// ones). download (plugin API 1.17): a
/// fetched catalog used instead of path when it is newer
/// (effective_catalog); None: CATALOG_DOWNLOAD for the image's catalog,
/// none for any other path, Some("") none.
#[optimize(size)]
pub fn read_catalog(path: &str, download: Option<&str>) -> OrderedMap<CatalogEntry> {
    let download = resolve_download(path, download);
    read_catalog_file(&effective_catalog(path, &download))
}

// read_catalog of one file (read_catalog(path, ''))
#[optimize(size)]
fn read_catalog_file(path: &str) -> OrderedMap<CatalogEntry> {
    let mut out = OrderedMap::new();
    // open(path) + json.load: a missing or undecodable file is empty
    let Some(data) = load_json_file(path) else { return out };
    let Some(entries) = data.get("plugins").and_then(Json::as_array) else { return out };
    for p in entries {
        if !p.is_object() {
            continue;
        }
        let (Some(name), Some(url)) = (p.get("name").and_then(Json::as_str), p.get("url").and_then(Json::as_str)) else { continue };
        // p.get('commit') or ''
        let commit = match p.get("commit") {
            Some(v) if json_truthy(v) => match v.as_str() {
                Some(s) => s,
                None => continue,
            },
            _ => "",
        };
        if !name_ok(name) || !(url.starts_with("https://") || url.starts_with("file://")) || !(commit.is_empty() || commit_ok(commit)) {
            continue;
        }
        // str(p.get(k) or default)
        let field = |k: &str, d: &str| p.get(k).filter(|v| json_truthy(v)).map(json_str).unwrap_or_else(|| d.to_string());
        let decl = declare_fields(p);
        out.insert(
            name,
            CatalogEntry {
                title: field("title", name),
                description: field("description", ""),
                url: url.to_string(),
                requires_os: field("requires_os", ""),
                author: field("author", ""),
                commit: commit.to_string(),
                community: !official_url(url),
                old_urls: old_urls(p.get("old_urls")),
                devices: decl.devices.0,
                hardware: decl.hardware.0,
                parts: decl.parts.0,
            },
        );
    }
    out
}

/// ad5x_plugins.py old_urls: a catalog entry's old_urls, the https
/// (file:// for tests) URLs of a list, anything else left out
#[optimize(size)]
pub fn old_urls(value: Option<&Json>) -> Vec<String> {
    let Some(list) = value.and_then(Json::as_array) else { return Vec::new() };
    list.iter()
        .filter_map(Json::as_str)
        .filter(|u| (u.starts_with("https://") || u.starts_with("file://")) && !u.contains('\n'))
        .map(str::to_string)
        .collect()
}

/// ad5x_plugins.py is_official
#[optimize(size)]
pub fn is_official(name: &str, source: &str, catalog: &OrderedMap<CatalogEntry>) -> bool {
    source == "shipped" || catalog.get(name).is_some_and(|e| official_url(&e.url))
}

/// ad5x_plugins.py cfg_files: plugin.cfg, then the given parts (plugin
/// API 1.22, file names inside the plugin)
#[optimize(size)]
pub fn cfg_files(plugin_dir: &str, parts: &[String]) -> Vec<String> {
    let mut out = vec![pyos::join(plugin_dir, "plugin.cfg")];
    out.extend(parts.iter().map(|f| pyos::join(plugin_dir, f)));
    out
}

/// ad5x_plugins.py parts_cfg_error: cfg_error of each part file there is
/// (sorted), the error naming the part; None when all parse
#[optimize(size)]
fn parts_cfg_error(plugin_dir: &str, parts: &[String]) -> Option<String> {
    let mut names: Vec<&String> = parts.iter().collect();
    kiln_py::sort(&mut names);
    for f in names {
        let path = pyos::join(plugin_dir, f);
        if !isfile(&path) {
            continue;
        }
        if let Some(err) = cfg_error(&path) {
            return Some(err.replacen("plugin.cfg", f, 1));
        }
    }
    None
}

/// The part file names of a plugin.json's parts, sorted (sorted(parts))
#[optimize(size)]
fn part_names(parts: Option<&Parts>) -> Vec<String> {
    let mut out: Vec<String> = parts.map(|p| p.iter().map(|(f, _)| f.clone()).collect()).unwrap_or_default();
    kiln_py::sort(&mut out);
    out
}

// ad5x_plugins.py reserved_names; probe: the plugin provides the probe
// (plugin API 1.23), its hook macros (PROBE_HOOKS) are fine; parts: its
// part files (plugin API 1.22), checked as plugin.cfg is
#[optimize(size)]
fn reserved_names(plugin_dir: &str, probe: bool, parts: &[String]) -> Vec<String> {
    let reserved = |s: &str| RESERVED_PREFIXES.iter().any(|p| s.to_lowercase().starts_with(p));
    let mut out = Vec::new();
    let meta = read_metadata(plugin_dir, &pyos::split(plugin_dir).1);
    let mut exts = vec![pyos::join(plugin_dir, "extras")];
    exts.extend(meta.module_dirs.iter().map(|d| pyos::join(plugin_dir, d)));
    for ext in exts {
        if isdir(&ext) {
            let rel = ext[plugin_dir.len()..].trim_start_matches('/').to_string();
            for (m, f) in extras_modules(&ext) {
                if module_ok(&m) && reserved(&m) {
                    out.push(format!("{rel}/{f}"));
                }
            }
        }
    }
    let comps = pyos::join(plugin_dir, "moonraker/components");
    for m in module_names(&comps) {
        if reserved(&m) {
            let f = if isfile(&pyos::join(&comps, &format!("{m}.py"))) { format!("{m}.py") } else { m.clone() };
            out.push(format!("moonraker/components/{f}"));
        }
    }
    let labels = std::iter::once("plugin.cfg").chain(parts.iter().map(String::as_str));
    for (label, path) in labels.zip(cfg_files(plugin_dir, parts)) {
        for sec in cfg_sections(&path) {
            let words: Vec<&str> = sec.split(py::isspace).filter(|s| !s.is_empty()).collect();
            let mut name = words.first().map(|w| w.to_lowercase()).unwrap_or_default();
            if name == "gcode_macro" && words.len() > 1 {
                name = words[1].to_lowercase().trim_start_matches('_').to_string();
                if probe && PROBE_HOOKS.contains(&words[1].to_lowercase().as_str()) {
                    continue;
                }
            }
            if reserved(&name) {
                out.push(format!("{label} [{sec}]"));
            }
        }
    }
    out
}

/// ad5x_plugins.py has_root: root/install.sh, update.sh or uninstall.sh
#[optimize(size)]
pub fn has_root(plugin_dir: &str) -> bool {
    ROOT_HOOKS.iter().any(|h| isfile(&pyos::join(&pyos::join(plugin_dir, "root"), h)))
}

/// ad5x_plugins.py is_pinned: PIN_GIT_KEY in the plugin's .git/config
#[optimize(size)]
pub fn is_pinned(plugin_dir: &str) -> bool {
    let Ok(text) = read_regular(&pyos::join(plugin_dir, ".git/config"), READ_LIMIT) else { return false };
    let (section, key) = PIN_GIT_KEY.split_once('.').unwrap();
    let mut inside = false;
    for line in splitlines(&text) {
        let line = py::strip(&line);
        if line.starts_with('[') {
            inside = line.to_lowercase() == format!("[{section}]");
        } else if inside && let Some((k, v)) = line.split_once('=') {
            if py::strip(k).to_lowercase() == key && py::strip(v).to_lowercase() == "true" {
                return true;
            }
        }
    }
    false
}

// ---- plugin API 1.22: which printers (Kiln plugin-api-122) ----
// ad5x_plugins.py "Which printers": plugin.json and catalog "devices",
// "hardware" and "parts", the printer from device.json, the three groups
// (sort_plugin), the gate off the AD5X (confirm_kind, gate_reason) and the
// owner's confirmations (CONFIRM_NAME). On the AD5X nothing here changes
// what runs.

/// DEVICE_JSON: the printer (kiln_device.py's device.json)
pub const DEVICE_JSON: &str = "/etc/kiln/device.json";
/// DEVICE_FEATURES: the answers of the printer's probe ("runtime" features)
pub const DEVICE_FEATURES: &str = "/run/kiln/device-features.json";
/// FEATURES_FILE: the feature registry (its addable names)
pub const FEATURES_FILE: &str = "/usr/share/kiln/features.json";
const AD5X_ID: &str = "ad5x";
const AD5X_COMPATIBLE: [&str; 1] = ["flashforge,ad5x"];
/// AD5X_FEATURES: the AD5X's features as read_device reads them from its
/// device.json, for when there is none (buildroot/board/ad5x/device.toml)
const AD5X_FEATURES: [(&str, bool); 46] = [
    ("air.quality", false), ("bed.mesh", true), ("bed.plate_detect", false), ("camera", true),
    ("chamber.door", false), ("chamber.filter", false), ("chamber.heater", false), ("chamber.sensor", false),
    ("display.touch", true), ("fan.aux", false), ("fan.board", true), ("fan.circulation", false),
    ("fan.exhaust", false), ("fan.part", true), ("filament.ifs", true), ("filament.lanes", true),
    ("filament.runout", true), ("home.z", true), ("light.chamber", true), ("motion.accelerometer", true),
    ("motion.belt_adjust", false), ("motion.belt_measure", true), ("motion.current_control", true),
    ("motion.drivers", true), ("motion.stall_detect", true), ("net.ethernet", true), ("net.wifi", true),
    ("nozzle.clean", true), ("os.boot_recovery", true), ("os.extended_memory", true),
    ("os.own_bootloader", true), ("os.return_stock", true), ("power.button", true), ("power.relay", true),
    ("print.power_loss_resume", true), ("probe.bed", true), ("probe.eddy", false), ("probe.load_cell", true),
    ("probe.tare", true), ("probe.tool_offset", false), ("probe.z_reference", false),
    ("purge.location", true), ("safety.nozzle_force", true), ("sound.buzzer", true), ("tool.multi", false),
    ("z.multi", false),
];
/// AD5X_FEATURE_PARAMS: the AD5X's feature parameters (filament.lanes:
/// count 4; motion.drivers: type tmc, the X/Y drivers' kind)
#[optimize(size)]
fn ad5x_feature_params() -> Vec<(String, serde_json::Map<String, Json>)> {
    let one = |f: &str, p: &str, v: Json| (f.to_string(), serde_json::Map::from_iter([(p.to_string(), v)]));
    vec![one("filament.lanes", "count", Json::from(4)), one("motion.drivers", "type", Json::from("tmc"))]
}
const RULES_API: (u64, u64) = (1, 22);
const ANY_DEVICE: &str = "*";
const HARDWARE_KEYS: [&str; 4] = ["requires", "requires_any", "uses", "params"];
const PART_KEYS: [&str; 3] = ["requires", "requires_any", "params"];
/// CONFIRM_NAME: the owner's confirmations, in the user plugin folder
pub const CONFIRM_NAME: &str = ".confirmed.json";
const CONFIRM_UNDECLARED: &str = "This plugin doesn't say it supports this printer. It may have been made for the AD5X. Check its pins and settings first.";
/// PRINTER_NAMES: printers' names for the confirmation text
const PRINTER_NAMES: [(&str, &str); 3] = [("flashforge,ad5x", "AD5X"), ("flashforge,creator5", "Creator 5"), ("elegoo,neptune4max", "Neptune 4 Max")];

/// A number of a "params" value or a device parameter (Python int or float)
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Num {
    Int(i128),
    Float(f64),
}

/// A "params" value as parse_param reads it: a number or a word
#[derive(Clone, Debug, PartialEq)]
pub enum Want {
    Num(Num),
    Str(String),
}

impl Want {
    /// str() of the value ("%s")
    #[optimize(size)]
    pub fn text(&self) -> String {
        match self {
            Want::Num(Num::Int(i)) => i.to_string(),
            Want::Num(Num::Float(f)) => py::float_repr(*f),
            Want::Str(s) => s.clone(),
        }
    }
}

/// requires / requires_any / uses / params of "hardware" or of a part
/// (ad5x_plugins.py _needs; uses: hardware only)
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Needs {
    pub requires: Vec<String>,
    pub requires_any: Vec<Vec<String>>,
    /// "feature.parameter" -> its value as written, in the file's order
    pub params: Vec<(String, Json)>,
    pub uses: Option<Vec<String>>,
}

/// sort_plugin's result: the plugin list's group on this printer
#[derive(Clone, Debug, PartialEq)]
pub struct Sort {
    /// "fits", "addable" or "other"
    pub group: String,
    pub missing: Vec<String>,
    /// the same needs, each the list of its alternatives
    pub missing_choices: Vec<Vec<String>>,
    /// "device", "hardware" or ""
    pub reason: String,
    pub pending: Vec<String>,
    pub uses_missing: Vec<String>,
}

impl Default for Sort {
    #[optimize(size)]
    fn default() -> Sort {
        Sort { group: "fits".into(), missing: Vec::new(), missing_choices: Vec::new(), reason: String::new(), pending: Vec::new(), uses_missing: Vec::new() }
    }
}

/// read_device: the printer, for the plugin rules
#[derive(Clone, Debug, PartialEq)]
pub struct Device {
    pub id: String,
    /// the AD5X: nothing of the rules changes anything
    pub ad5x: bool,
    pub compatible: Vec<String>,
    /// name -> True, False, or None for a "runtime" one not answered yet
    pub features: Vec<(String, Option<bool>)>,
    /// feature -> its parameters (device.json feature_params)
    pub params: Vec<(String, serde_json::Map<String, Json>)>,
    /// the registry's addable names
    pub addable: Vec<String>,
    /// plugin API 1.23: the stock probe file the probe slot includes
    /// (device.json probe_config: an absolute .cfg path; '' none)
    pub probe_config: String,
    /// "device.json" or "none"
    pub source: String,
}

impl Device {
    /// device['features'].get(name, False)
    #[optimize(size)]
    fn feature(&self, name: &str) -> Option<bool> {
        self.features.iter().find(|(n, _)| n == name).map_or(Some(false), |(_, v)| *v)
    }
    #[optimize(size)]
    fn can_add(&self, name: &str) -> bool {
        self.addable.iter().any(|a| a == name)
    }
}

// COMPATIBLE_RE ^[a-z0-9][a-z0-9_-]*,[a-z0-9][a-z0-9_.-]*$
#[optimize(size)]
fn compatible_ok(s: &str) -> bool {
    let part = |t: &str, extra: &[u8]| {
        let b = t.as_bytes();
        !b.is_empty() && (b[0].is_ascii_lowercase() || b[0].is_ascii_digit()) && b[1..].iter().all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || extra.contains(c))
    };
    kiln_py::text::re_match_to_end(s, |t| t.split_once(',').is_some_and(|(a, b)| part(a, b"_-") && part(b, b"_.-")))
}

// FEATURE_RE ^[a-z][a-z0-9_]*(\.[a-z][a-z0-9_]*)*$
#[optimize(size)]
fn feature_ok(s: &str) -> bool {
    kiln_py::text::re_match_to_end(s, |t| {
        t.split('.').all(|seg| {
            let b = seg.as_bytes();
            !b.is_empty() && b[0].is_ascii_lowercase() && b[1..].iter().all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || *c == b'_')
        })
    })
}

// PART_RE ^[A-Za-z0-9_][A-Za-z0-9_.-]*(/[A-Za-z0-9_][A-Za-z0-9_.-]*)*\.cfg$
#[optimize(size)]
fn part_ok(s: &str) -> bool {
    kiln_py::text::re_match_to_end(s, |t| {
        let Some(stem) = t.strip_suffix(".cfg") else { return false };
        stem.split('/').all(dir_part_ok)
    })
}

// CONFIRM_KEY_RE ^(commit:[0-9a-f]{40}|files:[0-9a-f]{64})$
#[optimize(size)]
fn confirm_key_ok(s: &str) -> bool {
    let hex = |t: &str, n: usize| t.len() == n && t.bytes().all(|c| c.is_ascii_digit() || (b'a'..=b'f').contains(&c));
    kiln_py::text::re_match_to_end(s, |t| t.strip_prefix("commit:").is_some_and(|h| hex(h, 40)) || t.strip_prefix("files:").is_some_and(|h| hex(h, 64)))
}

/// ad5x_plugins.py is_legacy: requires_os below RULES_API, or none
#[optimize(size)]
pub fn is_legacy(requires_os: &str) -> bool {
    parse_version(requires_os).is_none_or(|r| r < RULES_API)
}

/// ad5x_plugins.py parse_devices: (list, error); (None, None) when absent
#[optimize(size)]
pub fn parse_devices(val: Option<&Json>) -> (Option<Vec<String>>, Option<String>) {
    let Some(val) = val.filter(|v| !v.is_null()) else { return (None, None) };
    let ok = val.as_array().is_some_and(|a| !a.is_empty() && a.iter().all(|v| v.as_str().is_some_and(|s| s == ANY_DEVICE || compatible_ok(s))));
    if !ok {
        return (None, Some("a list of printers' compatible names (\"flashforge,ad5x\") or [\"*\"]".into()));
    }
    let mut out: Vec<String> = Vec::new();
    for v in val.as_array().unwrap() {
        let v = v.as_str().unwrap();
        if !out.iter().any(|o| o == v) {
            out.push(v.to_string());
        }
    }
    (Some(out), None)
}

// ad5x_plugins.py _names
#[optimize(size)]
fn feature_names(val: &Json, what: &str) -> std::result::Result<Vec<String>, String> {
    match val.as_array() {
        Some(a) if a.iter().all(|v| v.as_str().is_some_and(feature_ok)) => Ok(a.iter().map(|v| v.as_str().unwrap().to_string()).collect()),
        _ => Err(format!("{what}: a list of feature names")),
    }
}

// ad5x_plugins.py _needs: Err the ValueError's text
#[optimize(size)]
fn parse_needs(val: &Json, keys: &[&str], what: &str) -> std::result::Result<Needs, String> {
    let table;
    let obj = match val {
        Json::Array(_) => {
            let mut m = serde_json::Map::new();
            m.insert("requires".into(), val.clone());
            table = m;
            &table
        }
        Json::Object(o) => o,
        _ => return Err(format!("a list of feature names or a table of {}", keys.join(", "))),
    };
    let mut unknown: Vec<&String> = obj.keys().filter(|k| !keys.contains(&k.as_str())).collect();
    kiln_py::sort(&mut unknown);
    if !unknown.is_empty() {
        return Err(format!("{what} can't have {}", unknown.iter().map(|s| s.as_str()).collect::<Vec<_>>().join(", ")));
    }
    let empty = Json::Array(Vec::new());
    let mut out = Needs { requires: feature_names(obj.get("requires").unwrap_or(&empty), "requires")?, ..Needs::default() };
    if keys.contains(&"uses") {
        out.uses = Some(feature_names(obj.get("uses").unwrap_or(&empty), "uses")?);
    }
    let groups = obj.get("requires_any").unwrap_or(&empty);
    let Some(groups) = groups.as_array() else { return Err("requires_any: a list of lists of feature names".into()) };
    for g in groups {
        let names = feature_names(g, "requires_any")?;
        if names.is_empty() {
            return Err("requires_any: an empty choice".into());
        }
        out.requires_any.push(names);
    }
    let no_params = Json::Object(serde_json::Map::new());
    let Some(params) = obj.get("params").unwrap_or(&no_params).as_object() else {
        return Err("params: a table of \"feature.parameter\": value".into());
    };
    for (k, v) in params {
        let (feat, pname) = k.rsplit_once('.').unwrap_or(("", k));
        if !feature_ok(feat) || pname.is_empty() || parse_param(v).is_none() {
            return Err(format!("params: {k}: \"feature.parameter\": a number, a word or \">=4\""));
        }
        out.params.push((k.clone(), v.clone()));
    }
    Ok(out)
}

/// ad5x_plugins.py parse_hardware: (needs, error); a plain list means
/// requires
#[optimize(size)]
pub fn parse_hardware(val: Option<&Json>) -> (Option<Needs>, Option<String>) {
    match val.filter(|v| !v.is_null()) {
        None => (None, None),
        Some(v) => match parse_needs(v, &HARDWARE_KEYS, "hardware") {
            Ok(n) => (Some(n), None),
            Err(e) => (None, Some(e)),
        },
    }
}

/// A plugin's parts: file -> its needs, in the file's order
pub type Parts = Vec<(String, Needs)>;

/// ad5x_plugins.py parse_parts: (file -> needs, error)
#[optimize(size)]
pub fn parse_parts(val: Option<&Json>) -> (Option<Parts>, Option<String>) {
    let Some(val) = val.filter(|v| !v.is_null()) else { return (None, None) };
    let Some(obj) = val.as_object() else { return (None, Some("a table of \"file.cfg\": {\"requires\": [...]}".into())) };
    let mut out = Vec::new();
    for (f, needs) in obj {
        if !part_ok(f) || f.split('/').any(|p| p == "..") || f == "plugin.cfg" {
            return (None, Some(format!("{f}: a .cfg file inside the plugin")));
        }
        match parse_needs(needs, &PART_KEYS, "a part") {
            Ok(n) => out.push((f.clone(), n)),
            Err(e) => return (None, Some(format!("{f}: {e}"))),
        }
    }
    (Some(out), None)
}

/// The three fields of declare_fields, each with its error
pub struct Declared {
    pub devices: (Option<Vec<String>>, Option<String>),
    pub hardware: (Option<Needs>, Option<String>),
    pub parts: (Option<Parts>, Option<String>),
}

/// ad5x_plugins.py declare_fields (of a plugin.json or a catalog entry)
#[optimize(size)]
pub fn declare_fields(data: &Json) -> Declared {
    Declared { devices: parse_devices(data.get("devices")), hardware: parse_hardware(data.get("hardware")), parts: parse_parts(data.get("parts")) }
}

// PARAM_RE ^\s*(>=|<=|==|!=|>|<)?\s*(\S.*?)\s*$ as re matches it: the
// operators in their order, then none; (operator, value)
#[optimize(size)]
fn param_re(s: &str) -> Option<(Option<&'static str>, String)> {
    let t = s.trim_start_matches(py::isspace);
    let mut tries: Vec<Option<&'static str>> = [">=", "<=", "==", "!=", ">", "<"].into_iter().filter(|op| t.starts_with(op)).map(Some).collect();
    tries.push(None);
    for op in tries {
        let rest = t[op.map_or(0, str::len)..].trim_start_matches(py::isspace);
        // \S.*? then \s*$: the shortest text up to trailing whitespace,
        // '.' never crossing a "\n"
        let v = py::rstrip(rest);
        if !v.is_empty() && !v.contains('\n') {
            return Some((op, v.to_string()));
        }
    }
    None
}

// float() of a str: CPython turns any Unicode decimal digit into ASCII first
#[optimize(size)]
fn py_float(text: &str) -> Option<f64> {
    let t: String = text.chars().map(|c| if !c.is_ascii() && kiln_py::text::is_re_digit(c) { char::from(b'0' + kiln_py::text::re_digit_value(c).unwrap() as u8) } else { c }).collect();
    py::parse_float(&t).ok()
}

// ad5x_plugins.py _number: float() when the text has a '.', else int()
#[optimize(size)]
fn number(text: &str) -> Option<Num> {
    if text.contains('.') {
        return py_float(text).map(Num::Float);
    }
    let s = kiln_py::int_str(text).ok()?;
    Some(Num::Int(s.parse::<i128>().unwrap_or(if s.starts_with('-') { i128::MIN } else { i128::MAX })))
}

/// ad5x_plugins.py parse_param: (op, value) of a "params" value, a bare
/// number meaning at least (">="); None when it isn't one
#[optimize(size)]
pub fn parse_param(val: &Json) -> Option<(&'static str, Want)> {
    match val {
        Json::Number(n) => Some((">=", Want::Num(json_num(n)))),
        Json::String(s) => {
            let (op, v) = param_re(s)?;
            let num = number(&v);
            match op {
                None => Some(match num {
                    Some(n) => (">=", Want::Num(n)),
                    None => ("==", Want::Str(v)),
                }),
                Some(op) if num.is_none() && matches!(op, ">=" | "<=" | ">" | "<") => None,
                Some(op) => Some((op, num.map_or(Want::Str(v), Want::Num))),
            }
        }
        _ => None,
    }
}

// a JSON number as Python has it after json.loads
#[optimize(size)]
fn json_num(n: &serde_json::Number) -> Num {
    match (n.as_i64(), n.as_u64()) {
        (Some(i), _) if !n.is_f64() => Num::Int(i as i128),
        (_, Some(u)) if !n.is_f64() => Num::Int(u as i128),
        _ => Num::Float(n.as_f64().unwrap_or(0.)),
    }
}

// Python's comparison of two numbers (an int and a float exactly)
#[optimize(size)]
fn num_cmp(a: Num, b: Num) -> Option<std::cmp::Ordering> {
    use std::cmp::Ordering;
    // int i against float f
    #[optimize(size)]
    fn int_float(i: i128, f: f64) -> Option<Ordering> {
        if f.is_nan() {
            return None;
        }
        if f.is_infinite() {
            return Some(if f > 0. { Ordering::Less } else { Ordering::Greater });
        }
        let fl = f.floor();
        if fl >= 1.7e38 {
            return Some(Ordering::Less);
        }
        if fl <= -1.7e38 {
            return Some(Ordering::Greater);
        }
        match i.cmp(&(fl as i128)) {
            Ordering::Equal if f > fl => Some(Ordering::Less),
            o => Some(o),
        }
    }
    match (a, b) {
        (Num::Int(x), Num::Int(y)) => Some(x.cmp(&y)),
        (Num::Float(x), Num::Float(y)) => x.partial_cmp(&y),
        (Num::Int(x), Num::Float(y)) => int_float(x, y),
        (Num::Float(x), Num::Int(y)) => int_float(y, x).map(Ordering::reverse),
    }
}

// a device parameter as a Python number for ==/!= (a bool is an int);
// None: not a number
#[optimize(size)]
fn have_num(have: &Json, bool_ok: bool) -> Option<Num> {
    match have {
        Json::Bool(b) if bool_ok => Some(Num::Int(*b as i128)),
        Json::Number(n) => Some(json_num(n)),
        _ => None,
    }
}

// ad5x_plugins.py _param_holds
#[optimize(size)]
fn param_holds(op: &str, want: &Want, have: &Json) -> bool {
    use std::cmp::Ordering::*;
    let eq = || match want {
        Want::Num(w) => have_num(have, true).is_some_and(|h| num_cmp(h, *w) == Some(Equal)),
        Want::Str(w) => have.as_str() == Some(w.as_str()),
    };
    match op {
        "==" => eq(),
        "!=" => !eq(),
        _ => {
            let (Some(h), Want::Num(w)) = (have_num(have, false), want) else { return false };
            let o = num_cmp(h, *w);
            match op {
                ">=" => matches!(o, Some(Greater | Equal)),
                "<=" => matches!(o, Some(Less | Equal)),
                ">" => o == Some(Greater),
                _ => o == Some(Less),
            }
        }
    }
}

/// ad5x_plugins.py needs_choices: (choices, pending, addable) for requires /
/// requires_any / params on this printer; each need that doesn't hold as
/// the list of its alternatives
#[optimize(size)]
pub fn needs_choices(needs: &Needs, device: &Device) -> (Vec<Vec<String>>, Vec<String>, bool) {
    let (mut missing, mut pending, mut addable): (Vec<Vec<String>>, _, _) = (Vec::new(), Vec::new(), true);
    for name in &needs.requires {
        match device.feature(name) {
            None => pending.push(name.clone()),
            Some(false) => {
                missing.push(vec![name.clone()]);
                addable &= device.can_add(name);
            }
            Some(true) => {}
        }
    }
    for group in &needs.requires_any {
        let haves: Vec<Option<bool>> = group.iter().map(|n| device.feature(n)).collect();
        if haves.contains(&Some(true)) {
            continue;
        }
        if haves.contains(&None) {
            pending.extend(group.iter().zip(&haves).filter(|(_, h)| h.is_none()).map(|(n, _)| n.clone()));
            continue;
        }
        missing.push(group.clone());
        addable &= group.iter().any(|n| device.can_add(n));
    }
    let mut params: Vec<&(String, Json)> = needs.params.iter().collect();
    kiln_py::sort_by(&mut params, |a, b| a.0.cmp(&b.0));
    for (key, val) in params {
        let (feat, pname) = key.rsplit_once('.').unwrap_or(("", key));
        // the value was checked when it was read
        let Some((op, want)) = parse_param(val) else { continue };
        let have_feat = device.feature(feat);
        let fparams = device.params.iter().find(|(f, _)| f == feat).map(|(_, p)| p);
        let have = fparams.and_then(|p| p.get(pname));
        if have_feat.is_none() {
            pending.push(key.clone());
        } else if have_feat == Some(true) && have.is_none() {
            // a parameter device.json doesn't publish for a feature it has:
            // missing, and the owner can't add it
            missing.push(vec![format!("{key} {op} {}", want.text())]);
            addable = false;
        } else if have_feat == Some(false) || !param_holds(op, &want, have.unwrap()) {
            missing.push(vec![format!("{key} {op} {}", want.text())]);
            addable &= device.can_add(feat);
        }
    }
    (missing, pending, addable)
}

/// ad5x_plugins.py choice_text: a missing need as English text ("a or b")
#[optimize(size)]
pub fn choice_text(choice: &[String]) -> String {
    choice.join(" or ")
}

/// ad5x_plugins.py needs_check: needs_choices with each missing need as
/// one English text
#[optimize(size)]
pub fn needs_check(needs: &Needs, device: &Device) -> (Vec<String>, Vec<String>, bool) {
    let (choices, pending, addable) = needs_choices(needs, device);
    (choices.iter().map(|c| choice_text(c)).collect(), pending, addable)
}

/// ad5x_plugins.py devices_match: "*", or any entry of the printer's
/// compatible list; no list: any printer
#[optimize(size)]
pub fn devices_match(devices: Option<&[String]>, device: &Device) -> bool {
    match devices {
        None => true,
        Some(d) => d.iter().any(|c| c == ANY_DEVICE) || d.iter().any(|c| device.compatible.contains(c)),
    }
}

/// ad5x_plugins.py sort_plugin: fits, addable ("Needs extra hardware") or
/// other, with the needs that don't hold, pending and uses_missing
#[optimize(size)]
pub fn sort_plugin(devices: Option<&[String]>, hardware: Option<&Needs>, device: &Device) -> Sort {
    let mut out = Sort::default();
    if let Some(hw) = hardware {
        out.uses_missing = hw.uses.iter().flatten().filter(|u| device.feature(u) != Some(true)).cloned().collect();
    }
    if !devices_match(devices, device) {
        out.group = "other".into();
        out.reason = "device".into();
        return out;
    }
    let Some(hw) = hardware else { return out };
    let (choices, pending, addable) = needs_choices(hw, device);
    if !choices.is_empty() {
        out.group = if addable { "addable" } else { "other" }.into();
        out.reason = if addable { "" } else { "hardware" }.into();
    }
    out.missing = choices.iter().map(|c| choice_text(c)).collect();
    out.missing_choices = choices;
    out.pending = pending;
    out
}

/// ad5x_plugins.py read_features_file: the registry's addable names
/// (empty when it can't be read)
#[optimize(size)]
pub fn read_features_file(path: &str) -> Vec<String> {
    let Ok(text) = read_regular(path, READ_LIMIT) else { return Vec::new() };
    let Ok(data) = crate::pyjson::loads(&text) else { return Vec::new() };
    let Some(feats) = data.as_object().and_then(|d| d.get("features")).and_then(Json::as_object) else { return Vec::new() };
    feats.iter().filter(|(_, e)| e.get("addable") == Some(&Json::Bool(true))).map(|(n, _)| n.clone()).collect()
}

/// ad5x_plugins.py read_device: the printer from device.json (its
/// "runtime" features answered by features_file, None when not yet) and
/// the registry's addable names; without a usable device_file the AD5X
/// with its own features and parameters (AD5X_FEATURES, AD5X_FEATURE_PARAMS)
#[optimize(size)]
pub fn read_device(device_file: &str, features_file: &str, registry_file: &str) -> Device {
    let dev = read_regular(device_file, 1 << 16)
        .ok()
        .and_then(|t| crate::pyjson::loads(&t).ok())
        .filter(|d| d.get("id").is_some_and(Json::is_string) && d.get("features").is_some_and(Json::is_object));
    let Some(dev) = dev else {
        return Device {
            id: AD5X_ID.into(),
            ad5x: true,
            compatible: AD5X_COMPATIBLE.iter().map(|s| s.to_string()).collect(),
            features: AD5X_FEATURES.iter().map(|&(n, v)| (n.to_string(), Some(v))).collect(),
            params: ad5x_feature_params(),
            addable: read_features_file(registry_file),
            probe_config: String::new(),
            source: "none".into(),
        };
    };
    let found = read_regular(features_file, 1 << 16).ok().and_then(|t| crate::pyjson::loads(&t).ok()).filter(Json::is_object).unwrap_or(Json::Null);
    let mut feats = Vec::new();
    for (name, val) in dev["features"].as_object().unwrap() {
        let v = if val.as_str() == Some("runtime") { found.get(name).and_then(Json::as_bool) } else { Some(val == &Json::Bool(true)) };
        feats.push((name.clone(), v));
    }
    let id = dev["id"].as_str().unwrap().to_string();
    let compatible = match dev.get("compatible").and_then(Json::as_array) {
        Some(a) if a.iter().all(Json::is_string) => a.iter().map(|c| c.as_str().unwrap().to_string()).collect(),
        _ if id == AD5X_ID => AD5X_COMPATIBLE.iter().map(|s| s.to_string()).collect(),
        _ => Vec::new(),
    };
    let params = dev.get("feature_params").and_then(Json::as_object).map(|p| p.iter().filter_map(|(k, v)| v.as_object().map(|o| (k.clone(), o.clone()))).collect()).unwrap_or_default();
    // plugin API 1.23: the stock probe file the probe slot includes
    let probe_config = match dev.get("probe_config").and_then(Json::as_str) {
        Some(p) if p.starts_with('/') && p.ends_with(".cfg") => p.to_string(),
        _ => String::new(),
    };
    Device { ad5x: id == AD5X_ID, id, compatible, features: feats, params, addable: read_features_file(registry_file), probe_config, source: "device.json".into() }
}

/// ad5x_plugins.py catalog_hidden: the AD5X leaves out a catalog entry
/// whose "devices" names other printers only (owner 2026-12-13, Kiln
/// 602b2fc6); an entry without "devices", and any entry on another
/// printer, stays
#[optimize(size)]
pub fn catalog_hidden(entry: &CatalogEntry, device: &Device) -> bool {
    device.ad5x && entry.devices.is_some() && !devices_match(entry.devices.as_deref(), device)
}

/// ad5x_plugins.py shown_catalog: the catalog as this printer offers it
#[optimize(size)]
pub fn shown_catalog(catalog: &OrderedMap<CatalogEntry>, device: &Device) -> OrderedMap<CatalogEntry> {
    let mut out = OrderedMap::new();
    for (n, e) in catalog.iter() {
        if !catalog_hidden(e, device) {
            out.insert(n, e.clone());
        }
    }
    out
}

/// ad5x_plugins.py origin_url: the git install's remote.origin.url from
/// .git/config; '' when there is none
#[optimize(size)]
pub fn origin_url(plugin_dir: &str) -> String {
    let Ok(text) = read_regular(&pyos::join(&pyos::join(plugin_dir, ".git"), "config"), READ_LIMIT) else { return String::new() };
    let mut inside = false;
    for line in splitlines(&text) {
        let line = py::strip(&line);
        if line.starts_with('[') {
            inside = line.replace(' ', "").to_lowercase() == "[remote\"origin\"]";
        } else if inside && let Some((k, v)) = line.split_once('=') {
            if py::strip(k).to_lowercase() == "url" {
                return py::strip(v).to_string();
            }
        }
    }
    String::new()
}

/// ad5x_plugins.py norm_url: a git URL without a trailing ".git" or "/",
/// scheme and host in lower case
#[optimize(size)]
fn norm_url(u: &str) -> String {
    let u = py::strip(u).trim_end_matches('/');
    let u = u.strip_suffix(".git").unwrap_or(u);
    let (head, sep, rest) = match u.find("://") {
        Some(i) => (&u[..i], "://", &u[i + 3..]),
        None => (u, "", ""),
    };
    let (host, slash, path) = match rest.find('/') {
        Some(i) => (&rest[..i], "/", &rest[i + 1..]),
        None => (rest, "", ""),
    };
    format!("{}{sep}{}{slash}{path}", head.to_lowercase(), host.to_lowercase())
}

/// ad5x_plugins.py kiln_repo: the name of Kiln's own repository `url`
/// names (KILN_REPO_RE over the whole norm_url, no ".."), None for others
#[optimize(size)]
pub fn kiln_repo(url: &str) -> Option<String> {
    let u = norm_url(url);
    let (owner, name) = u.strip_prefix("https://github.com/")?.split_once('/')?;
    let rest = name.strip_prefix("kiln-")?;
    let chars = rest.bytes().all(|c| c.is_ascii_alphanumeric() || matches!(c, b'_' | b'.' | b'-'));
    (KILN_OWNERS.contains(&owner) && !rest.is_empty() && chars && !name.contains("..")).then(|| name.to_string())
}

/// ad5x_plugins.py official_url: whether a catalog url is one of Kiln's
/// own repositories, written as such (Python's startswith the prefixes)
#[optimize(size)]
pub fn official_url(url: &str) -> bool {
    url.starts_with("https://github.com/") && url == py::strip(url) && kiln_repo(url).is_some()
}

/// ad5x_plugins.py same_address: two git URLs that are the same address
/// (norm_url); None when either is empty
#[optimize(size)]
pub fn same_address(a: &str, b: &str) -> Option<bool> {
    if a.is_empty() || b.is_empty() {
        return None;
    }
    Some(norm_url(a) == norm_url(b))
}

/// ad5x_plugins.py same_repo: two git URLs naming the same repository: the
/// same address, or one of Kiln's own under either owner; None when either
/// is empty
#[optimize(size)]
pub fn same_repo(a: &str, b: &str) -> Option<bool> {
    let same = same_address(a, b)?;
    Some(same || kiln_repo(a).is_some_and(|n| Some(n) == kiln_repo(b)))
}

/// ad5x_plugins.py declaration: (devices, hardware, parts, source). A
/// catalog install (pinned, from the entry's repository) takes each field
/// its entry carries ("catalog"), the rest from plugin.json ("plugin")
#[optimize(size)]
pub fn declaration(info: &Info, entry: Option<&CatalogEntry>) -> (Option<Vec<String>>, Option<Needs>, Option<Parts>, Option<String>) {
    let (mut devices, mut hardware, mut parts) = (info.devices.clone(), info.hardware.clone(), info.parts.clone());
    let mut source = (devices.is_some() || hardware.is_some() || parts.is_some()).then(|| "plugin".to_string());
    if let Some(e) = entry
        && info.pinned
        && same_repo(&origin_url(&info.dir), &e.url) == Some(true)
    {
        if e.devices.is_some() {
            devices = e.devices.clone();
            source = Some("catalog".into());
        }
        if e.hardware.is_some() {
            hardware = e.hardware.clone();
            source = Some("catalog".into());
        }
        if e.parts.is_some() {
            parts = e.parts.clone();
            source = Some("catalog".into());
        }
    }
    (devices, hardware, parts, source)
}

/// Streaming hashlib.sha256
pub struct Sha256 {
    h: [u32; 8],
    buf: Vec<u8>,
    len: u64,
}

const SHA256_K: [u32; 64] = [
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
    0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
    0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
    0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
];

impl Default for Sha256 {
    #[optimize(size)]
    fn default() -> Sha256 {
        Sha256::new()
    }
}

impl Sha256 {
    #[optimize(size)]
    pub fn new() -> Sha256 {
        Sha256 { h: [0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19], buf: Vec::with_capacity(64), len: 0 }
    }

    #[optimize(size)]
    fn block(&mut self, chunk: &[u8]) {
        let mut w = [0u32; 64];
        for (i, c) in chunk.chunks(4).enumerate() {
            w[i] = u32::from_be_bytes([c[0], c[1], c[2], c[3]]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16].wrapping_add(s0).wrapping_add(w[i - 7]).wrapping_add(s1);
        }
        let mut v = self.h;
        for i in 0..64 {
            let s1 = v[4].rotate_right(6) ^ v[4].rotate_right(11) ^ v[4].rotate_right(25);
            let ch = (v[4] & v[5]) ^ (!v[4] & v[6]);
            let t1 = v[7].wrapping_add(s1).wrapping_add(ch).wrapping_add(SHA256_K[i]).wrapping_add(w[i]);
            let s0 = v[0].rotate_right(2) ^ v[0].rotate_right(13) ^ v[0].rotate_right(22);
            let maj = (v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]);
            let t2 = s0.wrapping_add(maj);
            v = [t1.wrapping_add(t2), v[0], v[1], v[2], v[3].wrapping_add(t1), v[4], v[5], v[6]];
        }
        for (h, x) in self.h.iter_mut().zip(v) {
            *h = h.wrapping_add(x);
        }
    }

    /// h.update(data)
    #[optimize(size)]
    pub fn update(&mut self, mut data: &[u8]) {
        self.len = self.len.wrapping_add(data.len() as u64);
        if !self.buf.is_empty() {
            let n = (64 - self.buf.len()).min(data.len());
            self.buf.extend_from_slice(&data[..n]);
            data = &data[n..];
            if self.buf.len() < 64 {
                return;
            }
            let b = std::mem::take(&mut self.buf);
            self.block(&b);
            self.buf = b;
            self.buf.clear();
        }
        let mut chunks = data.chunks_exact(64);
        for c in &mut chunks {
            self.block(c);
        }
        self.buf.extend_from_slice(chunks.remainder());
    }

    /// h.hexdigest()
    #[optimize(size)]
    pub fn hexdigest(mut self) -> String {
        let bits = self.len.wrapping_mul(8);
        let mut tail = vec![0x80u8];
        while (self.buf.len() + tail.len()) % 64 != 56 {
            tail.push(0);
        }
        tail.extend_from_slice(&bits.to_be_bytes());
        let len = self.len;
        self.update(&tail);
        self.len = len;
        debug_assert!(self.buf.is_empty());
        self.h.iter().map(|x| format!("{x:08x}")).collect()
    }
}

/// ad5x_plugins.py files_hash: sha256 over the plugin's files as
/// lib/plugin-root.sh's pr_key makes it (each regular file, no links,
/// nothing in .git or __pycache__, as sha256sum lines "HASH  ./path" in
/// byte order). Err: str() of the OSError of a file that can't be read
#[optimize(size)]
pub fn files_hash(plugin_dir: &str) -> std::result::Result<String, String> {
    use std::os::unix::ffi::OsStrExt;
    // os.walk(plugin_dir): unreadable folders are left out; a link to a
    // folder is a "dir" not walked into; parts: the relative path's
    // components
    let mut paths: Vec<Vec<u8>> = Vec::new();
    let mut stack: Vec<(std::path::PathBuf, Vec<Vec<u8>>)> = vec![(std::path::PathBuf::from(plugin_dir), Vec::new())];
    while let Some((top, parts)) = stack.pop() {
        if parts.iter().any(|p| p == b".git" || p == b"__pycache__") {
            continue;
        }
        let Ok(rd) = std::fs::read_dir(&top) else { continue };
        for e in rd.flatten() {
            let fname = e.file_name();
            let full = top.join(&fname);
            // DirEntry.is_dir(): follows a link
            if std::fs::metadata(&full).is_ok_and(|m| m.is_dir()) {
                if !std::fs::symlink_metadata(&full).is_ok_and(|m| m.file_type().is_symlink()) {
                    let mut p = parts.clone();
                    p.push(fname.as_bytes().to_vec());
                    stack.push((full, p));
                }
                continue;
            }
            if fname.as_bytes() == b".git" {
                continue;
            }
            let md = std::fs::symlink_metadata(&full).map_err(|e| kiln_py::os_error(&e, &full.to_string_lossy()))?;
            if !md.file_type().is_file() {
                continue;
            }
            let mut p = b"./".to_vec();
            for part in &parts {
                p.extend_from_slice(part);
                p.push(b'/');
            }
            p.extend_from_slice(fname.as_bytes());
            paths.push(p);
        }
    }
    kiln_py::sort(&mut paths);
    let mut out = Sha256::new();
    for p in &paths {
        let full = std::path::Path::new(plugin_dir).join(std::ffi::OsStr::from_bytes(&p[2..]));
        let mut f = std::fs::File::open(&full).map_err(|e| kiln_py::os_error(&e, &full.to_string_lossy()))?;
        let mut h = Sha256::new();
        let mut buf = vec![0u8; 1 << 16];
        loop {
            use std::io::Read;
            let n = f.read(&mut buf).map_err(|e| kiln_py::os_error0(&e))?;
            if n == 0 {
                break;
            }
            h.update(&buf[..n]);
        }
        out.update(h.hexdigest().as_bytes());
        out.update(b"  ");
        out.update(p);
        out.update(b"\n");
    }
    Ok(out.hexdigest())
}

/// ad5x_plugins.py plugin_key: "commit:..." of a git install, else
/// "files:..." (files_hash); '' when it can't be made
#[optimize(size)]
pub fn plugin_key(info: &Info) -> String {
    if !info.commit.is_empty() {
        return format!("commit:{}", info.commit);
    }
    files_hash(&info.dir).map(|h| format!("files:{h}")).unwrap_or_default()
}

/// ad5x_plugins.py read_confirmed: plugin -> the confirmed key (empty
/// when missing or unusable)
#[optimize(size)]
pub fn read_confirmed(path: &str) -> Vec<(String, String)> {
    let Ok(text) = read_regular(path, READ_LIMIT) else { return Vec::new() };
    let Ok(Json::Object(data)) = crate::pyjson::loads(&text) else { return Vec::new() };
    data.iter().filter_map(|(k, v)| v.as_str().filter(|s| confirm_key_ok(s)).map(|s| (k.clone(), s.to_string()))).collect()
}

/// ad5x_plugins.py confirm_kind: '' (runs without a confirmation; always
/// on the AD5X), 'undeclared' or 'other'
#[optimize(size)]
pub fn confirm_kind(info: &Info, device: &Device) -> &'static str {
    if device.ad5x {
        ""
    } else if !info.declared {
        "undeclared"
    } else if !devices_match(info.devices.as_deref(), device) {
        "other"
    } else {
        ""
    }
}

/// ad5x_plugins.py made_for: who a "devices" list is for ("the AD5X",
/// "the AD5X or the Creator 5"; "*" left out; none: "another printer")
#[optimize(size)]
pub fn made_for(devices: Option<&[String]>) -> String {
    let names: Vec<String> = devices
        .into_iter()
        .flatten()
        .filter(|d| *d != ANY_DEVICE)
        .map(|d| format!("the {}", PRINTER_NAMES.iter().find(|(c, _)| c == d).map_or(d.as_str(), |(_, n)| n)))
        .collect();
    if names.is_empty() { "another printer".into() } else { names.join(" or ") }
}

/// ad5x_plugins.py confirm_text: what the owner reads before confirming
#[optimize(size)]
pub fn confirm_text(info: &Info) -> String {
    if info.confirm == "other" {
        return format!("Made for {}. It may drive the wrong pins on this printer.", made_for(info.devices.as_deref()));
    }
    CONFIRM_UNDECLARED.into()
}

/// ad5x_plugins.py gate_reason: why the plugin can't run on this printer
/// now, or None (never on the AD5X)
#[optimize(size)]
pub fn gate_reason(info: &Info, device: &Device) -> Option<String> {
    if device.ad5x {
        return None;
    }
    let (missing, pending, _) = needs_check(info.hardware.as_ref().unwrap_or(&Needs::default()), device);
    if !missing.is_empty() {
        return Some(format!("needs {}; this printer has none", missing.join(", ")));
    }
    if !info.confirm.is_empty() && !info.confirmed {
        return Some(format!("not confirmed for this printer: {} To run it anyway: ENABLE_PLUGIN NAME={} FORCE=1", confirm_text(info), info.name));
    }
    if !pending.is_empty() {
        return Some(format!("waiting for {} to be detected", pending.join(", ")));
    }
    None
}

/// ad5x_plugins.py parts_on: the plugin's parts that load on this
/// printer (their needs hold, their file is there), by file name
#[optimize(size)]
pub fn parts_on(info: &Info, device: &Device) -> Vec<String> {
    let mut parts: Vec<&(String, Needs)> = info.parts.iter().flatten().collect();
    kiln_py::sort_by(&mut parts, |a, b| a.0.cmp(&b.0));
    let mut out = Vec::new();
    for (f, needs) in parts {
        let (missing, pending, _) = needs_check(needs, device);
        if !missing.is_empty() || !pending.is_empty() {
            continue;
        }
        if isfile(&f.split('/').fold(info.dir.clone(), |acc, p| pyos::join(&acc, p))) {
            out.push(f.clone());
        }
    }
    out
}

/// ad5x_plugins.py scan: name -> info (user plugins replace shipped ones);
/// plugin API 1.22: on this printer (device) the group, the confirmation
/// (CONFIRM_NAME in user_dir), why it is blocked, the parts that load
#[optimize(size)]
pub fn scan(shipped_dir: &str, user_dir: &str, roots_dir: &str, catalog_file: &str, catalog_download: Option<&str>, device: &Device) -> OrderedMap<Info> {
    let mut found = OrderedMap::new();
    // the whole list says which plugins are Kiln's own (is_official); the
    // entries this printer offers (shown_catalog) give pins and updates
    let catalog = read_catalog(catalog_file, catalog_download);
    let shown = shown_catalog(&catalog, device);
    let confirmed = read_confirmed(&pyos::join(user_dir, CONFIRM_NAME));
    for (source, base) in [("shipped", shipped_dir), ("user", user_dir)] {
        let Some(names) = listdir_sorted(base) else { continue };
        for name in names {
            let d = pyos::join(base, &name);
            if !name_ok(&name) || !isfile(&pyos::join(&d, "plugin.cfg")) {
                continue;
            }
            let mut info = read_metadata(&d, &name);
            if info.error.is_none() {
                info.error = cfg_error(&pyos::join(&d, "plugin.cfg")).or_else(|| parts_cfg_error(&d, &part_names(info.parts.as_ref())));
            }
            let official = is_official(&name, source, &catalog);
            if info.error.is_none() && !official {
                let names = reserved_names(&d, info.provides.iter().any(|p| p == "probe"), &part_names(info.parts.as_ref()));
                if !names.is_empty() {
                    info.error = Some(format!(
                        "uses names kept for Kiln OS and its official plugins ({}): {}; start them with the plugin's name",
                        RESERVED_PREFIXES.join(", "),
                        names.join(", ")
                    ));
                }
            }
            info.source = source.to_string();
            info.official = official;
            info.compatible = api_compatible(&info.requires_os);
            info.extras = isdir(&pyos::join(&d, "extras"));
            info.module_dirs = info.module_dirs.iter().map(|m| pyos::join(&d, m)).collect();
            info.moonraker = isfile(&pyos::join(&d, "moonraker.conf"));
            info.python = isdir(&pyos::join(&d, "python"));
            info.components = isdir(&pyos::join(&d, "moonraker/components"));
            info.root = has_root(&d);
            info.root_installed = isdir(&pyos::join(roots_dir, &name));
            info.pinned = source == "user" && is_pinned(&d);
            // plugin API 1.17: the checked-out commit of a git install
            // ('' otherwise), and whether the catalog moved its pin
            info.commit = if source == "user" { head_commit(&d) } else { String::new() };
            info.update = info.pinned && shown.get(&name).is_some_and(|e| !e.commit.is_empty() && !info.commit.is_empty() && info.commit != e.commit);
            info.dir = d;
            // plugin API 1.22: which printers (declaration). Legacy:
            // written for the older rules and not tagged by the catalog.
            // From the whole list (Kiln 72207ab0): a copy of an entry this
            // printer leaves out (catalog_hidden) is still that plugin
            let (devices, hardware, parts, decl) = declaration(&info, catalog.get(&name));
            info.legacy = is_legacy(&info.requires_os) && decl.as_deref() != Some("catalog");
            info.declared = devices.is_some() || hardware.is_some();
            info.sort = sort_plugin(devices.as_deref(), hardware.as_ref(), device);
            (info.devices, info.hardware, info.parts, info.declared_by) = (devices, hardware, parts, decl);
            info.confirm = confirm_kind(&info, device).to_string();
            info.confirm_key = if info.confirm.is_empty() { String::new() } else { plugin_key(&info) };
            info.confirmed = !info.confirm_key.is_empty() && confirmed.iter().any(|(n, k)| *n == name && *k == info.confirm_key);
            info.blocked = gate_reason(&info, device);
            if info.blocked.is_none() && info.provides.iter().any(|p| p == "probe") && device.probe_config.is_empty() {
                // plugin API 1.23: nowhere for its probe to go
                info.blocked = Some(NO_PROBE_SLOT.into());
            }
            info.parts_on = parts_on(&info, device);
            found.insert(&name, info);
        }
    }
    found
}

/// INCLUDE_RE: [include <path>/<name>/plugi(n|[n]).cfg] -> name
#[optimize(size)]
pub fn include_name(line: &str) -> Option<String> {
    include_match(line).map(|(_, n)| n)
}

/// INCLUDE_RE's groups: (path, name)
#[optimize(size)]
pub fn include_match(line: &str) -> Option<(String, String)> {
    let l = py::strip(line);
    let rest = l.strip_prefix("[include")?;
    if !rest.starts_with(py::isspace) {
        return None;
    }
    let rest = py::rstrip(rest.strip_suffix(']')?);
    let path = py::strip(rest);
    if path.chars().any(py::isspace) {
        return None;
    }
    let pre = path.strip_suffix("/plugin.cfg").or_else(|| path.strip_suffix("/plugi[n].cfg"))?;
    let (head, name) = pre.rsplit_once('/')?;
    let _ = head;
    if name.is_empty() || !name.bytes().all(|c| c.is_ascii_alphanumeric() || matches!(c, b'_' | b'.' | b'-')) {
        return None;
    }
    Some((path.to_string(), name.to_string()))
}

/// ad5x_plugins.py read_enabled: (names, lines); None lines: no file.
/// `warn` is logging.warning
#[optimize(size)]
pub fn read_enabled_with(plugins_file: &str, warn: &dyn Fn(&str)) -> (Vec<String>, Option<Vec<String>>) {
    let lines = match read_regular(plugins_file, READ_LIMIT) {
        Ok(t) => splitlines(&t),
        Err(ReadErr::NotFound(_)) => return (Vec::new(), None),
        Err(ReadErr::Other(e)) => {
            warn(&format!("ad5x_plugins: {plugins_file} unusable, no plugins enabled: {e}"));
            return (Vec::new(), None);
        }
    };
    let mut names = Vec::new();
    for line in &lines {
        if let Some(n) = include_name(line)
            && !names.contains(&n)
        {
            names.push(n);
        }
    }
    (names, Some(lines))
}

#[optimize(size)]
fn read_enabled(shared: &crate::configfile::Shared, plugins_file: &str) -> (Vec<String>, Option<Vec<String>>) {
    read_enabled_with(plugins_file, &|m| shared.log_warning(m))
}

/// ad5x_plugins.py plan: (active, name -> why skipped)
#[optimize(size)]
pub fn plan(names: &[String], found: &OrderedMap<Info>, dirs: Option<(&str, &str)>, ifs_flag: &str) -> (Vec<String>, OrderedMap<String>) {
    let mut skipped: OrderedMap<String> = OrderedMap::new();
    let mut on_klipper = None;
    for name in names {
        match found.get(name) {
            None => {
                let d = match dirs {
                    Some((a, b)) => format!("{a} or {b}"),
                    None => "the plugin folders".into(),
                };
                skipped.insert(name, format!("enabled but missing (no plugin.cfg in {d})"));
            }
            Some(info) => {
                if let Some(e) = &info.error {
                    skipped.insert(name, e.clone());
                } else if !info.compatible {
                    skipped.insert(name, format!("needs plugin API {}, this system has {}", info.requires_os, plugin_api_version()));
                } else if let Some(b) = &info.blocked {
                    // plugin API 1.22: not for this printer (never on the AD5X)
                    skipped.insert(name, b.clone());
                } else if info.owns_ifs {
                    let k = *on_klipper.get_or_insert_with(|| Path::new(ifs_flag).exists());
                    if !k {
                        skipped.insert(name, IFS_NOT_KLIPPER.into());
                    }
                }
            }
        }
    }
    loop {
        let active: Vec<String> = names.iter().filter(|n| !skipped.contains(n)).cloned().collect();
        let mut changed = false;
        for (i, name) in active.iter().enumerate() {
            let info = found.get(name).unwrap();
            let missing: Vec<&String> = info.requires.iter().filter(|r| !active.contains(r)).collect();
            let clash: Vec<&String> =
                active[..i].iter().filter(|c| info.conflicts.contains(c) || found.get(c).unwrap().conflicts.contains(name)).collect();
            let owner: Vec<&String> = active[..i].iter().filter(|c| info.owns_ifs && found.get(c).unwrap().owns_ifs).collect();
            // plugin API 1.23: one probe plugin; 1.29: one lanes plugin
            // ([(r, c) for r in info['provides'] for c in active[:i] ...])
            let prev = &active[..i];
            let role: Vec<(&String, &String)> = info
                .provides
                .iter()
                .flat_map(|r| prev.iter().filter(move |c| found.get(c).unwrap().provides.contains(r)).map(move |c| (r, c)))
                .collect();
            if !missing.is_empty() {
                let m: Vec<&str> = missing.iter().map(|s| s.as_str()).collect();
                skipped.insert(name, format!("needs plugin {}, which is not loaded", m.join(", ")));
                changed = true;
                break;
            }
            if !clash.is_empty() {
                let c: Vec<&str> = clash.iter().map(|s| s.as_str()).collect();
                skipped.insert(name, format!("conflicts with {}, listed before it in plugins.cfg", c.join(", ")));
                changed = true;
                break;
            }
            if !owner.is_empty() {
                skipped.insert(
                    name,
                    format!("drives the IFS, and so does {}, listed before it in plugins.cfg; only one plugin can", owner[0]),
                );
                changed = true;
                break;
            }
            if let Some((r, c)) = role.first() {
                skipped.insert(name, format!("provides the {}, and so does {c}, listed before it in plugins.cfg; only one plugin can", role_of(&ROLE_NAMES, r)));
                changed = true;
                break;
            }
        }
        if !changed {
            return (active, skipped);
        }
    }
}

/// ad5x_plugins.py active_path
#[optimize(size)]
pub fn active_path(plugins_file: &str) -> String {
    pyos::join(&pyos::dirname(plugins_file), ACTIVE_NAME)
}

/// ad5x_plugins.py active_text: plugins.cfg's lines, a skipped plugin's
/// include line commented out with the reason; under a plugin's own line
/// its parts that load on this printer (parts_on, plugin API 1.22)
#[optimize(size)]
pub fn active_text(lines: &Option<Vec<String>>, skipped: &OrderedMap<String>, found: &OrderedMap<Info>) -> String {
    let mut out: Vec<String> = splitlines(ACTIVE_HEADER);
    for line in lines.iter().flatten() {
        let m = include_match(line);
        if let Some((_, n)) = &m
            && let Some(why) = skipped.get(n)
        {
            let why: Vec<&str> = why.split(py::isspace).filter(|s| !s.is_empty()).collect();
            out.push(format!("# skipped ({}): {}", why.join(" "), py::strip(line)));
            continue;
        }
        out.push(line.clone());
        if let Some((path, n)) = &m
            && let Some(info) = found.get(n)
            && pyos::dirname(path) == info.dir
        {
            out.extend(info.parts_on.iter().map(|f| format!("[include {}/{f}]", info.dir)));
        }
    }
    out.join("\n") + "\n"
}

/// ad5x_plugins.py effective_lines
#[optimize(size)]
pub fn effective_lines(text: &str) -> Vec<String> {
    splitlines(text)
        .iter()
        .map(|l| py::strip(l).to_string())
        .filter(|l| !l.is_empty() && !l.starts_with('#') && !l.starts_with(';'))
        .collect()
}

/// ad5x_plugins.py write_if_changed: the text into path through a new
/// path.tmp (never written through a link or into a FIFO) unless the file
/// holds it already. Ok(true) if written; Err: the OSError's str()
#[optimize(size)]
pub fn write_if_changed(path: &str, text: &str) -> std::result::Result<bool, String> {
    use std::io::Write;
    use std::os::unix::fs::OpenOptionsExt;
    if read_regular(path, READ_LIMIT).is_ok_and(|t| t == text) {
        return Ok(false);
    }
    let tmp = format!("{path}.tmp");
    match std::fs::remove_file(&tmp) {
        Err(e) if e.raw_os_error() != Some(libc::ENOENT) => return Err(kiln_py::os_error(&e, &tmp)),
        _ => {}
    }
    let mut f = std::fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .custom_flags(libc::O_NOFOLLOW)
        .mode(0o666)
        .open(&tmp)
        .map_err(|e| kiln_py::os_error(&e, &tmp))?;
    f.write_all(text.as_bytes()).map_err(|e| kiln_py::os_error0(&e))?;
    drop(f);
    std::fs::rename(&tmp, path).map_err(|e| kiln_py::os_error2(&e, &tmp, path))?;
    Ok(true)
}

/// What write_active returns: (active names, skipped, the file's text
/// before (None: it wasn't there), its text now)
pub type Active = (Vec<String>, OrderedMap<String>, Option<String>, String);

/// ad5x_plugins.py write_active (with found given): plugins-active.cfg
/// from plugins.cfg as it is now; Err: the OSError's str()
#[optimize(size)]
pub fn write_active(plugins_file: &str, dirs: (&str, &str), found: &OrderedMap<Info>, ifs_flag: &str, device: &Device, warn: &dyn Fn(&str)) -> std::result::Result<Active, String> {
    let (names, lines) = read_enabled_with(plugins_file, warn);
    let (active, skipped) = plan(&names, found, Some(dirs), ifs_flag);
    let path = active_path(plugins_file);
    let before = read_regular(&path, READ_LIMIT).ok();
    let text = active_text(&lines, &skipped, found);
    write_if_changed(&path, &text)?;
    // plugin API 1.23: the probe slot, on a printer that has one
    if let Some(probe) = probe_text(device, &names, &active, &skipped, found) {
        write_if_changed(&probe_path(plugins_file), &probe)?;
    }
    Ok((active, skipped, before, text))
}

/// ad5x_plugins.py read_quiet: a file's text, None when it can't be read
#[optimize(size)]
pub fn read_quiet(path: &str) -> Option<String> {
    read_regular(path, READ_LIMIT).ok()
}

/// ad5x_plugins.py probe_path
#[optimize(size)]
pub fn probe_path(plugins_file: &str) -> String {
    pyos::join(&pyos::dirname(plugins_file), PROBE_NAME)
}

/// ad5x_plugins.py probe_providers: the plugins in names that provide the probe
#[optimize(size)]
pub fn probe_providers(names: &[String], found: &OrderedMap<Info>) -> Vec<String> {
    names.iter().filter(|n| found.get(n).is_some_and(|i| i.provides.iter().any(|p| p == "probe"))).cloned().collect()
}

/// ad5x_plugins.py probe_text: probe-active.cfg, None on a printer
/// without a probe slot
#[optimize(size)]
pub fn probe_text(device: &Device, enabled: &[String], active: &[String], skipped: &OrderedMap<String>, found: &OrderedMap<Info>) -> Option<String> {
    if device.probe_config.is_empty() {
        return None;
    }
    let mut out = splitlines(PROBE_HEADER);
    let running = probe_providers(active, found);
    let wanted = probe_providers(enabled, found);
    if let Some(r) = running.first() {
        out.push(format!("# The probe: plugin {r}"));
        for (old, new) in PROBE_ALIASES {
            out.extend(["".into(), format!("[gcode_macro {old}]"), format!("description: Old name of {new}"), "gcode:".into(), format!("    {new} {{rawparams}}")]);
        }
    } else if let Some(w) = wanted.first() {
        let why = skipped.get(w).map_or("skipped", |s| s.as_str());
        out.push(format!("# The probe: plugin {w}, which can't run ({}); Kiln's stock probe is left out", words_joined(why)));
    } else {
        out.push(format!("[include {}]", device.probe_config));
    }
    Some(out.join("\n") + "\n")
}

// ---- plugin API 1.23: a probe plugin's sections of printer.cfg's
// SAVE_CONFIG block (plugin.json saved_sections, Kiln be793847) ----

/// A SAVE_CONFIG section: (section_key, its "#*#" lines)
pub type Chunk = (String, Vec<String>);
/// A SAVE_CONFIG block: (lines before the first section, sections)
pub type Block = (Vec<String>, Vec<Chunk>);

/// ad5x_plugins.py autosave_lines: Err the ValueError's text
#[optimize(size)]
pub fn autosave_lines(lines: &[String]) -> std::result::Result<Block, String> {
    let mut pre = Vec::new();
    let mut chunks: Vec<Chunk> = Vec::new();
    for line in lines {
        if !line.starts_with("#*#") || (line.chars().count() >= 4 && !line.starts_with("#*# ")) {
            let head: String = line.chars().take(40).collect();
            return Err(format!("a line in the SAVE_CONFIG block that isn't Klipper's: {}", py::repr_str(&head)));
        }
        let rest: String = line.chars().skip(4).collect();
        let name = py::strip(&rest);
        if let Some(inner) = name.strip_prefix('[').and_then(|n| n.strip_suffix(']')) {
            chunks.push((section_key(inner), vec![line.clone()]));
        } else if let Some(c) = chunks.last_mut() {
            c.1.push(line.clone());
        } else {
            pre.push(line.clone());
        }
    }
    for (_, chunk) in chunks.iter_mut() {
        while chunk.len() > 1 && py::rstrip(chunk.last().unwrap()) == "#*#" {
            chunk.pop();
        }
    }
    Ok((pre, chunks))
}

/// ad5x_plugins.py split_autosave: (head up to and with Klipper's marker,
/// its block), (text, None) without one; Err the ValueError's text
#[optimize(size)]
pub fn split_autosave(text: &str) -> std::result::Result<(String, Option<Block>), String> {
    let Some(pos) = text.find(AUTOSAVE_HEADER) else {
        if text.contains("\n#*# ") {
            return Err("#*# lines without Klipper's SAVE_CONFIG marker".into());
        }
        return Ok((text.to_string(), None));
    };
    let head = &text[..pos + AUTOSAVE_HEADER.len()];
    let body = &text[head.len()..];
    if text[..pos].contains("\n#*# ") || body.contains(py::strip(AUTOSAVE_HEADER)) {
        return Err("the SAVE_CONFIG block is damaged".into());
    }
    let body = body.trim_end_matches('\n');
    let lines: Vec<String> = if body.is_empty() { Vec::new() } else { body.split('\n').map(str::to_string).collect() };
    Ok((head.to_string(), Some(autosave_lines(&lines)?)))
}

/// "\n#*#\n".join("\n".join(c) for k, c in chunks)
#[optimize(size)]
fn chunks_text(chunks: &[Chunk]) -> String {
    chunks.iter().map(|(_, c)| c.join("\n")).collect::<Vec<_>>().join("\n#*#\n")
}

/// ad5x_plugins.py join_autosave
#[optimize(size)]
pub fn join_autosave(head: &str, block: &Block) -> String {
    let (pre, chunks) = block;
    let mut lines = pre.clone();
    if !chunks.is_empty() {
        lines.push(chunks_text(chunks));
    }
    if lines.is_empty() { head.to_string() } else { format!("{head}{}\n", lines.join("\n")) }
}

/// ad5x_plugins.py take_sections: (printer.cfg without the sections keys
/// names, the sections taken, the key of the one after the first taken)
#[optimize(size)]
pub fn take_sections(text: &str, keys: &[String]) -> std::result::Result<(String, Vec<Chunk>, String), String> {
    let (head, block) = split_autosave(text)?;
    let Some((pre, chunks)) = block else { return Ok((text.to_string(), Vec::new(), String::new())) };
    let taken: Vec<Chunk> = chunks.iter().filter(|c| keys.contains(&c.0)).cloned().collect();
    if taken.is_empty() {
        return Ok((text.to_string(), Vec::new(), String::new()));
    }
    let kept: Vec<Chunk> = chunks.iter().filter(|c| !keys.contains(&c.0)).cloned().collect();
    let first = chunks.iter().position(|c| *c == taken[0]).unwrap();
    let nxt = chunks[first + 1..].iter().find(|c| !keys.contains(&c.0)).map(|c| c.0.clone()).unwrap_or_default();
    Ok((join_autosave(&head, &(pre, kept)), taken, nxt))
}

/// ad5x_plugins.py put_sections: the sections taken back, before nxt
/// when it is there, else at the end; a new block when there is none
#[optimize(size)]
pub fn put_sections(text: &str, taken: &[Chunk], nxt: &str) -> std::result::Result<String, String> {
    let (mut head, block) = split_autosave(text)?;
    let (pre, chunks) = match block {
        Some(b) => b,
        None => {
            head = format!("{text}{}{AUTOSAVE_HEADER}", if text.is_empty() || text.ends_with('\n') { "" } else { "\n" });
            (Vec::new(), Vec::new())
        }
    };
    let at = if nxt.is_empty() { chunks.len() } else { chunks.iter().position(|c| c.0 == nxt).unwrap_or(chunks.len()) };
    let mut all: Vec<Chunk> = chunks[..at].to_vec();
    all.extend(taken.iter().cloned());
    all.extend(chunks[at..].iter().cloned());
    Ok(join_autosave(&head, &(pre, all)))
}

/// ad5x_plugins.py saved_text: a plugin's moved-aside sections file
#[optimize(size)]
pub fn saved_text(name: &str, config_file: &str, taken: &[Chunk], nxt: &str, when: &str) -> String {
    let mut out = vec![
        format!("# Kiln OS: plugin {name}'s calibration, the SAVE_CONFIG sections"),
        format!("# Klipper saved for it in {config_file}, moved here when the"),
        format!("# plugin was turned off ({when}). ENABLE_PLUGIN NAME={name} puts them"),
        "# back. docs/plugin-api.md \"Probe plugins\".".to_string(),
    ];
    if !nxt.is_empty() {
        out.push(format!("# next: {nxt}"));
    }
    out.push(chunks_text(taken));
    out.join("\n") + "\n"
}

/// ad5x_plugins.py read_saved: saved_text's file as (sections, next)
#[optimize(size)]
pub fn read_saved(text: &str) -> std::result::Result<(Vec<Chunk>, String), String> {
    let mut nxt = String::new();
    let mut lines = Vec::new();
    for line in text.split('\n') {
        if let Some(n) = line.strip_prefix("# next: ") {
            nxt = section_key(n);
        } else if line.starts_with("#*#") {
            lines.push(line.to_string());
        }
    }
    Ok((autosave_lines(&lines)?.1, nxt))
}

/// ad5x_plugins.py read_printer_cfg: printer.cfg's text for an edit;
/// Err the OSError's or ValueError's text
#[optimize(size)]
pub fn read_printer_cfg(path: &str) -> std::result::Result<String, String> {
    let text = read_regular(path, PRINTER_CFG_LIMIT + 1).map_err(|e| e.text().to_string())?;
    if text.len() > PRINTER_CFG_LIMIT {
        return Err(format!("bigger than {PRINTER_CFG_LIMIT} bytes"));
    }
    Ok(text)
}

/// ad5x_plugins.py uses_active: the factory config includes
/// plugins-active.cfg (True when it can't be read)
#[optimize(size)]
pub fn uses_active(factory_cfg: &str) -> bool {
    match read_regular(factory_cfg, READ_LIMIT) {
        Ok(t) => t.contains("plugins-activ"),
        Err(_) => true,
    }
}

/// ad5x_plugins.py sync_ifs_mcu: Kiln's IFS pins linked into mcu_dir while
/// the IFS answers as Klipper and no enabled plugin owns it, else the link
/// removed. Ok(true) when it changed; Err: the OSError's str()
#[optimize(size)]
pub fn sync_ifs_mcu(names: &[String], found: &OrderedMap<Info>, mcu_dir: &str, flag: &str, cfg: &str) -> std::result::Result<bool, String> {
    let want = Path::new(flag).exists() && ifs_owners(names, found).is_empty();
    let link = pyos::join(mcu_dir, &pyos::split(cfg).1);
    if want == std::fs::symlink_metadata(&link).is_ok() {
        return Ok(false);
    }
    if want {
        std::os::unix::fs::symlink(cfg, &link).map_err(|e| kiln_py::os_error2(&e, cfg, &link))?;
    } else {
        std::fs::remove_file(&link).map_err(|e| kiln_py::os_error(&e, &link))?;
    }
    Ok(true)
}

/// ad5x_plugins.py touches_moonraker: a plugin whose switch changes what
/// Moonraker loads
#[optimize(size)]
pub fn touches_moonraker(info: Option<&Info>) -> bool {
    info.is_some_and(|i| i.moonraker || i.python || i.components)
}

/// ad5x_plugins.py collisions
#[optimize(size)]
pub fn collisions(names: &[String], found: &OrderedMap<Info>, ifs_flag: &str) -> Vec<String> {
    let mut msgs = Vec::new();
    let mut owners: [OrderedMap<String>; 3] = [OrderedMap::new(), OrderedMap::new(), OrderedMap::new()];
    for name in plan(names, found, None, ifs_flag).0 {
        let info = found.get(&name).unwrap();
        let d = &info.dir;
        let kinds = [
            if info.components { module_names(&pyos::join(d, "moonraker/components")) } else { Vec::new() },
            if info.python { module_names(&pyos::join(d, "python")) } else { Vec::new() },
            cfg_files(d, &info.parts_on).iter().flat_map(|path| cfg_sections(path)).collect(),
        ];
        for (kind, items) in kinds.iter().enumerate() {
            for item in items {
                if !owners[kind].contains(item) {
                    owners[kind].insert(item, name.clone());
                }
                let first = owners[kind].get(item).unwrap().clone();
                if first == name {
                    continue;
                }
                match kind {
                    0 => msgs.push(format!("Plugins {first} and {name} both have Moonraker component {item}: Moonraker loads {first}'s")),
                    1 => msgs.push(format!("Plugins {first} and {name} both have python/{item}: {first}'s is imported")),
                    _ => {
                        if !info.requires.contains(&first) {
                            msgs.push(format!("Plugins {first} and {name} both define [{item}]: {name}'s options replace {first}'s"));
                            owners[kind].insert(item, name.clone());
                        }
                    }
                }
            }
        }
    }
    msgs
}

/// ad5x_plugins.py ifs_owners
#[optimize(size)]
pub fn ifs_owners(names: &[String], found: &OrderedMap<Info>) -> Vec<String> {
    names.iter().filter(|n| found.get(n).is_some_and(|i| i.owns_ifs && i.error.is_none())).cloned().collect()
}

// ad5x_plugins.py is_core_module: klippy's extras (and Kiln's), any case.
// From kiln-config's list of klippy modules, not the directory itself, so
// a directory there without __init__.py isn't seen.
#[optimize(size)]
fn is_core_module(m: &str) -> bool {
    let low = m.to_lowercase();
    KLIPPY_MODULES.iter().any(|k| k.name.to_lowercase() == low)
}

/// ad5x_plugins.AD5XPlugins as far as the config goes (kiln-host's
/// runtime takes it over)
pub struct AD5XPlugins {
    pub plugins_file: String,
    pub moonraker_file: String,
    pub shipped_dir: String,
    pub user_dir: String,
    pub staging_dir: String,
    pub catalog_file: String,
    /// catalog_download (None: the default rule, resolve_download)
    pub catalog_download: Option<String>,
    pub catalog_key_file: String,
    pub restart_file: String,
    pub ifs_mcu_dir: String,
    pub ifs_flag: String,
    pub generic_ifs_cfg: String,
    pub factory_cfg: String,
    pub roots_dir: String,
    pub agent_dir: String,
    pub uses_active: bool,
    /// the catalog as this printer offers it (shown_catalog); catalog_all:
    /// every entry, for is_official (Kiln 602b2fc6 _read_catalog)
    pub catalog: OrderedMap<CatalogEntry>,
    pub catalog_all: OrderedMap<CatalogEntry>,
    pub found: OrderedMap<Info>,
    pub loaded: Vec<String>,
    pub active: Vec<String>,
    pub skipped: Vec<(String, String)>,
    pub warnings: Vec<String>,
    pub modules: Vec<String>,
    pub ifs_owner: String,
    /// S61klipper's record (stage 8 H1): the host, why, the record
    pub host_file: String,
    pub host: String,
    pub host_reason: String,
    pub host_record: Option<Json>,
    /// plugin API 1.22: device.json, the probe's answers, the feature
    /// registry; the printer read from them; the owner's confirmations
    pub device_files: (String, String, String),
    pub device: Device,
    pub confirm_file: String,
    /// plugin API 1.23: probe plugins' calibration moved aside
    pub saved_dir: String,
}

struct Ctx<'a> {
    p: &'a mut Printer,
    warnings: Vec<String>,
}

impl Ctx<'_> {
    // AD5XPlugins._warn
    #[optimize(size)]
    fn warn(&mut self, msg: &str) {
        self.p.shared.log_warning(&format!("ad5x_plugins: {msg}"));
        self.warnings.push(msg.to_string());
        self.p.lookup_object_opt("configfile");
        self.p.shared.runtime_warning(msg);
    }
}

/// The config shape (kiln-host's runtime module calls it first)
#[optimize(size)]
pub fn ad5x_plugins_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    load_config(p, config)
}

// ad5x_plugins.py AD5XPlugins.__init__
#[optimize(size)]
fn load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    p.lookup_object("gcode")?;
    let plugins_file = config.get("plugins_file").d(pyos::join(CONFIG_DIR, "plugins.cfg")).s()?;
    let moonraker_file = config.get("moonraker_file").d(pyos::join(CONFIG_DIR, "moonraker-plugins.conf")).s()?;
    let shipped_dir = config.get("shipped_dir").d(SHIPPED_DIR).s()?;
    let user_dir = config.get("user_dir").d(USER_DIR).s()?;
    let staging_dir = config.get("staging_dir").d("/home/klipper/printer_data/plugin-staging").s()?;
    let catalog_file = config.get("catalog_file").d(CATALOG_FILE).s()?;
    // plugin API 1.17: a fetched catalog (UPDATE_PLUGIN_CATALOG)
    let catalog_download = config.get("catalog_download").none().os()?;
    let catalog_key_file = config.get("catalog_key_file").d(CATALOG_KEY_FILE).s()?;
    let restart_file = config.get("moonraker_restart_file").d("/data/ad5x/kiln-update/restart-moonraker").s()?;
    let ifs_mcu_dir = config.get("ifs_mcu_dir").d("/run/ad5x/ifs-mcu").s()?;
    let ifs_flag = config.get("ifs_klipper_flag").d(IFS_KLIPPER_FLAG).s()?;
    let generic_ifs_cfg = config.get("generic_ifs_cfg").d("/usr/share/ad5x/config/generic-flashforge-ifs.cfg").s()?;
    let factory_cfg = config.get("factory_cfg").d(FACTORY_CFG).s()?;
    let roots_dir = config.get("plugins_root_dir").d(PLUGINS_ROOT_DIR).s()?;
    let agent_dir = config.get("agent_dir").d("/data/ad5x/kiln-update").s()?;
    // the Klipper host S61klipper started and why (stage 8 H1)
    let host_file = config.get("host_file").d(HOST_FILE).s()?;
    // PLUGIN_API_VERSION of the paired klippy, before the scan checks it
    init_plugin_api_version(&super::heaters::klippy_dir(p));
    let (host, host_reason, host_record) = read_host(&host_file);
    // the printer (plugin API 1.22): device.json, the answers of its
    // probe, the feature registry
    let device_files = (
        config.get("device_file").d(DEVICE_JSON).s()?,
        config.get("device_features_file").d(DEVICE_FEATURES).s()?,
        config.get("features_file").d(FEATURES_FILE).s()?,
    );
    let confirm_file = pyos::join(&user_dir, CONFIRM_NAME);
    // plugin API 1.23: probe plugins' calibration moved aside
    let saved_dir = config.get("saved_dir").d(pyos::join(&pyos::dirname(&plugins_file), SAVED_DIR_NAME)).s()?;
    let device = read_device(&device_files.0, &device_files.1, &device_files.2);
    // _read_catalog: every entry, and the ones this printer offers
    let catalog_all = read_catalog(&catalog_file, catalog_download.as_deref());
    let catalog = shown_catalog(&catalog_all, &device);
    let found = scan(&shipped_dir, &user_dir, &roots_dir, &catalog_file, catalog_download.as_deref(), &device);
    let loaded = read_enabled(&p.shared, &plugins_file).0;
    let (active, skipped) = plan(&loaded, &found, Some((&shipped_dir, &user_dir)), &ifs_flag);
    let ifs_owner = ifs_owners(&active, &found).into_iter().next().unwrap_or_default();
    for cmd in ["ENABLE_PLUGIN", "DISABLE_PLUGIN", "LIST_PLUGINS"] {
        p.register_command_not_ready(cmd)?;
    }
    let mut cx = Ctx { p, warnings: Vec::new() };
    // _start_active
    let uses_active = uses_active(&factory_cfg);
    let parts = if uses_active { "config, extras and Moonraker part" } else { "extras and Moonraker part" };
    for name in &loaded {
        if let Some(why) = skipped.get(name) {
            cx.warn(&format!("Plugin {name} skipped: {why}. Its {parts} are not loaded (DISABLE_PLUGIN NAME={name})"));
        }
    }
    for msg in collisions(&loaded, &found, &ifs_flag) {
        cx.warn(&msg);
    }
    // _ACTIVE_SOURCE.update(...): before_config_read's paths from now on
    ACTIVE_SOURCE.with(|a| {
        *a.borrow_mut() = Some(ActiveSource {
            plugins_file: plugins_file.clone(),
            shipped_dir: shipped_dir.clone(),
            user_dir: user_dir.clone(),
            factory_cfg: factory_cfg.clone(),
            catalog_file: catalog_file.clone(),
            ifs_flag: ifs_flag.clone(),
            device_files: device_files.clone(),
        })
    });
    if uses_active {
        let dirs = (shipped_dir.as_str(), user_dir.as_str());
        let probe = probe_path(&plugins_file);
        let probe_before = read_quiet(&probe);
        // (before, text, the probe slot after)
        let res = if runtime() {
            // write_active
            let shared = cx.p.shared.clone();
            write_active(&plugins_file, dirs, &found, &ifs_flag, &device, &|m| shared.log_warning(m)).map(|a| (a.2, a.3, read_quiet(&probe)))
        } else {
            // compared, not written
            let (names, lines) = read_enabled(&cx.p.shared, &plugins_file);
            let (active2, skipped2) = plan(&names, &found, Some(dirs), &ifs_flag);
            let after = probe_text(&device, &names, &active2, &skipped2, &found).or_else(|| read_quiet(&probe));
            Ok((read_regular(&active_path(&plugins_file), READ_LIMIT).ok(), active_text(&lines, &skipped2, &found), after))
        };
        match res {
            Ok((Some(b), text, _)) if effective_lines(&b) != effective_lines(&text) => {
                cx.warn(&format!("Plugins changed after Klipper read {ACTIVE_NAME}; RESTART to load them as plugins.cfg says"));
            }
            Ok((_, _, after)) => {
                // effective_lines(read_quiet(probe)): None reads as no lines
                if let Some(pb) = &probe_before
                    && effective_lines(pb) != effective_lines(after.as_deref().unwrap_or(""))
                {
                    cx.warn(&format!("The probe changed after Klipper read {PROBE_NAME}; RESTART to load it as plugins.cfg says"));
                }
            }
            Err(e) => cx.p.log(Level::Info, &format!("ad5x_plugins: can't write {}: {e}", active_path(&plugins_file))),
        }
    }
    // _start_host (stage 8 H1)
    if let Some(rec) = &host_record {
        let fallback = rec.get("fallback").is_some_and(json_truthy);
        if host == "klippy" && !host_reason.is_empty() && (fallback || !rec.get("default").is_some_and(json_truthy)) {
            cx.warn(&host_warning_text(&host_reason, fallback));
        } else if host == "klippy" && !host_reason.is_empty() {
            // kiln-host on by the device's default only, and something
            // keeps Python klippy: no warning for a choice the owner never
            // made (Kiln 1.21)
            cx.p.log(Level::Info, &format!("ad5x_plugins: Python klippy, not kiln-host (the device's default): {host_reason}"));
        } else {
            cx.p.log(Level::Info, &format!("ad5x_plugins: Klipper host {host} (S61klipper's choice)"));
        }
    }
    // _check_ifs_owner (runtime: sync_ifs_mcu; else: would the link change?)
    let owners = ifs_owners(&active, &found);
    let changed = if runtime() {
        match sync_ifs_mcu(&active, &found, &ifs_mcu_dir, &ifs_flag, &generic_ifs_cfg) {
            Ok(c) => c,
            Err(e) => {
                cx.p.log(Level::Info, &format!("ad5x_plugins: can't update {ifs_mcu_dir}: {e}"));
                false
            }
        }
    } else {
        let want = Path::new(&ifs_flag).exists() && owners.is_empty();
        let link = pyos::join(&ifs_mcu_dir, &pyos::split(&generic_ifs_cfg).1);
        want != std::fs::symlink_metadata(&link).is_ok()
    };
    if changed {
        let who = match owners.first() {
            Some(o) => format!("plugin {o}"),
            None => "Kiln's IFS module".into(),
        };
        return Err(Error::config(format!("The IFS changed hands ({who}); RESTART to load its pins")));
    }
    if !owners.is_empty()
        && let Some(o) = cx.p.lookup_object_opt("ifs")
        && o.downcast_ref::<PyNone>().is_none()
    {
        return Err(Error::config(format!("Plugin {} drives the IFS: its plugin.cfg must set [ifs] enable: False", owners[0])));
    }
    // _check_probe (plugin API 1.23): a probe plugin on that can't run
    // stops the start (the stock probe was left out of the slot)
    if !device.probe_config.is_empty() {
        let wanted = probe_providers(&loaded, &found);
        if let Some(w) = wanted.first()
            && probe_providers(&active, &found).is_empty()
        {
            let why = skipped.get(w).map_or("skipped", |s| s.as_str());
            return Err(Error::config(format!(
                "Plugin {w} provides the probe but can't run: {why}. Kiln's stock probe is not loaded in its place. Fix that, or DISABLE_PLUGIN NAME={w} to go back to the stock probe"
            )));
        }
    }
    let modules = load_extras(&mut cx, config, &active, &found)?;
    let p = cx.p;
    for cmd in ["INSTALL_PLUGIN", "UPDATE_PLUGIN", "REMOVE_PLUGIN", "UPDATE_PLUGIN_CATALOG"] {
        p.register_command(cmd)?;
    }
    let obj: Object = Rc::new(AD5XPlugins {
        plugins_file,
        moonraker_file,
        shipped_dir,
        user_dir,
        staging_dir,
        catalog_file,
        catalog_download,
        catalog_key_file,
        restart_file,
        ifs_mcu_dir,
        ifs_flag,
        generic_ifs_cfg,
        factory_cfg,
        roots_dir,
        agent_dir,
        uses_active,
        catalog,
        catalog_all,
        found: found.clone(),
        loaded,
        active,
        skipped: skipped.iter().map(|(k, v)| (k.clone(), v.clone())).collect(),
        warnings: cx.warnings,
        modules,
        ifs_owner,
        host_file,
        host,
        host_reason,
        host_record,
        device_files,
        device,
        confirm_file,
        saved_dir,
    });
    // load_config: Kiln's name too, printer.kiln_plugins on the AD5X (Kiln
    // 1.21, docs/devices.md "Kiln names")
    if config.get_name() == "ad5x_plugins" {
        p.add_object("kiln_plugins", obj.clone())?;
    }
    Ok(obj)
}

// ad5x_plugins.py AD5XPlugins._load_extras: the plugin modules ("wanted":
// extras/, "lazy": module_dirs) and objects for their config sections
#[optimize(size)]
fn load_extras(cx: &mut Ctx, config: &ConfigWrapper, active: &[String], found: &OrderedMap<Info>) -> Result<Vec<String>> {
    let mut wanted: Vec<(String, String)> = Vec::new(); // module -> plugin
    let mut wanted_files: Vec<(String, String)> = Vec::new(); // module -> its path
    let mut lazy: Vec<(String, String)> = Vec::new();
    let mut seen: Vec<(String, (String, String))> = Vec::new();
    for name in active {
        let info = found.get(name).unwrap();
        let mut dirs: Vec<(String, bool)> = Vec::new(); // (dir, is_lazy)
        if info.extras {
            dirs.push((pyos::join(&info.dir, "extras"), false));
        }
        for d in &info.module_dirs {
            let rel = d[info.dir.len()..].trim_start_matches('/').to_string();
            if !isdir(d) {
                cx.warn(&format!("Plugin {name}: module folder {rel} is missing, its modules are not loaded"));
            } else if !inside(d, &info.dir) {
                cx.warn(&format!(
                    "Plugin {name}: module folder {rel} leads out of the plugin folder (a link), its modules are not loaded"
                ));
            } else {
                dirs.push((d.clone(), true));
            }
        }
        for (ext, is_lazy) in dirs {
            let rel = ext[info.dir.len()..].trim_start_matches('/').to_string();
            for (m, f) in extras_modules(&ext) {
                if !module_ok(&m) {
                    continue;
                }
                if is_lazy && !inside(&pyos::join(&ext, &f), &info.dir) {
                    cx.warn(&format!("Plugin {name}: {rel}/{f} leads out of the plugin folder (a link), not loaded"));
                    continue;
                }
                if is_core_module(&m) {
                    return Err(Error::config(format!("Plugin {name}: {rel}/{f} has the name of a Klipper module; rename it")));
                }
                if let Some((_, (other, ofile))) = seen.iter().find(|(k, _)| *k == m.to_lowercase()) {
                    return Err(Error::config(if other != name {
                        format!("Plugins {other} and {name} both have a module {m}")
                    } else {
                        format!("Plugin {name} has module {m} twice ({rel}/{f}, {ofile})")
                    }));
                }
                seen.push((m.to_lowercase(), (name.clone(), format!("{rel}/{f}"))));
                if !is_lazy {
                    wanted_files.retain(|(k, _)| *k != m);
                    wanted_files.push((m.clone(), pyos::join(&ext, &f)));
                }
                let into = if is_lazy { &mut lazy } else { &mut wanted };
                match into.iter_mut().find(|(k, _)| *k == m) {
                    Some(e) => e.1 = name.clone(),
                    None => into.push((m.clone(), name.clone())),
                }
            }
        }
    }
    kiln_py::sort(&mut wanted);
    let mut modules: Vec<(String, Module)> = Vec::new();
    for (m, name) in &wanted {
        match cx.p.registry.plugin(m) {
            Some(md) => {
                // a native port only runs the file version it follows
                let path = &wanted_files.iter().find(|(k, _)| k == m).unwrap().1;
                if let Err(why) = native_check(m, path) {
                    // (located at the plugin's file, not [ad5x_plugins])
                    return Err(Error::not_ported(&format!("its module extras/{m} ({why})")).locate(&format!("plugin {name}"), Some(path)));
                }
                modules.push((m.clone(), md))
            }
            None => {
                let path = &wanted_files.iter().find(|(k, _)| k == m).unwrap().1;
                return Err(Error::not_ported(&format!("its module extras/{m}")).locate(&format!("plugin {name}"), Some(path)));
            }
        }
    }
    if modules.is_empty() && lazy.is_empty() {
        return Ok(Vec::new());
    }
    for section in config.get_prefix_sections("") {
        let sname = section.get_name().to_string();
        let parts: Vec<&str> = sname.split(py::isspace).filter(|s| !s.is_empty()).collect();
        let first = parts.first().copied().unwrap_or("");
        let md = modules.iter().find(|(k, _)| k == first).map(|(_, m)| *m);
        let is_lazy = lazy.iter().any(|(k, _)| k == first);
        if md.is_none() && !is_lazy {
            continue;
        }
        // AD5XPlugins._load_object (via _module)
        let Some(md) = md else {
            return Err(Error::not_ported(&format!("plugin module {first} (module_dirs)")).locate(&sname, config.origin(&sname).as_deref()));
        };
        if cx.p.lookup_object_opt(&sname).is_some() {
            cx.p.load_object(config, &sname)?;
            continue;
        }
        let init: Option<LoadFn> = if parts.len() > 1 { md.load_config_prefix } else { md.load_config };
        let Some(init) = init else {
            return Err(Error::config(format!("Unable to load module '{sname}'")));
        };
        let obj = init(cx.p, &config.getsection(&sname))?;
        cx.p.add_object(&sname, obj)?;
    }
    Ok(modules.into_iter().map(|(k, _)| k).collect())
}

/// ad5x_nozzle_guard.NozzleGuard as far as the config goes
pub struct NozzleGuard {
    pub threshold: f64,
    pub samples: i64,
    pub rate: f64,
    pub settle_time: f64,
    pub enabled: bool,
}

// klipper/plugins/nozzle-guard/extras/ad5x_nozzle_guard.py
// NozzleGuard.__init__ (and its klippy:connect check for [ad5x_weight])
#[optimize(size)]
fn nozzle_guard_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    p.lookup_object("gcode")?;
    let threshold = config.getfloat("threshold").d(300.).above(20.).f()?;
    let samples = config.getint("samples").d(3).minval(1).maxval(20).i()?;
    let rate = config.getfloat("rate").d(5.).minval(1.).maxval(10.).f()?;
    let settle_time = config.getfloat("settle_time").d(2.).minval(0.).f()?;
    let enabled = config.getboolean("enabled").d(true).b()?;
    plugin_event_handler(
        p,
        "klippy:connect",
        Rc::new(|p: &mut Printer, _| {
            if p.lookup_object_opt("ad5x_weight").is_none() {
                return Err(Error::config("nozzle-guard needs [ad5x_weight] with background reading (Kiln OS plugin API 1.10)"));
            }
            p.lookup_object_opt("pause_resume");
            Ok(None)
        }),
    );
    // runtime handlers: weight samples, homing begin and end, a file
    // loaded for printing (nozzle-guard 1.1.0)
    for ev in [
        "ad5x_weight:sample",
        "homing:homing_move_begin",
        "homing:home_rails_begin",
        "homing:homing_move_end",
        "homing:home_rails_end",
        "virtual_sdcard:reset_file",
    ] {
        plugin_event_handler(p, ev, Rc::new(|_p: &mut Printer, _| Ok(None)));
    }
    p.register_command("NOZZLE_GUARD")?;
    Ok(Rc::new(NozzleGuard { threshold, samples, rate, settle_time, enabled }))
}

/// printer.register_event_handler from a plugin module, traced as
/// config_trace.py traces the handlers of modules outside klippy's tree
#[optimize(size)]
fn plugin_event_handler(p: &mut Printer, event: &str, cb: Handler) {
    p.shared.rec("register_event_handler", vec![("event", serde_json::json!(event))]);
    p.register_event_handler(event, cb);
}

/// spoolman_slots.SpoolmanSlots as far as the config goes
pub struct SpoolmanSlots {
    /// spool id per IFS slot (SLOTS = 1..4), None when empty
    pub spools: std::cell::RefCell<[Option<i64>; 4]>,
}

// kiln-spoolman (fb87760) extras/spoolman_slots.py SpoolmanSlots.__init__:
// no config options; the klippy:connect handler (_load) reads the save
// variable, ifs:loaded (_loaded) sets the active spool at runtime
#[optimize(size)]
fn spoolman_slots_load_config(p: &mut Printer, _config: &ConfigWrapper) -> Result<Object> {
    p.lookup_object("gcode")?;
    let obj = Rc::new(SpoolmanSlots { spools: std::cell::RefCell::new([None; 4]) });
    let o = obj.clone();
    plugin_event_handler(
        p,
        "klippy:connect",
        Rc::new(move |p: &mut Printer, _| {
            // SpoolmanSlots._load: save_variables' values aren't kept by
            // kiln-config's shape, so the slots stay empty
            p.lookup_object_opt("save_variables");
            *o.spools.borrow_mut() = [None; 4];
            Ok(None)
        }),
    );
    // SpoolmanSlots._loaded (runtime: the active spool through Moonraker)
    plugin_event_handler(p, "ifs:loaded", Rc::new(|_p: &mut Printer, _| Ok(None)));
    p.register_command("SPOOLMAN_SET_SLOT")?;
    p.register_command("SPOOLMAN_SLOTS")?;
    Ok(obj)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[optimize(size)]
    fn include_lines() {
        assert_eq!(include_name("[include /usr/share/ad5x/plugins/nopoop/plugi[n].cfg]"), Some("nopoop".into()));
        assert_eq!(include_name("  [include x/a.b/plugin.cfg]  "), Some("a.b".into()));
        assert_eq!(include_name("[include plugin.cfg]"), None);
        assert_eq!(include_name("#[include /a/b/plugin.cfg]"), None);
        assert_eq!(include_name("[include/a/b/plugin.cfg]"), None);
    }

    // ad5x_plugins.py old_urls (test_ad5x_plugins.py "read_catalog:
    // old_urls not https/file:// left out"): only https/file:// strings
    // of a list, without a newline; anything else is []
    #[test]
    #[optimize(size)]
    fn catalog_old_urls_as_python() {
        let v: Json = serde_json::from_str(r#"["https://a/b.git", "http://a/c", "git@a:b", 5, "file:///x", "https://a/d\n.git", null, ["https://a/e"]]"#).unwrap();
        assert_eq!(old_urls(Some(&v)), ["https://a/b.git", "file:///x"]);
        let v: Json = serde_json::from_str(r#""https://a/b.git""#).unwrap();
        assert!(old_urls(Some(&v)).is_empty());
        assert!(old_urls(None).is_empty());
        let d = tmpdir("oldurls");
        let cat = format!("{d}/cat.json");
        std::fs::write(&cat, r#"{"plugins": [{"name": "m", "url": "https://x/new.git", "old_urls": ["https://x/old.git", "ssh://x/o.git"]}, {"name": "n", "url": "https://x/n.git", "old_urls": {"a": 1}}]}"#).unwrap();
        let c = read_catalog(&cat, None);
        assert_eq!(c.get("m").unwrap().old_urls, ["https://x/old.git"]);
        assert!(c.get("n").unwrap().old_urls.is_empty());
    }

    // ad5x_plugins.py catalog_meta, effective_catalog, catalog_info and
    // read_catalog's download (plugin API 1.17): the values CPython gives
    // for the same files (test_ad5x_plugins.py run_catalog_updates covers
    // the flow; these the edges: `$` before "\n", Unicode \d, bool and
    // float serials, a download without valid entries)
    #[test]
    #[optimize(size)]
    fn catalog_meta_as_python() {
        let d = tmpdir("meta");
        let cases: [(Option<&str>, Option<&str>, i64); 11] = [
            (None, None, 0),
            (Some("[1]"), None, 0),
            (Some(r#"{"os_line": "1.2", "serial": 5}"#), Some("1.2"), 5),
            (Some(r#"{"os_line": "1.2\n", "serial": true}"#), Some("1.2\n"), 0),
            (Some("{\"os_line\": \"\u{661}.\u{662}\", \"serial\": -1}"), Some("\u{661}.\u{662}"), 0),
            (Some(r#"{"os_line": "1.2.3", "serial": 5.0}"#), None, 0),
            (Some(r#"{"os_line": 1.2, "serial": "7"}"#), None, 0),
            (Some(r#"{"os_line": "1.", "serial": 3}"#), None, 3),
            (Some(r#"{"os_line": "1.2", "serial": 5"#), None, 0),
            (Some(r#"{"os_line": "12.34", "serial": 0}"#), Some("12.34"), 0),
            (Some("{\"os_line\": \"\u{b2}.1\", \"serial\": 2}"), None, 2),
        ];
        for (i, (text, line, serial)) in cases.iter().enumerate() {
            let p = format!("{d}/m{i}.json");
            if let Some(t) = text {
                std::fs::write(&p, t).unwrap();
            }
            assert_eq!(catalog_meta(&p), (line.map(str::to_string), *serial), "case {i}");
        }
        let img = format!("{d}/img.json");
        std::fs::write(&img, r#"{"os_line": "1.2", "serial": 1, "plugins": [{"name": "a", "url": "https://x/a.git"}]}"#).unwrap();
        let url = "https://raw.githubusercontent.com/kilnos-labs/kiln-catalog/main/1.2.json";
        for (k, text, used) in [
            ("newer", r#"{"os_line": "1.2", "serial": 2, "plugins": [{"name": "b", "url": "https://x/b.git"}]}"#, true),
            ("same", r#"{"os_line": "1.2", "serial": 1, "plugins": [{"name": "b", "url": "https://x/b.git"}]}"#, false),
            ("other", r#"{"os_line": "1.3", "serial": 9, "plugins": [{"name": "b", "url": "https://x/b.git"}]}"#, false),
            ("empty", r#"{"os_line": "1.2", "serial": 9, "plugins": [{"name": "B", "url": "https://x/b.git"}]}"#, false),
        ] {
            let p = format!("{d}/{k}.json");
            std::fs::write(&p, text).unwrap();
            assert_eq!(effective_catalog(&img, &p) == p, used, "{k}");
            let names: Vec<String> = read_catalog(&img, Some(&p)).keys().cloned().collect();
            assert_eq!(names, [if used { "b" } else { "a" }], "{k}");
            let want = CatalogInfo {
                source: if used { "download" } else { "image" }.into(),
                os_line: "1.2".into(),
                serial: if used { 2 } else { 1 },
                url: url.into(),
            };
            assert_eq!(catalog_info(&img, Some(&p)), want, "{k}");
        }
        // None for a path that isn't CATALOG_FILE: no download; '' none
        let image_info = CatalogInfo { source: "image".into(), os_line: "1.2".into(), serial: 1, url: url.into() };
        assert_eq!(read_catalog(&img, None).keys().cloned().collect::<Vec<_>>(), ["a"]);
        assert_eq!(catalog_info(&img, None), image_info);
        assert_eq!(catalog_info(&img, Some("")), image_info);
        assert_eq!(resolve_download(CATALOG_FILE, None), CATALOG_DOWNLOAD);
        assert_eq!(resolve_download(CATALOG_FILE, Some("")), "");
        assert_eq!(resolve_download(&img, None), "");
        // an image catalog without os_line: never a download, no url
        let noline = format!("{d}/noline.json");
        std::fs::write(&noline, r#"{"serial": 1, "plugins": []}"#).unwrap();
        let newer = format!("{d}/newer.json");
        assert_eq!(effective_catalog(&noline, &newer), noline);
        assert_eq!(catalog_info(&noline, Some(&newer)), CatalogInfo { source: "image".into(), os_line: String::new(), serial: 1, url: String::new() });
        let _ = std::fs::remove_dir_all(&d);
    }

    // ad5x_plugins.py head_commit (CPython's values for the same .git
    // folders) and scan's 'update'
    #[test]
    #[optimize(size)]
    fn head_commit_and_update_as_python() {
        let a = "0123456789abcdef0123456789abcdef01234567";
        let b = "89abcdef0123456789abcdef0123456789abcdef";
        let d = tmpdir("head");
        let mk = |name: &str, files: &[(&str, String)]| {
            let p = format!("{d}/{name}");
            for (f, t) in files {
                let fp = format!("{p}/.git/{f}");
                std::fs::create_dir_all(Path::new(&fp).parent().unwrap()).unwrap();
                std::fs::write(&fp, t).unwrap();
            }
            p
        };
        let r = |s: &str| s.to_string();
        let cases: Vec<(&str, Vec<(&str, String)>, &str)> = vec![
            ("detached", vec![("HEAD", format!("{a}\n"))], a),
            ("loose", vec![("HEAD", r("ref: refs/heads/main\n")), ("refs/heads/main", format!("{b}\n"))], b),
            ("packed", vec![("HEAD", r("ref: refs/heads/main\n")), ("packed-refs", format!("# pack-refs with: peeled fully-peeled sorted\n{a} refs/heads/other\n{b} refs/heads/main\n^{a}\n"))], b),
            ("badloose", vec![("HEAD", r("ref: refs/heads/main\n")), ("refs/heads/main", r("junk\n")), ("packed-refs", format!("{b} refs/heads/main\n"))], ""),
            ("missing", vec![("HEAD", r("ref: refs/heads/main\n"))], ""),
            ("short", vec![("HEAD", r(&a[..39]))], ""),
            ("upper", vec![("HEAD", a.to_uppercase())], ""),
            ("notref", vec![("HEAD", r("ref: heads/main\n")), ("heads/main", r(a))], ""),
            ("doubleslash", vec![("HEAD", r("ref: refs//heads/main\n")), ("refs/heads/main", r(a))], a),
            ("packedspace", vec![("HEAD", r("  ref: refs/heads/x  \n")), ("packed-refs", format!("{a}\u{3000}refs/heads/x\n"))], a),
        ];
        for (name, files, want) in &cases {
            assert_eq!(head_commit(&mk(name, files)), *want, "{name}");
        }
        assert_eq!(head_commit(&format!("{d}/nothing")), "");
        // scan: 'update' only for a pinned install whose HEAD is known and
        // isn't the catalog's commit
        let user = format!("{d}/user");
        let plugin = |name: &str, head: &str, pinned: bool| {
            let p = format!("{user}/{name}");
            std::fs::create_dir_all(format!("{p}/.git")).unwrap();
            std::fs::write(format!("{p}/plugin.cfg"), "").unwrap();
            std::fs::write(format!("{p}/plugin.json"), format!("{{\"name\": \"{name}\"}}")).unwrap();
            std::fs::write(format!("{p}/.git/HEAD"), head).unwrap();
            std::fs::write(format!("{p}/.git/config"), if pinned { "[kiln]\n\tpinned = true\n" } else { "" }).unwrap();
        };
        plugin("behind", a, true);
        plugin("current", b, true);
        plugin("unknown", "ref: refs/heads/gone\n", true);
        plugin("unpinned", a, false);
        plugin("nocommit", a, true);
        let cat = format!("{d}/cat.json");
        let entry = |n: &str, c: &str| format!(r#"{{"name": "{n}", "url": "https://x/{n}.git", "commit": "{c}"}}"#);
        std::fs::write(
            &cat,
            format!(
                r#"{{"plugins": [{}, {}, {}, {}, {{"name": "nocommit", "url": "https://x/n.git"}}]}}"#,
                entry("behind", b),
                entry("current", b),
                entry("unknown", b),
                entry("unpinned", b)
            ),
        )
        .unwrap();
        let none = format!("{d}/none");
        let found = scan(&none, &user, &none, &cat, None, &read_device("", "", ""));
        let commits: Vec<&str> = found.iter().map(|(_, i)| i.commit.as_str()).collect();
        assert_eq!(commits, [a, b, a, "", a]);
        let got: Vec<(String, bool, bool)> = found.iter().map(|(n, i)| (n.clone(), i.pinned, i.update)).collect();
        let want: Vec<(String, bool, bool)> = [("behind", true, true), ("current", true, false), ("nocommit", true, false), ("unknown", true, false), ("unpinned", false, false)]
            .iter()
            .map(|(n, p, u)| (n.to_string(), *p, *u))
            .collect();
        assert_eq!(got, want);
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    #[optimize(size)]
    fn versions() {
        for offered in ["1.12", "1.13"] {
            assert!(api_compatible_with("1.0", offered));
            assert!(api_compatible_with("", offered));
            assert!(api_compatible_with("1.12", offered));
            assert!(!api_compatible_with("2.0", offered));
            assert!(!api_compatible_with("x", offered));
        }
        assert!(!api_compatible_with("1.13", "1.12"));
        assert!(api_compatible_with("1.13", "1.13"));
        assert!(!api_compatible_with("1.14", "1.13"));
        assert!(!api_compatible_with("1.0", "x"));
    }

    // PLUGIN_API_VERSION is this tree's ad5x_plugins.py's; the paired
    // klippy's line is read as Python has it (v1.2's 1.13), what isn't a
    // plain literal is not
    #[test]
    #[optimize(size)]
    fn plugin_api_version_from_ad5x_plugins_py() {
        let tree = include_str!("../../../../data/kiln-extras/common/extras/ad5x_plugins.py");
        assert_eq!(parse_plugin_api_version(tree).as_deref(), Some(PLUGIN_API_VERSION));
        let v12 = tree.replace(&format!("PLUGIN_API_VERSION = \"{PLUGIN_API_VERSION}\""), "PLUGIN_API_VERSION = \"1.13\"");
        assert_eq!(parse_plugin_api_version(&v12).as_deref(), Some("1.13"));
        assert_eq!(parse_plugin_api_version("PLUGIN_API_VERSION = '1.14'  # x\n").as_deref(), Some("1.14"));
        assert_eq!(parse_plugin_api_version("    PLUGIN_API_VERSION = \"9.9\"\n"), None);
        assert_eq!(parse_plugin_api_version("PLUGIN_API_VERSION_X = \"9.9\"\n"), None);
        assert_eq!(parse_plugin_api_version("PLUGIN_API_VERSION = VERSION\n"), None);
        assert_eq!(parse_plugin_api_version(""), None);
        let d = std::env::temp_dir().join(format!("kiln-cfg-apiv-{}", std::process::id()));
        std::fs::create_dir_all(d.join("extras")).unwrap();
        let ds = d.to_string_lossy().into_owned();
        assert_eq!(read_api_version(&ds), PLUGIN_API_VERSION);
        std::fs::write(d.join("extras/ad5x_plugins.py"), &v12).unwrap();
        assert_eq!(read_api_version(&ds), "1.13");
        let _ = std::fs::remove_dir_all(&d);
    }

    #[optimize(size)]
    fn tmpdir(tag: &str) -> String {
        let d = std::env::temp_dir().join(format!("kiln-cfg-p-{tag}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d.to_string_lossy().into_owned()
    }

    /// read_catalog and is_pinned against ad5x_plugins.py: str() of the
    /// fields (a number, a list, None), `or` defaults, the filters (http,
    /// a short commit, a capital in the name, not an object), a name twice
    /// (the last entry in the first place); [Kiln] Pinned = TRUE
    #[test]
    #[optimize(size)]
    fn catalog_and_pinned_as_python() {
        let d = tmpdir("cat");
        let cat = format!("{d}/cat.json");
        std::fs::write(
            &cat,
            r#"{"plugins": [
 {"name": "a", "url": "https://github.com/djvalic/kiln-a.git"},
 {"name": "b", "url": "file:///r/b.git", "commit": "0123456789abcdef0123456789abcdef01234567", "requires_os": 1.5},
 {"name": "c", "url": "http://x/c.git"},
 {"name": "d", "url": "https://x/d.git", "commit": "ABC"},
 {"name": "E", "url": "https://x/e.git"},
 {"name": "a", "url": "https://x/a2.git", "title": ""},
 "junk",
 {"name": "f", "url": "https://x/f.git", "commit": false, "title": 0.1},
 {"name": "g", "url": "https://github.com/djvalic/kiln-g", "title": 5, "description": ["x", 1], "author": null}
]}"#,
        )
        .unwrap();
        let c = read_catalog(&cat, None);
        let names: Vec<&String> = c.keys().collect();
        assert_eq!(names, ["a", "b", "f", "g"]);
        let a = c.get("a").unwrap();
        assert_eq!((a.title.as_str(), a.url.as_str(), a.community), ("a", "https://x/a2.git", true));
        let b = c.get("b").unwrap();
        assert_eq!((b.requires_os.as_str(), b.commit.len()), ("1.5", 40));
        assert_eq!(c.get("f").unwrap().title, "0.1");
        let g = c.get("g").unwrap();
        assert_eq!((g.title.as_str(), g.description.as_str(), g.author.as_str(), g.community), ("5", "['x', 1]", "", false));
        assert!(is_official("g", "user", &c) && !is_official("a", "user", &c) && is_official("x", "shipped", &c));
        // test_plugin_catalog.py owner_test
        let (old, new) = ("https://github.com/djvalic/kiln-x", "https://github.com/kilnos-labs/kiln-x");
        for u in [old, new, "https://github.com/kilnos-labs/kiln-x.git", "https://github.com/djvalic/kiln-x.git", "https://github.com/kilnos-labs/kiln-x/"] {
            assert!(official_url(u), "{u}");
        }
        for (a, b) in [(old, new), (new, old), ("https://github.com/kilnos-labs/kiln-x.git\n", old), ("https://GitHub.com/kilnos-labs/kiln-x", old)] {
            assert_eq!((same_repo(a, b), same_address(a, b)), (Some(true), Some(false)), "{a} {b}");
        }
        for (a, b) in [
            (old, "https://github.com/kilnos-labs/kiln-y"),
            (old, "https://github.com/kilnos-labs/kiln-X"),
            ("https://github.com/djvalic/taglet", "https://github.com/kilnos-labs/taglet"),
            ("https://github.com/someone/x", "https://github.com/other/x"),
        ] {
            assert_eq!(same_repo(a, b), Some(false), "{a} {b}");
        }
        for u in [
            "https://github.com/kilnos-labs-evil/kiln-x",
            "https://github.com/kilnos/kiln-x",
            "https://github.com/evil/kilnos-labs/kiln-x",
            "https://github.com/kilnos-labs/other-kiln-x",
            "https://github.com/kilnos-labs/kiln-",
            "https://github.com/kilnos-labs/kiln-/../../evil/kiln-x",
            "https://github.com/djvalic/kiln-x/../../evil/kiln-x",
            "https://github.com/kilnos-labs/kiln-..",
            "https://github.com/kilnos-labs/kiln-x/kiln-x",
            "https://github.com/kilnos-labs/kiln-x%2f..%2fevil",
            "https://github.com/kilnos-labs/kiln-x?a=b",
            "https://github.com/kilnos-labs/kiln-x#a",
            "https://github.com/kilnos-labs/kiln-x\\evil",
            "https://github.com/kilnos-labs/kiln-x evil",
            "https://github.com/kilnos-labs/kiln-\u{445}",
            "https://github.com/KILNOS-LABS/kiln-x",
            "https://github.com/kilnos-labs/Kiln-x",
            "https://github.com@evil.example/kilnos-labs/kiln-x",
            "https://user@github.com/kilnos-labs/kiln-x",
            "https://github.com:443/kilnos-labs/kiln-x",
            "https://github.com.evil.example/kilnos-labs/kiln-x",
            "http://github.com/kilnos-labs/kiln-x",
            "git@github.com:kilnos-labs/kiln-x.git",
            "ssh://git@github.com/kilnos-labs/kiln-x",
        ] {
            assert!(!official_url(u) && same_repo(u, old) == Some(false), "{u}");
        }
        assert!(!official_url("https://github.com/kilnos-labs/kiln-x\n") && !official_url(" https://github.com/kilnos-labs/kiln-x"));
        std::fs::create_dir_all(format!("{d}/pin/.git")).unwrap();
        std::fs::write(format!("{d}/pin/.git/config"), "[core]\n\tbare = false\n[Kiln]\n  Pinned = TRUE \n").unwrap();
        assert!(is_pinned(&format!("{d}/pin")));
        std::fs::write(format!("{d}/pin/.git/config"), "[kiln.x]\npinned = true\n").unwrap();
        assert!(!is_pinned(&format!("{d}/pin")));
        let _ = std::fs::remove_dir_all(&d);
    }

    /// write_if_changed: not written when the text is there; a link at the
    /// path is replaced, never written through; read_regular: a FIFO is
    /// "not a regular file" (without waiting), the limit, not UTF-8;
    /// sync_ifs_mcu links and unlinks
    #[test]
    #[optimize(size)]
    fn files_as_python() {
        let d = tmpdir("files");
        let f = format!("{d}/list.cfg");
        assert_eq!(write_if_changed(&f, "a\n"), Ok(true));
        assert_eq!(write_if_changed(&f, "a\n"), Ok(false));
        let target = format!("{d}/target");
        std::fs::write(&target, "old").unwrap();
        let link = format!("{d}/link.cfg");
        std::os::unix::fs::symlink(&target, &link).unwrap();
        assert_eq!(write_if_changed(&link, "new\n"), Ok(true));
        // a link as the temp file: removed, not written through
        std::os::unix::fs::symlink(&target, format!("{f}.tmp")).unwrap();
        assert_eq!(write_if_changed(&f, "b\n"), Ok(true));
        assert_eq!((std::fs::read_to_string(&f).unwrap(), std::fs::read_to_string(&target).unwrap()), ("b\n".into(), "old".into()));
        assert_eq!(std::fs::read_to_string(&target).unwrap(), "old");
        assert!(!std::fs::symlink_metadata(&link).unwrap().file_type().is_symlink());
        let fifo = std::ffi::CString::new(format!("{d}/fifo")).unwrap();
        // SAFETY: mkfifo(3) on a C string
        assert_eq!(unsafe { libc::mkfifo(fifo.as_ptr(), 0o644) }, 0);
        assert_eq!(read_regular(&format!("{d}/fifo"), READ_LIMIT), Err(ReadErr::Other("not a regular file".into())));
        std::fs::write(&f, "abcdef").unwrap();
        assert_eq!(read_regular(&f, 4), Ok("abcd".into()));
        std::fs::write(&f, b"a\xff").unwrap();
        assert_eq!(read_regular(&f, READ_LIMIT), Err(ReadErr::Other("'utf-8' codec can't decode byte 0xff in position 1: invalid start byte".into())));
        assert!(matches!(read_regular(&format!("{d}/none"), READ_LIMIT), Err(ReadErr::NotFound(_))));
        let (flag, cfg) = (format!("{d}/flag"), "/usr/share/ad5x/config/generic-flashforge-ifs.cfg");
        let found = OrderedMap::new();
        assert_eq!(sync_ifs_mcu(&[], &found, &d, &flag, cfg), Ok(false));
        std::fs::write(&flag, "").unwrap();
        assert_eq!(sync_ifs_mcu(&[], &found, &d, &flag, cfg), Ok(true));
        assert_eq!(std::fs::read_link(format!("{d}/generic-flashforge-ifs.cfg")).unwrap().to_string_lossy(), cfg);
        assert_eq!(sync_ifs_mcu(&[], &found, &d, &flag, cfg), Ok(false));
        std::fs::remove_file(&flag).unwrap();
        assert_eq!(sync_ifs_mcu(&[], &found, &d, &flag, cfg), Ok(true));
        assert!(std::fs::symlink_metadata(format!("{d}/generic-flashforge-ifs.cfg")).is_err());
        let _ = std::fs::remove_dir_all(&d);
    }

    /// test_plugin_tooling.py's helpers: extras_modules (modules and
    /// packages by file name), is_core_module (Kiln's ifs, any case)
    #[test]
    #[optimize(size)]
    fn extras_modules_and_core_names() {
        let d = tmpdir("ext");
        for f in ["one.py", "Bad-Name.py", "pkg/__init__.py", "notpkg/x.py", "readme.txt"] {
            let p = format!("{d}/{f}");
            std::fs::create_dir_all(pyos::dirname(&p)).unwrap();
            std::fs::write(&p, "").unwrap();
        }
        let m = extras_modules(&d);
        assert_eq!(m, [("Bad-Name".to_string(), "Bad-Name.py".to_string()), ("one".into(), "one.py".into()), ("pkg".into(), "pkg".into())]);
        assert!(is_core_module("ifs") && is_core_module("Heaters") && !is_core_module("my_light"));
        let _ = std::fs::remove_dir_all(&d);
    }

    // the native ports' sha256 guard: the oracle's pinned copy passes,
    // any other bytes (one more byte) or no file are refused; a module
    // not listed passes
    #[test]
    #[optimize(size)]
    fn native_sha_guard() {
        let good = concat!(env!("CARGO_MANIFEST_DIR"), "/../../data/plugins/spoolman/extras/spoolman_slots.py");
        assert_eq!(native_check("spoolman_slots", good), Ok(()));
        let d = tmpdir("native");
        let bad = format!("{d}/spoolman_slots.py");
        let mut data = std::fs::read(good).unwrap();
        data.push(b'\n');
        std::fs::write(&bad, &data).unwrap();
        let e = native_check("spoolman_slots", &bad).unwrap_err();
        assert_eq!(e, format!("sha256 {}, the port is of {}", sha256_hex(&data), NATIVE_SHA256[0].1));
        // the stale version: the pinned 1.1.1 turned back into 1.1.0
        // (fb87760's bytes)
        let old = String::from_utf8(std::fs::read(good).unwrap())
            .unwrap()
            .replace("def _activate(self, slot, force=False):", "def _activate(self, slot):")
            .replace("        # force: the loaded slot's own spool was just changed or cleared,\n        # so the active spool follows even when no slot has a spool left\n", "")
            .replace("if not force and not any(self.spools):", "if not any(self.spools):")
            .replace("        old = self.spools[slot - 1]\n", "")
            .replace("self._activate(slot, force=old is not None)", "self._activate(slot)");
        assert_eq!(sha256_hex(old.as_bytes()), "9c357d34c88a64ae67ac2815e6f58566891f4edfab26c7fdf98998b3bce064ac");
        let stale = format!("{d}/stale.py");
        std::fs::write(&stale, &old).unwrap();
        assert_eq!(native_check("spoolman_slots", &stale).unwrap_err(), format!("sha256 9c357d34c88a64ae67ac2815e6f58566891f4edfab26c7fdf98998b3bce064ac, the port is of {}", NATIVE_SHA256[0].1));
        assert!(native_check("spoolman_slots", &format!("{d}/none.py")).unwrap_err().contains("none.py: "));
        // since stage 8 H1 the nozzle guard is listed too
        assert!(native_check("ad5x_nozzle_guard", &bad).unwrap_err().ends_with(&format!("the port is of {}", NATIVE_SHA256[1].1)));
        assert_eq!(native_check("other_module", &bad), Ok(()));
        let _ = std::fs::remove_dir_all(&d);
    }

    // ---- H1 ----
    /// NATIVE_SHA256 against the files in this tree (a Kiln merge that
    /// changes the nozzle guard fails here until its port is checked and
    /// the sha moved), and kiln-host --native-ports' JSON against set 8's
    /// copy (tools/edge-oracle/host/native-ports.json, the fake kiln-host's
    /// answer to the Python CLI)
    #[test]
    #[optimize(size)]
    fn native_sha_tree() {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/../..");
        for (m, sha) in NATIVE_SHA256 {
            let f = match m {
                "spoolman_slots" => "data/plugins/spoolman/extras/spoolman_slots.py",
                "ad5x_nozzle_guard" => "data/plugins/nozzle-guard/extras/ad5x_nozzle_guard.py",
                other => panic!("{other}: which file?"),
            };
            assert_eq!(sha256_hex(&std::fs::read(format!("{root}/{f}")).unwrap()), sha, "{f}");
            assert!(NATIVE_INFO.iter().any(|(n, _, _)| *n == m), "{m} has no NATIVE_INFO");
        }
        let guard: Json = crate::pyjson::loads(&std::fs::read_to_string(format!("{root}/data/plugins/nozzle-guard/plugin.json")).unwrap()).unwrap();
        assert_eq!(guard["version"], "1.2.0");
        let want = std::fs::read_to_string(format!("{root}/data/host/native-ports.json")).unwrap();
        assert_eq!(format!("{}\n", native_ports_json()), want);
        assert_eq!(record_ports(Some(&crate::pyjson::loads(&want).unwrap())).len(), 2);
    }

    /// ad5x_plugins.py parse_hosts, record_ports, read_host and
    /// kiln_host_problem (the texts of tools/test_ad5x_plugins.py run_host)
    #[test]
    #[optimize(size)]
    fn host_choice_as_python() {
        let j = |t: &str| crate::pyjson::loads(t).unwrap();
        assert_eq!(parse_hosts(Some(&j(r#"["kiln-host", "x", "klippy", "kiln-host"]"#))), Some(vec!["kiln-host".into(), "klippy".into()]));
        assert_eq!(parse_hosts(Some(&j("[]"))), None);
        assert_eq!(parse_hosts(Some(&j(r#"["x"]"#))), None);
        assert_eq!(parse_hosts(Some(&j(r#""klippy""#))), None);
        assert_eq!(parse_hosts(None), None);
        let sha = "0".repeat(64);
        let ports = record_ports(Some(&j(&format!(
            r#"{{"ok_mod": {{"plugin": "p", "sha256": "{sha}", "version": "1"}}, "bad-name": {{"plugin": "p", "sha256": "{sha}", "version": "1"}},
                "nosha": {{"plugin": "p", "version": "1"}}, "upper": {{"plugin": "p", "sha256": "{}", "version": "1"}},
                "extra": {{"plugin": "p", "sha256": "{sha}", "version": "1", "x": 1}}, "x": 1}}"#,
            "A".repeat(64)
        ))));
        assert_eq!(ports, vec![("ok_mod".into(), "p".into(), sha.clone(), "1".into())]);
        assert!(record_ports(None).is_empty());
        let d = tmpdir("host");
        let hf = format!("{d}/klipper-host");
        let none = ("klippy".to_string(), String::new(), None);
        assert_eq!(read_host(&hf), none);
        for t in ["{", r#"["kiln-host"]"#, r#"{"host": "other"}"#, r#"{"host": "klippy", "reason": 3}"#] {
            std::fs::write(&hf, t).unwrap();
            assert_eq!(read_host(&hf), none, "{t}");
        }
        std::fs::write(&hf, r#"{"host": "kiln-host"}"#).unwrap();
        assert_eq!(read_host(&hf).0, "kiln-host");
        std::fs::write(&hf, r#"{"host": "klippy", "reason": "why"}"#).unwrap();
        assert_eq!((read_host(&hf).0, read_host(&hf).1), ("klippy".to_string(), "why".to_string()));
        // kiln_host_problem, the plugins of run_host
        let src = "# the file the port follows\n";
        let port_sha = sha256_hex(src.as_bytes());
        let ports = vec![("spoolman_slots".to_string(), "spoolman".to_string(), port_sha, "1.1.1".to_string())];
        let mk = |name: &str, json: &str, files: &[(&str, &str)]| {
            let pd = format!("{d}/{name}");
            std::fs::create_dir_all(&pd).unwrap();
            std::fs::write(format!("{pd}/plugin.cfg"), "# x\n").unwrap();
            std::fs::write(format!("{pd}/plugin.json"), json).unwrap();
            for (f, t) in files {
                let p = format!("{pd}/{f}");
                std::fs::create_dir_all(std::path::Path::new(&p).parent().unwrap()).unwrap();
                std::fs::write(&p, t).unwrap();
            }
        };
        mk("macros", r#"{"name": "macros"}"#, &[]);
        mk("spoolman", r#"{"name": "spoolman"}"#, &[("extras/spoolman_slots.py", src)]);
        mk("stale", r#"{"name": "stale"}"#, &[("extras/spoolman_slots.py", "# the file the port follows\n# changed\n")]);
        mk("pyonly", r#"{"name": "pyonly"}"#, &[("extras/thing.py", "x = 1\n")]);
        mk("pkg", r#"{"name": "pkg"}"#, &[("extras/pk/__init__.py", "x = 1\n")]);
        mk("lazy", r#"{"name": "lazy", "module_dirs": ["vendor"]}"#, &[("vendor/x.py", "")]);
        mk("klippyonly", r#"{"name": "klippyonly", "hosts": ["klippy"]}"#, &[]);
        mk("claims", r#"{"name": "claims", "hosts": ["klippy", "kiln-host"]}"#, &[("extras/thing2.py", "x = 1\n")]);
        mk("libs", r#"{"name": "libs"}"#, &[("python/lib/__init__.py", "")]);
        mk("afc", r#"{"name": "afc"}"#, &[]);
        mk("happy-hare", r#"{"name": "happy-hare", "hosts": ["kiln-host"]}"#, &[]);
        let found = scan(&d, &format!("{d}/none"), &format!("{d}/none"), &format!("{d}/none.json"), None, &read_device("", "", ""));
        let why = |n: &str| kiln_host_problem(n, found.get(n).unwrap(), &ports);
        assert_eq!(why("macros"), None);
        assert_eq!(why("spoolman"), None);
        assert_eq!(why("libs"), None);
        assert_eq!(why("happy-hare"), None);
        assert_eq!(why("stale").unwrap(), "extras/spoolman_slots.py is not the version kiln-host's port follows (spoolman 1.1.1)");
        assert_eq!(why("pyonly").unwrap(), "extras/thing.py has no port to kiln-host");
        assert_eq!(why("pkg").unwrap(), "extras/pk/ has no port to kiln-host");
        assert_eq!(why("lazy").unwrap(), "its module_dirs (vendor) run on Python klippy only");
        assert_eq!(why("klippyonly").unwrap(), "its plugin.json hosts lists klippy only");
        assert_eq!(why("claims").unwrap(), "extras/thing2.py has no port to kiln-host");
        assert_eq!(why("afc").unwrap(), "AFC changes klippy's and Kiln's IFS objects at run time");
        let _ = std::fs::remove_dir_all(&d);
    }
    // ---- H1 end ----

    #[test]
    #[optimize(size)]
    fn lines() {
        assert_eq!(splitlines("a\r\nb\rc\n"), vec!["a", "b", "c"]);
        assert_eq!(effective_lines("# x\n\n a \n;y\n"), vec!["a"]);
    }

    /// Kiln v1.2.0-rc5's section check (6a746fd5) as CPython runs it:
    /// record_unported, read_config_sections, section_problems,
    /// problem_text, host_warning_text (tools/edge-oracle/kiln/
    /// p_sections_cases.py over set 8's h1-sections plugins and
    /// kiln/fs/p-sections)
    #[test]
    #[optimize(size)]
    fn config_sections_as_cpython() {
        let root = realpath(&format!("{}/../..", env!("CARGO_MANIFEST_DIR")));
        let at = |s: &str| s.replace("@ROOT@", &root);
        let un = |j: &Json| record_unported(Some(j)).expect("a table");
        let strs = |j: &Json| -> Vec<String> { j.as_array().unwrap().iter().map(|x| x.as_str().unwrap().to_string()).collect() };
        let cases = crate::pyjson::loads(include_str!("kiln_plugins_sections_cases.json")).unwrap();
        let cases = cases.as_array().unwrap();
        assert_eq!(cases.len(), 38);
        for c in cases {
            match c["kind"].as_str().unwrap() {
                "unported" => {
                    let t = c["table"].as_str().unwrap();
                    let got = record_unported(Some(&crate::pyjson::loads(t).unwrap()));
                    let want = match &c["want"] {
                        Json::Null => None,
                        w => Some(Unported { modules: strs(&w["modules"]), sensor_types: strs(&w["sensor_types"]), heater_sensor_types: strs(&w["heater_sensor_types"]) }),
                    };
                    assert_eq!(got, want, "record_unported({t})");
                }
                "sections" => {
                    let cfg = at(c["config"].as_str().unwrap());
                    let extra: Vec<String> = strs(&c["extra"]).iter().map(|e| at(e)).collect();
                    let dirs: Vec<(String, String)> = c["plugin_dirs"].as_array().unwrap().iter().map(|d| (d[0].as_str().unwrap().to_string(), at(d[1].as_str().unwrap()))).collect();
                    let cdir = at(c["config_dir"].as_str().unwrap());
                    let sections = read_config_sections(&cfg, &extra);
                    let got: Vec<(String, (String, usize), Option<(String, String, usize)>)> = sections.iter().map(|(n, s)| (n.clone(), s.at.clone(), s.sensor_type.clone())).collect();
                    let want: Vec<(String, (String, usize), Option<(String, String, usize)>)> = c["sections"]
                        .as_array()
                        .unwrap()
                        .iter()
                        .map(|s| {
                            let st = match &s[2] {
                                Json::Null => None,
                                v => Some((v[0].as_str().unwrap().to_string(), at(v[1].as_str().unwrap()), v[2].as_u64().unwrap() as usize)),
                            };
                            (s[0].as_str().unwrap().to_string(), (at(s[1][0].as_str().unwrap()), s[1][1].as_u64().unwrap() as usize), st)
                        })
                        .collect();
                    assert_eq!(got, want, "read_config_sections({cfg})");
                    let probs = section_problems(&sections, &un(&c["table"]), &dirs, &cdir);
                    let want: Vec<(Option<String>, String)> = c["problems"].as_array().unwrap().iter().map(|p| (p[0].as_str().map(String::from), at(p[1].as_str().unwrap()))).collect();
                    assert_eq!(probs, want, "section_problems({cfg})");
                    for (limit, t) in [0, 1, 3, 10].into_iter().zip(strs(&c["text"])) {
                        assert_eq!(problem_text(&probs, limit), at(&t), "problem_text({cfg}, {limit})");
                    }
                }
                "warning" => {
                    let got = host_warning_text(c["reason"].as_str().unwrap(), c["fallback"].as_bool().unwrap());
                    assert_eq!(got, c["want"].as_str().unwrap());
                }
                k => panic!("kind {k}"),
            }
        }
    }

    /// plugin API 1.22's rules against ad5x_plugins.py (CPython's answers
    /// in kiln_plugins_devices_cases.json, made by
    /// tools/edge-oracle/kiln/p_devices_cases.py): declare_fields,
    /// parse_param, read_device, sort_plugin/needs_check/needs_choices,
    /// made_for, confirm_kind,
    /// confirm_text, gate_reason, read_confirmed, is_legacy, files_hash.
    /// JSON compared as text, so key order counts
    /// config_device_files as Kiln's test_plugin_devices (10bd443f): the
    /// section's three files through an include (an inline comment cut),
    /// [kiln_plugins] the same way, the defaults without either
    #[test]
    #[optimize(size)]
    fn device_files_from_the_config() {
        let d = std::env::temp_dir().join(format!("kiln-cfg-devfiles-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        let cfg = d.join("printer.cfg");
        std::fs::write(&cfg, "[include local.cfg]\n[printer]\nkinematics: none\n").unwrap();
        let want = ("/x/device.json".to_string(), "/x/found.json".to_string(), "/x/features.json".to_string());
        for section in ["ad5x_plugins", "kiln_plugins"] {
            std::fs::write(d.join("local.cfg"), format!("[{section}]\ndevice_file: /x/device.json\nDevice_Features_File = /x/found.json\nfeatures_file: /x/features.json ; the registry\n")).unwrap();
            assert_eq!(config_device_files(cfg.to_str().unwrap()), want, "[{section}]");
        }
        std::fs::remove_file(d.join("local.cfg")).unwrap();
        let defaults = (DEVICE_JSON.to_string(), DEVICE_FEATURES.to_string(), FEATURES_FILE.to_string());
        assert_eq!(config_device_files(cfg.to_str().unwrap()), defaults);
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    #[optimize(size)]
    fn devices_as_cpython() {
        use serde_json::json;
        #[optimize(size)]
        fn strs(v: &[String]) -> Json {
            Json::Array(v.iter().map(|x| Json::String(x.clone())).collect())
        }
        #[optimize(size)]
        fn needs(n: &Needs) -> Json {
            let mut m = serde_json::Map::new();
            m.insert("requires".into(), strs(&n.requires));
            m.insert("requires_any".into(), Json::Array(n.requires_any.iter().map(|g| strs(g)).collect()));
            m.insert("params".into(), Json::Object(n.params.iter().cloned().collect()));
            if let Some(u) = &n.uses {
                m.insert("uses".into(), strs(u));
            }
            Json::Object(m)
        }
        #[optimize(size)]
        fn opt<T>(v: &Option<T>, f: impl Fn(&T) -> Json) -> Json {
            v.as_ref().map_or(Json::Null, f)
        }
        #[optimize(size)]
        fn parts(p: &Parts) -> Json {
            Json::Object(p.iter().map(|(f, n)| (f.clone(), needs(n))).collect())
        }
        #[optimize(size)]
        fn errj(e: &Option<String>) -> Json {
            opt(e, |e| Json::String(e.clone()))
        }
        let text = |j: &Json| serde_json::to_string(j).unwrap();
        let want_text = |c: &Json| text(&crate::pyjson::loads(c["want"].as_str().unwrap()).unwrap());
        let ostrs = |j: &Json| -> Option<Vec<String>> { j.as_array().map(|a| a.iter().map(|x| x.as_str().unwrap().to_string()).collect()) };
        let hw = |c: &Json| -> Option<Needs> {
            let h = crate::pyjson::loads(c["hardware"].as_str().unwrap()).unwrap();
            if h.is_null() { None } else { Some(parse_hardware(Some(&h)).0.unwrap()) }
        };
        let cases = crate::pyjson::loads(include_str!("kiln_plugins_devices_cases.json")).unwrap();
        let cases = cases.as_array().unwrap();
        assert_eq!(cases.len(), 492);
        let tmp = tmpdir("devices");
        let mut devices: Vec<(String, Device)> = Vec::new();
        for (i, c) in cases.iter().enumerate() {
            match c["kind"].as_str().unwrap() {
                "declare" => {
                    let t = c["text"].as_str().unwrap();
                    let d = declare_fields(&crate::pyjson::loads(t).unwrap());
                    let got = json!({
                        "devices": [opt(&d.devices.0, |v| strs(v)), errj(&d.devices.1)],
                        "hardware": [opt(&d.hardware.0, needs), errj(&d.hardware.1)],
                        "parts": [opt(&d.parts.0, parts), errj(&d.parts.1)],
                    });
                    assert_eq!(text(&got), want_text(c), "declare_fields({t})");
                }
                "param" => {
                    let v = c["value"].as_str().unwrap();
                    let got = parse_param(&crate::pyjson::loads(v).unwrap()).map(|(op, w)| {
                        let kind = match w {
                            Want::Num(Num::Int(_)) => "int",
                            Want::Num(Num::Float(_)) => "float",
                            Want::Str(_) => "str",
                        };
                        vec![op.to_string(), kind.to_string(), w.text()]
                    });
                    assert_eq!(got, ostrs(&c["want"]), "parse_param({v})");
                }
                "device" => {
                    let name = c["name"].as_str().unwrap();
                    let mut paths = Vec::new();
                    for (k, f) in c["files"].as_array().unwrap().iter().enumerate() {
                        let p = format!("{tmp}/{name}-{k}");
                        if let Some(t) = f.as_str() {
                            std::fs::write(&p, t).unwrap();
                        }
                        paths.push(p);
                    }
                    let d = read_device(&paths[0], &paths[1], &paths[2]);
                    let mut addable = d.addable.clone();
                    kiln_py::sort(&mut addable);
                    let got = json!({
                        "id": d.id, "ad5x": d.ad5x, "compatible": d.compatible,
                        "features": d.features.iter().map(|(n, v)| json!([n, v])).collect::<Vec<_>>(),
                        "params": Json::Object(d.params.iter().map(|(k, m)| (k.clone(), Json::Object(m.clone()))).collect()),
                        "addable": addable, "source": d.source,
                    });
                    assert_eq!(text(&got), want_text(c), "read_device {name}");
                    devices.push((name.to_string(), d));
                }
                "sort" | "gate" => {
                    let dn = c["device"].as_str().unwrap();
                    let dev = &devices.iter().find(|(n, _)| n == dn).unwrap().1;
                    let devs = ostrs(&c["devices"]);
                    let h = hw(c);
                    if c["kind"] == "sort" {
                        let r = sort_plugin(devs.as_deref(), h.as_ref(), dev);
                        let got = json!({"group": r.group, "missing": r.missing, "missing_choices": r.missing_choices, "reason": r.reason, "pending": r.pending, "uses_missing": r.uses_missing});
                        assert_eq!(text(&got), want_text(c), "sort_plugin case {i}");
                        let (m, p, a) = needs_check(h.as_ref().unwrap_or(&Needs::default()), dev);
                        let want = text(&crate::pyjson::loads(c["needs"].as_str().unwrap()).unwrap());
                        assert_eq!(text(&json!([m, p, a])), want, "needs_check case {i}");
                        let (m, p, a) = needs_choices(h.as_ref().unwrap_or(&Needs::default()), dev);
                        let want = text(&crate::pyjson::loads(c["choices"].as_str().unwrap()).unwrap());
                        assert_eq!(text(&json!([m, p, a])), want, "needs_choices case {i}");
                    } else {
                        let mut info = Info { name: "pl".into(), declared: c["declared"].as_bool().unwrap(), devices: devs, hardware: h, ..Info::default() };
                        info.confirm = confirm_kind(&info, dev).to_string();
                        info.confirmed = c["confirmed"].as_bool().unwrap();
                        assert_eq!(info.confirm, c["confirm"].as_str().unwrap(), "confirm_kind case {i}");
                        assert_eq!(confirm_text(&info), c["text"].as_str().unwrap(), "confirm_text case {i}");
                        assert_eq!(gate_reason(&info, dev).as_deref(), c["blocked"].as_str(), "gate_reason case {i}");
                    }
                }
                "confirmed" => {
                    let p = format!("{tmp}/confirmed.json");
                    std::fs::write(&p, c["text"].as_str().unwrap()).unwrap();
                    let want: Vec<(String, String)> = c["want"].as_array().unwrap().iter().map(|e| (e[0].as_str().unwrap().into(), e[1].as_str().unwrap().into())).collect();
                    assert_eq!(read_confirmed(&p), want, "read_confirmed case {i}");
                }
                "made_for" => assert_eq!(made_for(ostrs(&c["devices"]).as_deref()), c["want"].as_str().unwrap(), "made_for case {i}"),
                "legacy" => assert_eq!(is_legacy(c["value"].as_str().unwrap()), c["want"].as_bool().unwrap(), "is_legacy case {i}"),
                "hash" => {
                    use std::os::unix::ffi::OsStrExt;
                    let d = format!("{tmp}/tree{i}");
                    std::fs::create_dir_all(&d).unwrap();
                    for e in c["tree"].as_array().unwrap() {
                        let hex = e[0].as_str().unwrap();
                        let raw: Vec<u8> = (0..hex.len()).step_by(2).map(|k| u8::from_str_radix(&hex[k..k + 2], 16).unwrap()).collect();
                        let full = std::path::Path::new(&d).join(std::ffi::OsStr::from_bytes(&raw));
                        let content = e[2].as_str().unwrap();
                        match e[1].as_str().unwrap() {
                            "dir" => std::fs::create_dir_all(&full).unwrap(),
                            kind => {
                                std::fs::create_dir_all(full.parent().unwrap()).unwrap();
                                if kind == "link" {
                                    std::os::unix::fs::symlink(content, &full).unwrap();
                                } else {
                                    std::fs::write(&full, content).unwrap();
                                }
                            }
                        }
                    }
                    assert_eq!(files_hash(&d).unwrap(), c["want"].as_str().unwrap(), "files_hash case {i}");
                }
                k => panic!("kind {k}"),
            }
        }
        let _ = std::fs::remove_dir_all(&tmp);
    }

    // tools/edge-oracle/kiln/p_probe_cases.py: plugin API 1.23's probe and
    // catalog rules and the SAVE_CONFIG block helpers as CPython runs them
    #[test]
    #[optimize(size)]
    fn probe_as_cpython() {
        use serde_json::json;
        let text = |j: &Json| serde_json::to_string(j).unwrap();
        let want_text = |c: &Json, k: &str| text(&crate::pyjson::loads(c[k].as_str().unwrap()).unwrap());
        let strs = |j: &Json| -> Vec<String> { j.as_array().unwrap().iter().map(|x| x.as_str().unwrap().to_string()).collect() };
        let ostrs = |j: &Json| -> Option<Vec<String>> { j.as_array().map(|a| a.iter().map(|x| x.as_str().unwrap().to_string()).collect()) };
        let res = |r: std::result::Result<Json, String>| match r {
            Ok(v) => json!([v, null]),
            Err(e) => json!([null, e]),
        };
        let cases = crate::pyjson::loads(include_str!("kiln_plugins_probe_cases.json")).unwrap();
        let cases = cases.as_array().unwrap();
        assert_eq!(cases.len(), 303);
        let tmp = tmpdir("probe");
        let nofile = format!("{tmp}/nofile");
        let ad5x = read_device(&nofile, &nofile, &nofile);
        assert!(ad5x.ad5x);
        let dev = |id: &str, is_ad5x: bool, compat: &str, probe: &str| Device {
            id: id.into(),
            ad5x: is_ad5x,
            compatible: vec![compat.into()],
            probe_config: probe.into(),
            ..ad5x.clone()
        };
        let mut found: OrderedMap<Info> = OrderedMap::new();
        // p_probe_cases.py's F (Kiln PR #125: hh, afc, both with lanes)
        let roles: [(&str, &[&str]); 7] = [
            ("eddy", &["probe"]),
            ("tap", &["probe"]),
            ("other", &[]),
            ("third", &["probe"]),
            ("hh", &["lanes"]),
            ("afc", &["lanes"]),
            ("both", &["lanes", "probe"]),
        ];
        for (n, p) in roles {
            let provides = p.iter().map(|r| r.to_string()).collect();
            found.insert(n, Info { name: n.into(), compatible: true, provides, ..Info::default() });
        }
        for (i, c) in cases.iter().enumerate() {
            match c["kind"].as_str().unwrap() {
                k @ ("meta" | "reserved") => {
                    let d = format!("{tmp}/m{i}");
                    std::fs::create_dir_all(&d).unwrap();
                    std::fs::write(format!("{d}/plugin.json"), c["json"].as_str().unwrap()).unwrap();
                    if let Some(cfg) = c["cfg"].as_str() {
                        std::fs::write(format!("{d}/plugin.cfg"), cfg).unwrap();
                    }
                    if k == "meta" {
                        let m = read_metadata(&d, &format!("m{i}"));
                        let got = json!({"provides": m.provides, "saved_sections": m.saved_sections, "error": m.error});
                        assert_eq!(text(&got), want_text(c, "want"), "read_metadata case {i}");
                    } else {
                        assert_eq!(reserved_names(&d, c["probe"].as_bool().unwrap(), &[]), strs(&c["want"]), "reserved_names case {i}");
                    }
                }
                "device" => {
                    let p = format!("{tmp}/dev{i}.json");
                    if let Some(t) = c["text"].as_str() {
                        std::fs::write(&p, t).unwrap();
                    }
                    assert_eq!(read_device(&p, &nofile, &nofile).probe_config, c["want"].as_str().unwrap(), "read_device case {i}");
                }
                "made_for" => assert_eq!(made_for(ostrs(&c["devices"]).as_deref()), c["want"].as_str().unwrap(), "made_for case {i}"),
                "hidden" => {
                    let d = match c["device"].as_str().unwrap() {
                        "ad5x" => dev("ad5x", true, "flashforge,ad5x", ""),
                        "c5" => dev("creator5", false, "flashforge,creator5", ""),
                        _ => dev("neptune4max", false, "elegoo,neptune4max", ""),
                    };
                    let e = CatalogEntry { devices: ostrs(&c["devices"]), ..CatalogEntry::default() };
                    assert_eq!(catalog_hidden(&e, &d), c["want"].as_bool().unwrap(), "catalog_hidden case {i}");
                }
                "plan" => {
                    let (active, skipped) = plan(&strs(&c["names"]), &found, None, &nofile);
                    let sk: Vec<Json> = skipped.iter().map(|(k, v)| json!([k, v])).collect();
                    assert_eq!(text(&json!([active, sk])), want_text(c, "want"), "plan case {i}");
                }
                "probe_text" => {
                    let mut skipped: OrderedMap<String> = OrderedMap::new();
                    for e in c["skipped"].as_array().unwrap() {
                        skipped.insert(e[0].as_str().unwrap(), e[1].as_str().unwrap().into());
                    }
                    let d = dev("creator5", false, "flashforge,creator5", c["probe"].as_str().unwrap());
                    let got = probe_text(&d, &strs(&c["names"]), &strs(&c["active"]), &skipped, &found);
                    assert_eq!(got.as_deref(), c["want"].as_str(), "probe_text case {i}");
                }
                "split" => {
                    let got = res(split_autosave(c["text"].as_str().unwrap()).map(|(h, b)| json!([h, b])));
                    assert_eq!(text(&got), want_text(c, "want"), "split_autosave case {i}");
                }
                "take" => {
                    let t = c["text"].as_str().unwrap();
                    let r = take_sections(t, &strs(&c["keys"]));
                    assert_eq!(text(&res(r.clone().map(|v| json!(v)))), want_text(c, "want"), "take_sections case {i}");
                    let Ok((new, taken, nxt)) = r else { continue };
                    if taken.is_empty() {
                        continue;
                    }
                    let put = |t: &str, n: &str| res(put_sections(t, &taken, n).map(Json::String));
                    assert_eq!(text(&put(&new, &nxt)), want_text(c, "back"), "put_sections case {i}");
                    assert_eq!(text(&put(&new, "")), want_text(c, "end"), "put_sections end case {i}");
                    assert_eq!(text(&put("[printer]\nkinematics: corexy", &nxt)), want_text(c, "fresh"), "put_sections fresh case {i}");
                    assert_eq!(text(&put("", "x")), want_text(c, "empty"), "put_sections empty case {i}");
                    let saved = saved_text("eddy", "/pd/config/printer.cfg", &taken, &nxt, "2026-12-21 04:05");
                    assert_eq!(saved, c["saved"].as_str().unwrap(), "saved_text case {i}");
                    assert_eq!(text(&res(read_saved(&saved).map(|v| json!(v)))), want_text(c, "read"), "read_saved case {i}");
                }
                "read_saved" => {
                    let got = res(read_saved(c["text"].as_str().unwrap()).map(|v| json!(v)));
                    assert_eq!(text(&got), want_text(c, "want"), "read_saved case {i}");
                }
                k => panic!("kind {k}"),
            }
        }
        let _ = std::fs::remove_dir_all(&tmp);
    }

    /// How long a scan of every plugin folder holds the reactor
    /// (LIST_PLUGINS, or the user folder changed): KILN_SCAN_BENCH=
    /// SHIPPED:USER:CATALOG
    #[test]
    #[ignore = "a measurement (KILN_SCAN_BENCH)"]
    #[optimize(size)]
    fn bench_scan() {
        let Ok(v) = std::env::var("KILN_SCAN_BENCH") else { return };
        let v: Vec<&str> = v.split(':').collect();
        let dev = read_device("", "", "");
        for _ in 0..4 {
            let t = std::time::Instant::now();
            let n = scan(v[0], v[1], "/nonexistent", v[2], None, &dev).len();
            println!("bench_scan: {n} plugins {:.2} ms", t.elapsed().as_secs_f64() * 1e3);
        }
    }
}
