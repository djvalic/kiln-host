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
use std::cell::Cell;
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
/// port's logic. kiln-spoolman 1.1.1 (690c6eb) extras/spoolman_slots.py.
pub const NATIVE_SHA256: [(&str, &str); 1] = [("spoolman_slots", "120132586efc1d5e7dc947f849e0bbead0fda1c6bec2c70f8ee1f580a3e7d14a")];

// ---- Stage 8 ----
// One block per stage 8 package that changes this file (docs/bleeding-edge.md,
// "Stage 8 S0"; the plugin API 1.13 draft, docs/plugin-api-1.13-draft.md):
// each adds lines inside its own block only.
// ---- H1 ----
// (host selection: plugin.json `hosts`, the native-port table's export)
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
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
        0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
        0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
        0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
        0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
        0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
    ];
    let mut hs: [u32; 8] = [0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19];
    let mut msg = data.to_vec();
    let bits = (data.len() as u64).wrapping_mul(8);
    msg.push(0x80);
    while msg.len() % 64 != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&bits.to_be_bytes());
    let mut w = [0u32; 64];
    for chunk in msg.chunks(64) {
        for (i, c) in chunk.chunks(4).enumerate() {
            w[i] = u32::from_be_bytes([c[0], c[1], c[2], c[3]]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16].wrapping_add(s0).wrapping_add(w[i - 7]).wrapping_add(s1);
        }
        let mut v = hs;
        for i in 0..64 {
            let s1 = v[4].rotate_right(6) ^ v[4].rotate_right(11) ^ v[4].rotate_right(25);
            let ch = (v[4] & v[5]) ^ (!v[4] & v[6]);
            let t1 = v[7].wrapping_add(s1).wrapping_add(ch).wrapping_add(K[i]).wrapping_add(w[i]);
            let s0 = v[0].rotate_right(2) ^ v[0].rotate_right(13) ^ v[0].rotate_right(22);
            let maj = (v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]);
            let t2 = s0.wrapping_add(maj);
            v = [t1.wrapping_add(t2), v[0], v[1], v[2], v[3].wrapping_add(t1), v[4], v[5], v[6]];
        }
        for (h, x) in hs.iter_mut().zip(v) {
            *h = h.wrapping_add(x);
        }
    }
    hs.iter().map(|x| format!("{x:08x}")).collect()
}

pub const PLUGIN_API_VERSION: &str = "1.12";
pub const CONFIG_DIR: &str = "/home/klipper/printer_data/config";
const IFS_NOT_KLIPPER: &str = "drives the IFS, which needs the IFS on Klipper firmware, and the IFS didn't answer as Klipper at this boot: Kiln's IFS module runs it instead. To use the plugin: /data/ad5x/ifs-klipper.enable, then reboot (docs/mcu-flashing.md)";
const MODULE_DIRS_MAX: usize = 8;
const MODULE_DIRS_KEPT: [&str; 4] = ["extras", "python", "moonraker", "root"];
pub const RESERVED_PREFIXES: [&str; 2] = ["ad5x_", "kiln_"];
pub const OFFICIAL_URL_PREFIX: &str = "https://github.com/djvalic/kiln-";
pub const ACTIVE_NAME: &str = "plugins-active.cfg";
const ACTIVE_HEADER: &str = "# The plugins Klipper loads (docs/plugins.md): plugins.cfg with the\n# enabled plugins that can't run left out, and why. Written from\n# plugins.cfg when Klipper starts and when plugins change; don't edit it,\n# edit plugins.cfg.\n";
pub const READ_LIMIT: usize = 1 << 20;
/// ROOT_HOOKS: the scripts a plugin's root/ folder may hold
pub const ROOT_HOOKS: [&str; 3] = ["install.sh", "update.sh", "uninstall.sh"];
/// PIN_GIT_KEY: the git config key a pinned INSTALL_PLUGIN sets
pub const PIN_GIT_KEY: &str = "kiln.pinned";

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

/// api_compatible: same major version, offered minor at least the
/// required one; no requirement: compatible
#[optimize(size)]
pub fn api_compatible(required: &str) -> bool {
    if required.is_empty() {
        return true;
    }
    match (parse_version(required), parse_version(PLUGIN_API_VERSION)) {
        (Some(r), Some(h)) => r.0 == h.0 && r.1 <= h.1,
        _ => false,
    }
}

/// One plugin as read_metadata and scan describe it (the dict's keys)
#[derive(Clone, Debug, Default)]
pub struct Info {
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
    // ---- H1 ----
    // ---- H1 end ----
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
    let mut meta = Info::default();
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
    meta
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
    v.sort();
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
}

/// ad5x_plugins.py read_catalog: name -> entry of the valid entries
/// (https git URLs; file:// for tests; commit, when given, 40 hex digits)
#[optimize(size)]
pub fn read_catalog(path: &str) -> OrderedMap<CatalogEntry> {
    let mut out = OrderedMap::new();
    // open(path) + json.load: a missing or undecodable file is empty
    let Ok(text) = std::fs::read_to_string(path) else { return out };
    let Ok(data) = crate::pyjson::loads(&text) else { return out };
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
        let commit_ok = commit.is_empty() || (commit.len() == 40 && commit.bytes().all(|c| c.is_ascii_digit() || (b'a'..=b'f').contains(&c)));
        if !name_ok(name) || !(url.starts_with("https://") || url.starts_with("file://")) || !commit_ok {
            continue;
        }
        // str(p.get(k) or default)
        let field = |k: &str, d: &str| p.get(k).filter(|v| json_truthy(v)).map(json_str).unwrap_or_else(|| d.to_string());
        out.insert(
            name,
            CatalogEntry {
                title: field("title", name),
                description: field("description", ""),
                url: url.to_string(),
                requires_os: field("requires_os", ""),
                author: field("author", ""),
                commit: commit.to_string(),
                community: !url.starts_with(OFFICIAL_URL_PREFIX),
            },
        );
    }
    out
}

/// ad5x_plugins.py is_official
#[optimize(size)]
pub fn is_official(name: &str, source: &str, catalog: &OrderedMap<CatalogEntry>) -> bool {
    source == "shipped" || catalog.get(name).is_some_and(|e| e.url.starts_with(OFFICIAL_URL_PREFIX))
}

// ad5x_plugins.py reserved_names
#[optimize(size)]
fn reserved_names(plugin_dir: &str) -> Vec<String> {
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
    for sec in cfg_sections(&pyos::join(plugin_dir, "plugin.cfg")) {
        let words: Vec<&str> = sec.split(py::isspace).filter(|s| !s.is_empty()).collect();
        let mut name = words.first().map(|w| w.to_lowercase()).unwrap_or_default();
        if name == "gcode_macro" && words.len() > 1 {
            name = words[1].to_lowercase().trim_start_matches('_').to_string();
        }
        if reserved(&name) {
            out.push(format!("plugin.cfg [{sec}]"));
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

/// ad5x_plugins.py scan: name -> info (user plugins replace shipped ones)
#[optimize(size)]
pub fn scan(shipped_dir: &str, user_dir: &str, roots_dir: &str, catalog_file: &str) -> OrderedMap<Info> {
    let mut found = OrderedMap::new();
    let catalog = read_catalog(catalog_file);
    for (source, base) in [("shipped", shipped_dir), ("user", user_dir)] {
        let Some(names) = listdir_sorted(base) else { continue };
        for name in names {
            let d = pyos::join(base, &name);
            if !name_ok(&name) || !isfile(&pyos::join(&d, "plugin.cfg")) {
                continue;
            }
            let mut info = read_metadata(&d, &name);
            if info.error.is_none() {
                info.error = cfg_error(&pyos::join(&d, "plugin.cfg"));
            }
            let official = is_official(&name, source, &catalog);
            if info.error.is_none() && !official {
                let names = reserved_names(&d);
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
            info.dir = d;
            found.insert(&name, info);
        }
    }
    found
}

/// INCLUDE_RE: [include <path>/<name>/plugi(n|[n]).cfg] -> name
#[optimize(size)]
pub fn include_name(line: &str) -> Option<String> {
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
    Some(name.to_string())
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
                    skipped.insert(name, format!("needs plugin API {}, this system has {PLUGIN_API_VERSION}", info.requires_os));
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

/// ad5x_plugins.py active_text
#[optimize(size)]
pub fn active_text(lines: &Option<Vec<String>>, skipped: &OrderedMap<String>) -> String {
    let mut out: Vec<String> = splitlines(ACTIVE_HEADER);
    for line in lines.iter().flatten() {
        match include_name(line) {
            Some(n) if skipped.contains(&n) => {
                let why: Vec<&str> = skipped.get(&n).unwrap().split(py::isspace).filter(|s| !s.is_empty()).collect();
                out.push(format!("# skipped ({}): {}", why.join(" "), py::strip(line)));
            }
            _ => out.push(line.clone()),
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
pub fn write_active(plugins_file: &str, dirs: (&str, &str), found: &OrderedMap<Info>, ifs_flag: &str, warn: &dyn Fn(&str)) -> std::result::Result<Active, String> {
    let (names, lines) = read_enabled_with(plugins_file, warn);
    let (active, skipped) = plan(&names, found, Some(dirs), ifs_flag);
    let path = active_path(plugins_file);
    let before = read_regular(&path, READ_LIMIT).ok();
    let text = active_text(&lines, &skipped);
    write_if_changed(&path, &text)?;
    Ok((active, skipped, before, text))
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
            cfg_sections(&pyos::join(d, "plugin.cfg")),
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
    pub restart_file: String,
    pub ifs_mcu_dir: String,
    pub ifs_flag: String,
    pub generic_ifs_cfg: String,
    pub factory_cfg: String,
    pub roots_dir: String,
    pub agent_dir: String,
    pub uses_active: bool,
    pub catalog: OrderedMap<CatalogEntry>,
    pub found: OrderedMap<Info>,
    pub loaded: Vec<String>,
    pub active: Vec<String>,
    pub skipped: Vec<(String, String)>,
    pub warnings: Vec<String>,
    pub modules: Vec<String>,
    pub ifs_owner: String,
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
    let shipped_dir = config.get("shipped_dir").d("/usr/share/ad5x/plugins").s()?;
    let user_dir = config.get("user_dir").d("/data/ad5x/plugins").s()?;
    let staging_dir = config.get("staging_dir").d("/home/klipper/printer_data/plugin-staging").s()?;
    let catalog_file = config.get("catalog_file").d("/usr/share/ad5x/plugin-catalog.json").s()?;
    let restart_file = config.get("moonraker_restart_file").d("/data/ad5x/kiln-update/restart-moonraker").s()?;
    let ifs_mcu_dir = config.get("ifs_mcu_dir").d("/run/ad5x/ifs-mcu").s()?;
    let ifs_flag = config.get("ifs_klipper_flag").d("/run/ad5x/ifs-klipper").s()?;
    let generic_ifs_cfg = config.get("generic_ifs_cfg").d("/usr/share/ad5x/config/generic-flashforge-ifs.cfg").s()?;
    let factory_cfg = config.get("factory_cfg").d("/usr/share/ad5x/config/ad5x.cfg").s()?;
    let roots_dir = config.get("plugins_root_dir").d("/data/ad5x/plugins-root").s()?;
    let agent_dir = config.get("agent_dir").d("/data/ad5x/kiln-update").s()?;
    let catalog = read_catalog(&catalog_file);
    let found = scan(&shipped_dir, &user_dir, &roots_dir, &catalog_file);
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
    if uses_active {
        let dirs = (shipped_dir.as_str(), user_dir.as_str());
        let res = if runtime() {
            // write_active
            let shared = cx.p.shared.clone();
            write_active(&plugins_file, dirs, &found, &ifs_flag, &|m| shared.log_warning(m)).map(|a| (a.2, a.3))
        } else {
            // compared, not written
            let (names, lines) = read_enabled(&cx.p.shared, &plugins_file);
            let skipped2 = plan(&names, &found, Some(dirs), &ifs_flag).1;
            Ok((read_regular(&active_path(&plugins_file), READ_LIMIT).ok(), active_text(&lines, &skipped2)))
        };
        match res {
            Ok((Some(b), text)) if effective_lines(&b) != effective_lines(&text) => {
                cx.warn(&format!("Plugins changed after Klipper read {ACTIVE_NAME}; RESTART to load them as plugins.cfg says"));
            }
            Ok(_) => {}
            Err(e) => cx.p.log(Level::Info, &format!("ad5x_plugins: can't write {}: {e}", active_path(&plugins_file))),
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
    let modules = load_extras(&mut cx, config, &active, &found)?;
    let p = cx.p;
    for cmd in ["INSTALL_PLUGIN", "UPDATE_PLUGIN", "REMOVE_PLUGIN"] {
        p.register_command(cmd)?;
    }
    Ok(Rc::new(AD5XPlugins {
        plugins_file,
        moonraker_file,
        shipped_dir,
        user_dir,
        staging_dir,
        catalog_file,
        restart_file,
        ifs_mcu_dir,
        ifs_flag,
        generic_ifs_cfg,
        factory_cfg,
        roots_dir,
        agent_dir,
        uses_active,
        catalog,
        found: found.clone(),
        loaded,
        active,
        skipped: skipped.iter().map(|(k, v)| (k.clone(), v.clone())).collect(),
        warnings: cx.warnings,
        modules,
        ifs_owner,
    }))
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
    wanted.sort();
    let mut modules: Vec<(String, Module)> = Vec::new();
    for (m, name) in &wanted {
        match cx.p.registry.plugin(m) {
            Some(md) => {
                // a native port only runs the file version it follows
                let path = &wanted_files.iter().find(|(k, _)| k == m).unwrap().1;
                if let Err(why) = native_check(m, path) {
                    return Err(Error::not_ported(&format!("plugin {name}'s module extras/{m} ({why})")));
                }
                modules.push((m.clone(), md))
            }
            None => return Err(Error::not_ported(&format!("plugin {name}'s module extras/{m}"))),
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
            return Err(Error::not_ported(&format!("plugin module {first} (module_dirs)")));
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
    // runtime handlers: weight samples, homing begin and end
    for ev in ["ad5x_weight:sample", "homing:homing_move_begin", "homing:home_rails_begin", "homing:homing_move_end", "homing:home_rails_end"] {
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

    #[test]
    #[optimize(size)]
    fn versions() {
        assert!(api_compatible("1.0"));
        assert!(api_compatible(""));
        assert!(!api_compatible("1.13"));
        assert!(!api_compatible("2.0"));
        assert!(!api_compatible("x"));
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
        let c = read_catalog(&cat);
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
        assert_eq!(native_check("ad5x_nozzle_guard", &bad), Ok(()));
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    #[optimize(size)]
    fn lines() {
        assert_eq!(splitlines("a\r\nb\rc\n"), vec!["a", "b", "c"]);
        assert_eq!(effective_lines("# x\n\n a \n;y\n"), vec!["a"]);
    }
}
