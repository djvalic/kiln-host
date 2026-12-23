//! Kiln's klipper/extras/ad5x_plugins.py, the in-klippy half (ported from
//! Kiln v1.0.1-next c783e3df, stage 7 P): ENABLE_PLUGIN, DISABLE_PLUGIN,
//! LIST_PLUGINS, INSTALL_PLUGIN, UPDATE_PLUGIN, REMOVE_PLUGIN,
//! UPDATE_PLUGIN_CATALOG (plugin API 1.17: the paired klippy's
//! `ad5x_plugins.py catalog-fetch` as the job); the git jobs
//! in the background (dev::spawn: posix_spawn, a session of its own, the
//! `_poll_job` timer), the requests to the root update agent (AGENT_DIR's
//! plugin-request and plugin-<name>.tar, the `_poll_root` timer), the
//! update.sh runs at klippy:ready (`_next_root_update`), plugins.cfg,
//! plugins-active.cfg and moonraker-plugins.conf (with .kiln-pinned/),
//! printer.ad5x_plugins and its rescan of the user folder.
//!
//! The config load (the scan, the plan, the warnings, the IFS owner and
//! the plugin extras) is kiln-config's (modules/kiln_plugins.rs, with its
//! runtime writes on), and so are the helpers both halves use. The
//! before-klippy CLI (S61klipper, S62moonraker) stays Python (D4).
//!
//! Python's closures (a job's `done`, `_pin`'s `then`) are the `Done` and
//! `Then` values; a step that raises in Python returns `Err(str(e))`.

use std::cell::RefCell;
use std::io;
use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::kiln_plugins::{self as kp, CatalogEntry, Info};
use kiln_config::printer::{Object, Printer};
use kiln_config::pyconf::OrderedMap;
use kiln_config::pyos;
use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_py::{os_error, os_error2, repr_str, strip};
use kiln_serial::log;

use crate::dev::spawn::{self, Child, Out, Spec};
use crate::gcode::{cerr, internal, CResult};
use crate::load;
use crate::printer::Host;
use crate::pyval::{self, PyVal};

const GIT_TIMEOUT: f64 = 600.;
const GIT_LOCAL_TIMEOUT: f64 = 60.;
/// sys.executable of the image's klippy (S61klipper runs /usr/bin/python3)
const PYTHON: &str = "/usr/bin/python3";
const SUBMODULE_PROTOCOLS: &str = "https";
const DIR_CHECK: f64 = 2.;
const ROOT_TAR_MAX: usize = 8 << 20;
const ROOT_WAIT: f64 = 360.;
const BUSY_STATES: [&str; 2] = ["printing", "paused"];
const PINNED_DIR_NAME: &str = ".kiln-pinned";
const MOONRAKER_HOME: &str = "/home/klipper";
const PLUGINS_HEADER: &str = "# Plugins enabled on this printer (docs/plugins.md). Written by\n# ENABLE_PLUGIN / DISABLE_PLUGIN; hand edits are kept. One [include] line\n# per plugin; the [n] makes the path a pattern, so a plugin that is gone\n# is skipped instead of stopping Klipper. System updates never change\n# this file.\n";
const MOONRAKER_HEADER: &str = "# Moonraker parts of the enabled plugins (docs/plugins.md). Generated from\n# plugins.cfg when Moonraker starts and when plugins change; don't edit.\n# Moonraker reads it after moonraker.conf (S62moonraker).\n";

/// self.job: {'name', 'action', 'state', 'message'}
#[derive(Clone, Debug, PartialEq)]
pub struct Job {
    pub name: String,
    pub action: String,
    pub state: String,
    pub message: String,
}

impl Job {
    #[optimize(size)]
    fn new(name: &str, action: &str, state: &str, message: &str) -> Job {
        Job { name: name.into(), action: action.into(), state: state.into(), message: message.into() }
    }

    #[optimize(size)]
    fn py(&self) -> PyVal {
        PyVal::dict(vec![
            ("name", PyVal::str(&self.name)),
            ("action", PyVal::str(&self.action)),
            ("state", PyVal::str(&self.state)),
            ("message", PyVal::str(&self.message)),
        ])
    }
}

/// INSTALL_PLUGIN's job (its closures' variables)
#[derive(Clone)]
struct Install {
    name: String,
    entry: CatalogEntry,
    enable: bool,
    root: bool,
    /// plugin API 1.22: FORCE=1, passed on to ENABLE_PLUGIN
    force: bool,
    tmp: String,
    dest: String,
}

/// UPDATE_PLUGIN's job; `after` is the list its closures append to
struct Update {
    name: String,
    d: String,
    on: bool,
    before: String,
    before_full: String,
    subs_before: String,
    after: RefCell<Option<String>>,
    /// plugin API 1.17: one of Kiln's own plugins, installed before it
    /// was pinned; kiln.pinned set after the catalog's commit is out
    pin_now: bool,
    /// plugin API 1.22: switched off for the update (a confirmed plugin):
    /// Klipper restarts even when nothing changed
    reask: bool,
}

/// `_pin`'s then()
#[derive(Clone)]
enum Then {
    /// INSTALL_PLUGIN's cloned()
    Cloned(Rc<Install>),
    /// UPDATE_PLUGIN's `lambda: done(0, "")`
    Updated(Rc<Update>),
}

/// A git job's done(rc, output)
enum Done {
    /// INSTALL_PLUGIN's done (the clone)
    Clone(Rc<Install>),
    /// INSTALL_PLUGIN's submodules_done
    InstallSubmodules(Rc<Install>),
    /// `_pin`'s fetched; `cleanup` the folder removed on a failure
    PinFetched { d: String, commit: String, then: Then, cleanup: Option<String> },
    /// UPDATE_PLUGIN's done (the pull)
    Pull(Rc<Update>),
    /// UPDATE_PLUGIN's fetched (a pinned plugin)
    Fetch(Rc<Update>, String),
    /// UPDATE_PLUGIN's submodules_done
    UpdateSubmodules(Rc<Update>),
    /// UPDATE_PLUGIN_CATALOG's done (ad5x_plugins.py catalog-fetch)
    Catalog,
}

/// A root request's done(answer)
enum RootDone {
    /// _update_done
    Update,
    /// ENABLE_PLUGIN's done: install.sh, then plugins.cfg (plugin API
    /// 1.22: confirm_key saved when this ENABLE_PLUGIN confirms it)
    Install { name: String, version: String, source: String, restart: bool, confirm_key: Option<String>, saved_sections: Vec<String> },
    /// ENABLE_PLUGIN FORCE=1 of a plugin on but not confirmed (plugin API
    /// 1.22, _confirm_enabled's done): install.sh or update.sh, then the
    /// confirmation
    Confirm { name: String, action: &'static str, key: String, restart: bool },
    /// UPDATE_PLUGIN of a confirmed plugin (plugin API 1.22): uninstall.sh,
    /// off, then the update
    UpdateOff { name: String, d: String, msg: String },
    /// DISABLE_PLUGIN's done: uninstall.sh, then off
    Disable { name: String, restart: bool },
    /// DISABLE_PLUGIN's done for a plugin off already
    Uninstall,
    /// REMOVE_PLUGIN's done
    Remove { name: String, info: Option<Info>, on: bool },
}

/// ad5x_plugins.AD5XPlugins at runtime (Host.pkg_p.plugins)
pub struct Plugins {
    pub plugins_file: String,
    pub moonraker_file: String,
    pub shipped_dir: String,
    pub user_dir: String,
    pub staging_dir: String,
    pub catalog_file: String,
    /// plugin API 1.17: catalog_download (None: the default rule) and
    /// catalog_key_file
    pub catalog_download: Option<String>,
    pub catalog_key_file: String,
    /// the paired klippy's folder: UPDATE_PLUGIN_CATALOG runs its
    /// extras/ad5x_plugins.py
    pub klippy_dir: String,
    pub restart_file: String,
    pub ifs_mcu_dir: String,
    pub ifs_flag: String,
    pub generic_ifs_cfg: String,
    pub roots_dir: String,
    pub agent_dir: String,
    pub uses_active: bool,
    /// the catalog as this printer offers it (shown_catalog); catalog_all:
    /// every entry, for is_official
    pub catalog: OrderedMap<CatalogEntry>,
    pub catalog_all: OrderedMap<CatalogEntry>,
    pub job_file: String,
    pub job: Job,
    /// a new number each time self.job is a new dict (`self.job is job`)
    job_id: u64,
    proc: Option<Child>,
    job_done: Option<Done>,
    job_end: f64,
    root_done: Option<RootDone>,
    root_end: f64,
    pub root_updates: Vec<String>,
    pub found: OrderedMap<Info>,
    user_dir_mtime: Option<i128>,
    next_dir_check: f64,
    pub loaded: Vec<String>,
    pub active: Vec<String>,
    pub skipped: OrderedMap<String>,
    pub warnings: Vec<String>,
    pub ifs_owner: String,
    /// S61klipper's record (stage 8 H1): the host, why, the record
    pub host: String,
    pub host_reason: String,
    pub host_record: Option<serde_json::Value>,
    /// plugin API 1.22: device.json, the probe's answers, the registry;
    /// the printer as last read (_scan, INSTALL_PLUGIN); the owner's
    /// confirmations
    pub device_files: (String, String, String),
    pub device: kp::Device,
    pub confirm_file: String,
    /// plugin API 1.23: probe plugins' calibration moved aside
    pub saved_dir: String,
}

#[optimize(size)]
fn pl(h: &mut Host) -> &mut Plugins {
    h.pkg_p.plugins.as_mut().expect("[ad5x_plugins]")
}

// ---- the load ----

/// ad5x_plugins.load_config (AD5XPlugins.__init__): kiln-config's shape
/// with its file writes on (plugins-active.cfg, the IFS pins' link), then
/// the runtime state, the saved job, klippy:ready
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    kp::set_runtime(true);
    let o = kp::ad5x_plugins_load_config(p, config);
    kp::set_runtime(false);
    let o = o?;
    let c = o.downcast_ref::<kp::AD5XPlugins>().ok_or_else(|| load::not_ported("ad5x_plugins object"))?;
    let job_file = pyos::join(&c.user_dir, ".last-job.json");
    let pl = Plugins {
        plugins_file: c.plugins_file.clone(),
        moonraker_file: c.moonraker_file.clone(),
        shipped_dir: c.shipped_dir.clone(),
        user_dir: c.user_dir.clone(),
        staging_dir: c.staging_dir.clone(),
        catalog_file: c.catalog_file.clone(),
        catalog_download: c.catalog_download.clone(),
        catalog_key_file: c.catalog_key_file.clone(),
        klippy_dir: kiln_config::modules::heaters::klippy_dir(p),
        restart_file: c.restart_file.clone(),
        ifs_mcu_dir: c.ifs_mcu_dir.clone(),
        ifs_flag: c.ifs_flag.clone(),
        generic_ifs_cfg: c.generic_ifs_cfg.clone(),
        roots_dir: c.roots_dir.clone(),
        agent_dir: c.agent_dir.clone(),
        uses_active: c.uses_active,
        catalog: c.catalog.clone(),
        catalog_all: c.catalog_all.clone(),
        job: saved_job(&job_file),
        job_file,
        job_id: 0,
        proc: None,
        job_done: None,
        job_end: 0.,
        root_done: None,
        root_end: 0.,
        root_updates: Vec::new(),
        found: c.found.clone(),
        user_dir_mtime: dir_mtime(&c.user_dir),
        next_dir_check: 0.,
        loaded: c.loaded.clone(),
        active: c.active.clone(),
        skipped: {
            let mut m = OrderedMap::new();
            for (k, v) in &c.skipped {
                m.insert(k, v.clone());
            }
            m
        },
        warnings: c.warnings.clone(),
        ifs_owner: c.ifs_owner.clone(),
        host: c.host.clone(),
        host_reason: c.host_reason.clone(),
        host_record: c.host_record.clone(),
        device_files: c.device_files.clone(),
        device: c.device.clone(),
        confirm_file: c.confirm_file.clone(),
        saved_dir: c.saved_dir.clone(),
    };
    super::modules(p).borrow_mut().x.pkg_p.plugins = Some(pl);
    load::on(p, "klippy:ready", |h, _| {
        handle_ready(h);
        Ok(())
    });
    load::ported(p, &["ENABLE_PLUGIN", "DISABLE_PLUGIN", "LIST_PLUGINS", "INSTALL_PLUGIN", "UPDATE_PLUGIN", "REMOVE_PLUGIN", "UPDATE_PLUGIN_CATALOG"])?;
    Ok(o)
}

/// The last job survives a restart (__init__: done or failed only)
#[optimize(size)]
fn saved_job(path: &str) -> Job {
    let mut job = Job::new("", "", "idle", "");
    let Ok(text) = std::fs::read_to_string(path) else { return job };
    let Ok(PyVal::Dict(items)) = pyval::json_loads(&text) else { return job };
    let get = |k: &str| items.iter().find(|(n, _)| matches!(n, PyVal::Str(s) if s == k)).map(|(_, v)| v.clone());
    if !matches!(get("state"), Some(PyVal::Str(s)) if s == "done" || s == "failed") {
        return job;
    }
    // str(saved.get(k, ''))
    let s = |k: &str| get(k).map(|v| pyval::str_of(&v)).unwrap_or_default();
    job = Job { name: s("name"), action: s("action"), state: s("state"), message: s("message") };
    job
}

/// dir_mtime: os.stat(path).st_mtime_ns, None when it isn't there
#[optimize(size)]
fn dir_mtime(path: &str) -> Option<i128> {
    use std::os::unix::fs::MetadataExt;
    let m = std::fs::metadata(path).ok()?;
    Some(m.mtime() as i128 * 1_000_000_000 + m.mtime_nsec() as i128)
}

// ---- small helpers ----

// AD5XPlugins._scan (the device read again first)
#[optimize(size)]
fn rescan(h: &mut Host) {
    let p = pl(h);
    p.device = read_device(p);
    p.found = kp::scan(&p.shipped_dir, &p.user_dir, &p.roots_dir, &p.catalog_file, p.catalog_download.as_deref(), &p.device);
}

// AD5XPlugins._read_catalog: every entry, and the ones this printer offers
#[optimize(size)]
fn read_catalog(p: &mut Plugins) {
    p.catalog_all = kp::read_catalog(&p.catalog_file, p.catalog_download.as_deref());
    p.catalog = kp::shown_catalog(&p.catalog_all, &p.device);
}

// read_device(*self.device_files)
#[optimize(size)]
fn read_device(p: &Plugins) -> kp::Device {
    kp::read_device(&p.device_files.0, &p.device_files.1, &p.device_files.2)
}

// AD5XPlugins._warn
#[optimize(size)]
fn warn(h: &mut Host, msg: &str) {
    log::warning(&format!("ad5x_plugins: {msg}"));
    pl(h).warnings.push(msg.to_string());
    h.printer_runtime_warning(msg);
}

/// read_enabled(path): logging.warning for an unusable file
#[optimize(size)]
fn read_enabled(path: &str) -> (Vec<String>, Option<Vec<String>>) {
    kp::read_enabled_with(path, &|m| log::warning(m))
}

/// gcmd.get('NAME').strip().lower()
#[optimize(size)]
fn name_param(gcmd: &GCodeCommand) -> Result<String, kiln_motion::CommandError> {
    Ok(strip(&gcmd.get("NAME", None)?.unwrap()).to_lowercase())
}

/// gcmd.get_int(name, default)
#[optimize(size)]
fn int_param(gcmd: &GCodeCommand, name: &str, default: i128) -> Result<i128, kiln_motion::CommandError> {
    Ok(gcmd.get_int(name, Some(Some(default)), Check::NONE)?.unwrap())
}

/// text[-n:] (Python's code points)
#[optimize(size)]
fn tail(s: &str, n: usize) -> &str {
    let count = s.chars().count();
    if count <= n {
        return s;
    }
    let skip = count - n;
    let (i, _) = s.char_indices().nth(skip).unwrap();
    &s[i..]
}

/// text[:n] (Python's code points)
#[optimize(size)]
fn head(s: &str, n: usize) -> &str {
    match s.char_indices().nth(n) {
        Some((i, _)) => &s[..i],
        None => s,
    }
}

/// os.path.exists
#[optimize(size)]
fn exists(p: &str) -> bool {
    std::path::Path::new(p).exists()
}

/// os.path.lexists
#[optimize(size)]
fn lexists(p: &str) -> bool {
    std::fs::symlink_metadata(p).is_ok()
}

/// os.path.islink
#[optimize(size)]
fn islink(p: &str) -> bool {
    std::fs::symlink_metadata(p).is_ok_and(|m| m.file_type().is_symlink())
}

/// unlink_quiet
#[optimize(size)]
fn unlink_quiet(path: &str) {
    let _ = std::fs::remove_file(path);
}

/// The environment git runs with: dict(os.environ, GIT_TERMINAL_PROMPT='0'),
/// `extra`, then setdefault('HOME', '/home/klipper')
#[optimize(size)]
fn git_env(set: &[(&str, &str)], extra: &[(String, String)]) -> Vec<(String, String)> {
    let mut env: Vec<(String, String)> = std::env::vars().collect();
    let mut put = |k: &str, v: &str| match env.iter_mut().find(|(n, _)| n == k) {
        Some(e) => e.1 = v.to_string(),
        None => env.push((k.to_string(), v.to_string())),
    };
    for (k, v) in set {
        put(k, v);
    }
    for (k, v) in extra {
        put(k, v);
    }
    if !env.iter().any(|(k, _)| k == "HOME") {
        env.push(("HOME".into(), "/home/klipper".into()));
    }
    env
}

#[optimize(size)]
fn argv(v: &[&str]) -> Vec<String> {
    v.iter().map(|s| s.to_string()).collect()
}

/// str(list) of an argv
#[optimize(size)]
fn argv_repr(a: &[String]) -> String {
    format!("[{}]", a.iter().map(|s| repr_str(s)).collect::<Vec<_>>().join(", "))
}

/// git_output: git's output without the git-sh-i18n--envsubst lines
#[optimize(size)]
fn git_output(text: &str) -> String {
    let lines: Vec<String> = kp::splitlines(text).into_iter().filter(|l| !l.contains("sh-i18n--envsubst")).collect();
    strip(&lines.join("\n")).to_string()
}

/// run_git: (rc, output) of a short git command (stdout and stderr
/// together); rc None when git can't run or takes longer than timeout
#[optimize(size)]
fn run_git(a: Vec<String>, extra_env: &[(String, String)], timeout: f64, data: Option<&[u8]>) -> (Option<i32>, String) {
    let env = git_env(&[("GIT_TERMINAL_PROMPT", "0")], extra_env);
    let spec = Spec { argv: a.clone(), env: Some(env), stdout: Out::Pipe, stderr: Out::Stdout, new_session: false };
    match spawn::run_input(&spec, timeout, data) {
        Ok((rc, out)) => (Some(rc), git_output(&String::from_utf8_lossy(&out))),
        Err(e) if e.kind() == io::ErrorKind::TimedOut => {
            (None, format!("Command '{}' timed out after {} seconds", argv_repr(&a), kiln_py::repr(timeout)))
        }
        Err(e) => (None, spawn::py_error(&e, &a[0])),
    }
}

#[optimize(size)]
fn git(a: &[&str]) -> (Option<i32>, String) {
    run_git(argv(a), &[], GIT_LOCAL_TIMEOUT, None)
}

/// UPDATE_PLUGIN's rev(): check_output(git rev-parse WHAT HEAD) with
/// klippy's own environment, "?" when it fails
#[optimize(size)]
fn rev(d: &str, what: &str) -> String {
    let spec = Spec { argv: argv(&["git", "-C", d, "rev-parse", what, "HEAD"]), env: None, stdout: Out::Pipe, stderr: Out::Null, new_session: false };
    match spawn::run(&spec, 1e9) {
        Ok((0, out)) => strip(&String::from_utf8_lossy(&out)).to_string(),
        _ => "?".into(),
    }
}

/// submodule_env
#[optimize(size)]
fn submodule_env(protocols: Option<&str>) -> Vec<(String, String)> {
    vec![
        ("GIT_ALLOW_PROTOCOL".into(), protocols.unwrap_or(SUBMODULE_PROTOCOLS).into()),
        ("GIT_PROTOCOL_FROM_USER".into(), "0".into()),
        ("GIT_TERMINAL_PROMPT".into(), "0".into()),
    ]
}

/// submodule_git
#[optimize(size)]
fn submodule_git(d: &str, rest: &[&str]) -> Vec<String> {
    let mut a = argv(&["git", "-c", "protocol.file.allow=never", "-c", "protocol.ext.allow=never", "-C", d]);
    a.extend(argv(rest));
    a
}

/// has_submodules
#[optimize(size)]
fn has_submodules(d: &str) -> bool {
    lexists(&pyos::join(d, ".gitmodules"))
}

/// submodule_update_argv
#[optimize(size)]
fn submodule_update_argv(d: &str) -> Vec<String> {
    let mut a = submodule_git(d, &["submodule", "--quiet", "update", "--init", "--recursive"]);
    if exists(&pyos::join(d, ".git/shallow")) {
        a.extend(argv(&["--depth", "1"]));
    }
    a
}

/// submodule_state: git submodule status --recursive, "" without
#[optimize(size)]
fn submodule_state(d: &str) -> String {
    if !has_submodules(d) {
        return String::new();
    }
    match run_git(submodule_git(d, &["submodule", "status", "--recursive"]), &submodule_env(None), GIT_LOCAL_TIMEOUT, None) {
        (Some(0), out) => out,
        _ => String::new(),
    }
}

/// resolve_submodule_url: a relative .gitmodules URL against the
/// plugin's own; None when it can't be resolved
#[optimize(size)]
pub fn resolve_submodule_url(url: &str, parent: Option<&str>) -> Option<String> {
    if !(url.starts_with("./") || url.starts_with("../")) {
        return Some(url.to_string());
    }
    // ^([A-Za-z][A-Za-z0-9+.-]*://[^/]*)(/.*)?$
    let parent = parent.unwrap_or("");
    let sep = parent.find("://")?;
    let scheme = &parent[..sep];
    let sb = scheme.as_bytes();
    if sb.is_empty() || !sb[0].is_ascii_alphabetic() || !sb[1..].iter().all(|c| c.is_ascii_alphanumeric() || matches!(c, b'+' | b'.' | b'-')) {
        return None;
    }
    let rest = &parent[sep + 3..];
    let (host, path) = match rest.find('/') {
        Some(i) => (&rest[..i], &rest[i..]),
        None => (rest, ""),
    };
    // '.' doesn't match a newline ($ only before a final one)
    let path = path.strip_suffix('\n').unwrap_or(path);
    if host.contains('\n') || path.contains('\n') {
        return None;
    }
    let base = format!("{scheme}://{host}");
    let mut path: Vec<&str> = path.split('/').filter(|p| !p.is_empty()).collect();
    let mut rest = url;
    while rest.starts_with("./") || rest.starts_with("../") {
        if let Some(r) = rest.strip_prefix("../") {
            path.pop()?;
            rest = r;
        } else {
            rest = &rest[2..];
        }
    }
    let parts: Vec<&str> = rest.split('/').filter(|p| !p.is_empty()).collect();
    if parts.is_empty() || parts.iter().any(|p| *p == "." || *p == "..") {
        return None;
    }
    path.extend(parts);
    Some(format!("{base}/{}", path.join("/")))
}

/// read_gitmodules: {name: {var: value}} as git reads the file; Err is
/// the ValueError's text
#[optimize(size)]
fn read_gitmodules(d: &str) -> Result<Vec<(String, Vec<(String, String)>)>, String> {
    let path = pyos::join(d, ".gitmodules");
    if !lexists(&path) {
        return Ok(Vec::new());
    }
    if islink(&path) {
        return Err("it is a link".into());
    }
    let text = kp::read_regular(&path, kp::READ_LIMIT).map_err(|e| e.text().to_string())?;
    let (rc, out) = run_git(argv(&["git", "config", "-f", "-", "-z", "--get-regexp", r"^submodule\."]), &[], GIT_LOCAL_TIMEOUT, Some(text.as_bytes()));
    if rc == Some(1) && out.is_empty() {
        return Ok(Vec::new());
    }
    if rc != Some(0) {
        return Err(format!("git can't read it: {}", tail(&out, 200)));
    }
    let mut subs: Vec<(String, Vec<(String, String)>)> = Vec::new();
    for item in out.split('\0') {
        if item.is_empty() {
            continue;
        }
        let (key, val) = item.split_once('\n').unwrap_or((item, ""));
        let key = key.get("submodule.".len()..).unwrap_or("");
        let (name, var) = key.rsplit_once('.').unwrap_or(("", key));
        if !name.is_empty() {
            let i = match subs.iter().position(|(n, _)| n == name) {
                Some(i) => i,
                None => {
                    subs.push((name.to_string(), Vec::new()));
                    subs.len() - 1
                }
            };
            let vars = &mut subs[i].1;
            match vars.iter_mut().find(|(k, _)| k == var) {
                Some(v) => v.1 = val.to_string(),
                None => vars.push((var.to_string(), val.to_string())),
            }
        }
    }
    Ok(subs)
}

/// submodule_errors: why the plugin's submodules won't be fetched
#[optimize(size)]
fn submodule_errors(d: &str, parent: Option<&str>) -> Vec<String> {
    let mut subs = match read_gitmodules(d) {
        Ok(s) => s,
        Err(e) => return vec![format!(".gitmodules: {e}")],
    };
    let schemes: Vec<String> = SUBMODULE_PROTOCOLS.split(':').filter(|p| !p.is_empty()).map(|p| format!("{p}://")).collect();
    let mut errors = Vec::new();
    kiln_py::sort_by(&mut subs, |a, b| a.0.cmp(&b.0));
    for (name, sub) in &subs {
        let get = |k: &str| sub.iter().find(|(n, _)| n == k).map(|(_, v)| v.as_str()).unwrap_or("");
        let (url, path) = (get("url"), get("path"));
        let what = format!("submodule '{name}'");
        if url.is_empty() {
            errors.push(format!("{what} has no url"));
        } else if url.chars().any(|c| (c as u32) < 32) {
            errors.push(format!("{what}: its url has control characters"));
        } else {
            match resolve_submodule_url(url, parent) {
                None => errors.push(format!("{what}: url '{url}' leads out of the plugin's host or has no https URL to be relative to")),
                Some(full) if !schemes.iter().any(|s| full.starts_with(s.as_str())) => {
                    errors.push(format!("{what}: url '{url}' is not https:// (only https submodules are fetched)"))
                }
                _ => {}
            }
        }
        let norm = path.replace('\\', "/");
        let parts: Vec<&str> = norm.split('/').collect();
        if path.is_empty()
            || path.starts_with('/')
            || path.contains('\\')
            || parts.iter().any(|p| matches!(*p, "" | "." | ".."))
            || parts[0].to_lowercase() == ".git"
            || path.chars().any(|c| (c as u32) < 32)
        {
            errors.push(format!("{what}: path '{path}' is not a folder inside the plugin"));
        }
        if get("update").starts_with('!') {
            errors.push(format!("{what}: update = !command is refused"));
        }
    }
    errors
}

/// root_from_git: root/ is what the plugin's git checkout holds
#[optimize(size)]
fn root_from_git(d: &str) -> bool {
    if !std::path::Path::new(&pyos::join(d, ".git")).is_dir() {
        return false;
    }
    let env = git_env(&[("GIT_TERMINAL_PROMPT", "0"), ("GIT_OPTIONAL_LOCKS", "0")], &[]);
    let spec = Spec {
        argv: argv(&["git", "-C", d, "status", "--porcelain", "--ignored", "--untracked-files=all", "--", "root"]),
        env: Some(env),
        stdout: Out::Pipe,
        stderr: Out::Null,
        new_session: false,
    };
    match spawn::run(&spec, 60.) {
        Ok((rc, out)) => rc == 0 && kiln_py::bytes_strip(&out).is_empty(),
        Err(_) => false,
    }
}

// ---- files ----

/// shutil.rmtree(path, ignore_errors=True)
#[optimize(size)]
fn rmtree_quiet(path: &str) {
    if islink(path) {
        // "Cannot call rmtree on a symbolic link", ignored
        return;
    }
    let _ = rmtree(path);
}

/// shutil.rmtree(path): the first error's str(); an unlink's carries the
/// entry's name, the other calls' the full path (Python 3.14's fd walk)
#[optimize(size)]
fn rmtree(path: &str) -> Result<(), String> {
    let md = std::fs::symlink_metadata(path).map_err(|e| os_error(&e, path))?;
    if md.file_type().is_symlink() {
        return Err("Cannot call rmtree on a symbolic link".into());
    }
    let rd = std::fs::read_dir(path).map_err(|e| os_error(&e, path))?;
    let mut dirs = Vec::new();
    for e in rd {
        let e = e.map_err(|e| os_error(&e, path))?;
        let name = e.file_name().to_string_lossy().into_owned();
        let full = pyos::join(path, &name);
        if e.file_type().is_ok_and(|t| t.is_dir()) {
            dirs.push(full);
            continue;
        }
        match std::fs::remove_file(&full) {
            Err(err) if err.kind() != io::ErrorKind::NotFound => return Err(os_error(&err, &name)),
            _ => {}
        }
    }
    // the stack: the last directory pushed first
    for d in dirs.iter().rev() {
        rmtree(d)?;
    }
    std::fs::remove_dir(path).map_err(|e| os_error(&e, path))
}

/// shutil.copytree(src, dst, symlinks=True) with copy2 (shutil.move
/// across file systems)
#[optimize(size)]
fn copytree(src: &str, dst: &str) -> Result<(), String> {
    std::fs::create_dir_all(dst).map_err(|e| os_error(&e, dst))?;
    let rd = std::fs::read_dir(src).map_err(|e| os_error(&e, src))?;
    for e in rd {
        let e = e.map_err(|e| os_error(&e, src))?;
        let name = e.file_name().to_string_lossy().into_owned();
        let (s, d) = (pyos::join(src, &name), pyos::join(dst, &name));
        let t = e.file_type().map_err(|e| os_error(&e, &s))?;
        if t.is_symlink() {
            let target = std::fs::read_link(&s).map_err(|e| os_error(&e, &s))?;
            std::os::unix::fs::symlink(&target, &d).map_err(|e| os_error2(&e, &target.to_string_lossy(), &d))?;
        } else if t.is_dir() {
            copytree(&s, &d)?;
        } else {
            std::fs::copy(&s, &d).map_err(|e| os_error(&e, &s))?;
            copystat(&s, &d);
        }
    }
    copystat(src, dst);
    Ok(())
}

/// shutil.copystat: mode and times
#[optimize(size)]
fn copystat(src: &str, dst: &str) {
    let Ok(m) = std::fs::metadata(src) else { return };
    let _ = std::fs::set_permissions(dst, m.permissions());
    if let (Ok(a), Ok(mt)) = (m.accessed(), m.modified())
        && let Ok(f) = std::fs::File::open(dst)
    {
        let _ = f.set_times(std::fs::FileTimes::new().set_accessed(a).set_modified(mt));
    }
}

/// shutil.move(src, dst) for a folder (rename, else copy and delete)
#[optimize(size)]
fn move_tree(src: &str, dst: &str) -> Result<(), String> {
    if std::fs::rename(src, dst).is_ok() {
        return Ok(());
    }
    copytree(src, dst)?;
    rmtree(src)
}

/// write_new: data into path as a new file renamed into place
#[optimize(size)]
fn write_new(path: &str, data: &[u8]) -> Result<(), String> {
    use std::io::Write;
    use std::os::unix::fs::OpenOptionsExt;
    let tmp = pyos::join(&pyos::dirname(path), &format!(".{}.tmp", pyos::split(path).1));
    match std::fs::remove_file(&tmp) {
        Err(e) if e.kind() != io::ErrorKind::NotFound => return Err(os_error(&e, &tmp)),
        _ => {}
    }
    let mut f = std::fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .custom_flags(libc::O_NOFOLLOW)
        .mode(0o644)
        .open(&tmp)
        .map_err(|e| os_error(&e, &tmp))?;
    f.write_all(data).map_err(|e| kiln_py::os_error0(&e))?;
    drop(f);
    std::fs::rename(&tmp, path).map_err(|e| os_error2(&e, &tmp, path))
}

/// hashlib.sha256(data).hexdigest() (kiln-config's, which checks the
/// native plugin ports' files with it)
pub use kiln_config::modules::kiln_plugins::sha256_hex;

/// A USTAR header as Python's tarfile writes it (TarInfo.tobuf,
/// USTAR_FORMAT): mtime, uid and gid 0, no user or group names
#[optimize(size)]
fn tar_header(name: &str, mode: u32, size: usize, dir: bool) -> Result<[u8; 512], String> {
    let (prefix, name) = if name.len() > 100 {
        // _posix_split_name
        let comps: Vec<&str> = name.split('/').collect();
        let mut split = None;
        for i in 1..comps.len() {
            let (p, n) = (comps[..i].join("/"), comps[i..].join("/"));
            if p.len() <= 155 && n.len() <= 100 {
                split = Some((p, n));
                break;
            }
        }
        split.ok_or_else(|| "name is too long".to_string())?
    } else {
        (String::new(), name.to_string())
    };
    let mut b = [0u8; 512];
    let put = |b: &mut [u8; 512], at: usize, len: usize, s: &[u8]| b[at..at + s.len().min(len)].copy_from_slice(&s[..s.len().min(len)]);
    // itn: "%0*o" % (digits - 1, n) + NUL
    let itn = |n: usize, digits: usize| format!("{:0w$o}\0", n, w = digits - 1).into_bytes();
    put(&mut b, 0, 100, name.as_bytes());
    put(&mut b, 100, 8, &itn(mode as usize & 0o7777, 8));
    put(&mut b, 108, 8, &itn(0, 8));
    put(&mut b, 116, 8, &itn(0, 8));
    put(&mut b, 124, 12, &itn(size, 12));
    put(&mut b, 136, 12, &itn(0, 12));
    put(&mut b, 148, 8, b"        ");
    b[156] = if dir { b'5' } else { b'0' };
    put(&mut b, 257, 8, b"ustar\x0000");
    put(&mut b, 345, 155, prefix.as_bytes());
    // calc_chksums: the unsigned sum, "%06o\0" then the space left
    let sum: u32 = b.iter().map(|&x| x as u32).sum();
    put(&mut b, 148, 7, format!("{sum:06o}\0").as_bytes());
    Ok(b)
}

/// pack_root: the plugin's root/ folder as the tar the root update agent
/// unpacks, and its sha256 (the same files: the same bytes). Err: str()
/// of the ValueError or OSError
#[optimize(size)]
pub fn pack_root(root_dir: &str) -> Result<(Vec<u8>, String), String> {
    if islink(root_dir) {
        return Err("root/ is a link".into());
    }
    let mut buf: Vec<u8> = Vec::new();
    #[optimize(size)]
    fn add(buf: &mut Vec<u8>, root_dir: &str, rel: &str) -> Result<(), String> {
        let dir = pyos::join(root_dir, rel);
        let mut names: Vec<String> =
            std::fs::read_dir(&dir).map_err(|e| os_error(&e, &dir))?.flatten().map(|e| e.file_name().to_string_lossy().into_owned()).collect();
        kiln_py::sort(&mut names);
        for name in names {
            let path = if rel.is_empty() { name.clone() } else { pyos::join(rel, &name) };
            let full = pyos::join(root_dir, &path);
            let st = std::fs::symlink_metadata(&full).map_err(|e| os_error(&e, &full))?;
            let t = st.file_type();
            if t.is_dir() {
                buf.extend_from_slice(&tar_header(&format!("{path}/"), 0o755, 0, true)?);
                add(buf, root_dir, &path)?;
            } else if t.is_file() {
                use std::io::Read;
                use std::os::unix::fs::{OpenOptionsExt, PermissionsExt};
                let mode = if st.permissions().mode() & 0o111 != 0 { 0o755 } else { 0o644 };
                let mut f = std::fs::OpenOptions::new()
                    .read(true)
                    .custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK)
                    .open(&full)
                    .map_err(|e| os_error(&e, &full))?;
                if !f.metadata().is_ok_and(|m| m.file_type().is_file()) {
                    return Err(format!("root/{path} changed while read"));
                }
                let mut data = Vec::new();
                (&mut f).take(ROOT_TAR_MAX as u64 + 1).read_to_end(&mut data).map_err(|e| kiln_py::os_error0(&e))?;
                buf.extend_from_slice(&tar_header(&path, mode, data.len(), false)?);
                buf.extend_from_slice(&data);
                // the data's last block filled with NULs
                let rem = data.len() % 512;
                if rem != 0 {
                    buf.resize(buf.len() + 512 - rem, 0);
                }
            } else {
                return Err(format!("root/{path} is not a plain file or folder (links, FIFOs and devices are refused)"));
            }
            if buf.len() > ROOT_TAR_MAX {
                return Err(format!("root/ is over {} MB", ROOT_TAR_MAX >> 20));
            }
        }
        Ok(())
    }
    add(&mut buf, root_dir, "")?;
    // tar.close(): two zero blocks, then the record (20 blocks) filled
    buf.resize(buf.len() + 1024, 0);
    let rem = buf.len() % 10240;
    if rem != 0 {
        buf.resize(buf.len() + 10240 - rem, 0);
    }
    if buf.len() > ROOT_TAR_MAX {
        return Err(format!("root/ is over {} MB", ROOT_TAR_MAX >> 20));
    }
    let sha = sha256_hex(&buf);
    Ok((buf, sha))
}

// ---- Moonraker ----

/// One section of config_sections: its name and options (option ->
/// (value, line numbers)), and every line number of the section
pub struct Section {
    pub name: String,
    pub opts: Vec<(String, (String, Vec<usize>))>,
    pub lines: Vec<usize>,
}

impl Section {
    #[optimize(size)]
    fn get(&self, k: &str) -> Option<&(String, Vec<usize>)> {
        self.opts.iter().find(|(n, _)| n == k).map(|(_, v)| v)
    }
}

/// str.expandtabs(4)
#[optimize(size)]
fn expandtabs(s: &str) -> String {
    let mut out = String::new();
    let mut col = 0;
    for c in s.chars() {
        match c {
            '\t' => {
                let n = 4 - col % 4;
                out.extend(std::iter::repeat_n(' ', n));
                col += n;
            }
            '\n' | '\r' => {
                out.push(c);
                col = 0;
            }
            c => {
                out.push(c);
                col += 1;
            }
        }
    }
    out
}

/// config_sections: a Moonraker config file's sections as Moonraker reads
/// them (confighelper.py _parse_file), the part before the first section
/// first (name "")
#[optimize(size)]
pub fn config_sections(text: &str) -> Vec<Section> {
    let mut out = vec![Section { name: String::new(), opts: Vec::new(), lines: Vec::new() }];
    let mut opt_indent: i64 = -1;
    let mut last: Option<String> = None;
    for (i, raw) in kp::splitlines(text).iter().enumerate() {
        let cur = out.last_mut().unwrap();
        let ls = kiln_py::text::lstrip(raw);
        if strip(raw).is_empty() || ls.starts_with('#') || ls.starts_with(';') {
            cur.lines.push(i);
            continue;
        }
        let mut line = expandtabs(raw);
        // re.search(r" +[#;]", line): cut at the first space run before
        // a # or ;
        let b = line.as_bytes();
        let mut cut = None;
        let mut j = 0;
        while j < b.len() {
            if b[j] == b' ' {
                let mut k = j;
                while k < b.len() && b[k] == b' ' {
                    k += 1;
                }
                if k < b.len() && (b[k] == b'#' || b[k] == b';') {
                    cut = Some(j);
                    break;
                }
                j = k;
            } else {
                j += 1;
            }
        }
        if let Some(c) = cut {
            line.truncate(c);
        }
        // re.sub(r" \\(#|;)", r" \1", line)
        let line = line.replace(" \\#", " #").replace(" \\;", " ;");
        let indent = (line.chars().count() - kiln_py::text::lstrip(&line).chars().count()) as i64;
        if opt_indent != -1 && indent > opt_indent {
            // a value over several lines
            cur.lines.push(i);
            if let Some(k) = &last
                && let Some((_, (v, at))) = cur.opts.iter_mut().find(|(n, _)| n == k)
            {
                v.push('\n');
                v.push_str(strip(&line));
                at.push(i);
            }
            continue;
        }
        // MOONRAKER_SECTION_RE.match(line): \s*\[([^]]+)\]
        let t = kiln_py::text::lstrip(&line);
        if let Some(r) = t.strip_prefix('[')
            && let Some(e) = r.find(']')
            && e > 0
        {
            opt_indent = -1;
            last = None;
            out.push(Section { name: r[..e].to_string(), opts: Vec::new(), lines: vec![i] });
            continue;
        }
        opt_indent = indent;
        let (key, value) = match line.find([':', '=']) {
            Some(k) => (&line[..k], &line[k + 1..]),
            None => (line.as_str(), ""),
        };
        let k = strip(key).to_lowercase();
        let v = (strip(value).to_string(), vec![i]);
        match cur.opts.iter_mut().find(|(n, _)| *n == k) {
            Some(e) => e.1 = v,
            None => cur.opts.push((k.clone(), v)),
        }
        last = Some(k);
        cur.lines.push(i);
    }
    out
}

/// moonraker_path: a path option as Moonraker's update manager reads it
/// (expanduser for its user), None when it isn't one
#[optimize(size)]
pub fn moonraker_path(value: &str, home: &str) -> Option<String> {
    let mut value = value.to_string();
    if let Some(rest) = value.strip_prefix('~') {
        let (user, slash, rest) = match rest.find('/') {
            Some(i) => (&rest[..i], "/", &rest[i + 1..]),
            None => (rest, "", ""),
        };
        let base = if !user.is_empty() {
            // pwd.getpwnam(user).pw_dir
            let c = std::ffi::CString::new(user).ok()?;
            // SAFETY: getpwnam(3) on a C string; the result read at once
            let pw = unsafe { libc::getpwnam(c.as_ptr()) };
            if pw.is_null() {
                return None;
            }
            // SAFETY: pw_dir of the entry getpwnam returned
            unsafe { std::ffi::CStr::from_ptr((*pw).pw_dir) }.to_string_lossy().into_owned()
        } else {
            home.to_string()
        };
        value = format!("{base}{slash}{rest}");
    }
    if !value.starts_with('/') || value.contains('\n') {
        return None;
    }
    Some(value)
}

/// own_entry_path: an [update_manager] path naming the plugin's folder
#[optimize(size)]
fn own_entry_path(value: &str, plugin_dir: &str) -> bool {
    moonraker_path(value, MOONRAKER_HOME).is_some_and(|p| kp::realpath(&p) == kp::realpath(plugin_dir))
}

/// without_update_manager: a pinned plugin's moonraker.conf without the
/// [update_manager] that updates the plugin itself, relative includes
/// made absolute; None when nothing is left out
#[optimize(size)]
pub fn without_update_manager(text: &str, plugin_dir: &str) -> Option<String> {
    let mut lines = kp::splitlines(text);
    let mut drop: Vec<usize> = Vec::new();
    let mut dropped = false;
    for s in config_sections(text).into_iter().skip(1) {
        if s.name == "update_manager" || s.name.starts_with("update_manager ") {
            let value = s.get("path").map(|v| v.0.clone()).unwrap_or_default();
            if own_entry_path(&value, plugin_dir) {
                drop.extend(&s.lines);
                dropped = true;
            }
        } else if let Some(inc) = s.name.strip_prefix("include ") {
            let inc = strip(inc);
            if !inc.is_empty() && !inc.starts_with('/') {
                lines[s.lines[0]] = format!("[include {}]", pyos::join(plugin_dir, inc));
            }
        }
    }
    if !dropped {
        return None;
    }
    let kept: Vec<&str> = lines.iter().enumerate().filter(|(i, _)| !drop.contains(i)).map(|(_, l)| l.as_str()).collect();
    Some(kept.join("\n") + "\n")
}

/// moonraker_text: the [include] list of the enabled plugins'
/// moonraker.conf files; pinned plugins' files (path -> text) into `files`
#[optimize(size)]
pub fn moonraker_text(names: &[String], found: &OrderedMap<Info>, ifs_flag: &str, pinned_dir: &str, files: &mut Vec<(String, String)>) -> String {
    let mut lines = vec![MOONRAKER_HEADER.trim_end_matches('\n').to_string()];
    let mut updates = false;
    let has_updates = |t: &str| config_sections(t).iter().skip(1).any(|s| s.name.starts_with("update_manager"));
    for name in kp::plan(names, found, None, ifs_flag).0 {
        let info = found.get(&name).unwrap();
        if !info.moonraker {
            continue;
        }
        let path = pyos::join(&info.dir, "moonraker.conf");
        let text = match kp::read_regular(&path, kp::READ_LIMIT) {
            Ok(t) => t,
            Err(e) => {
                log::warning(&format!("ad5x_plugins: {path} skipped: {}", e.text()));
                continue;
            }
        };
        if info.pinned
            && let Some(pinned) = without_update_manager(&text, &info.dir)
        {
            let own = pyos::join(pinned_dir, &format!("{name}.conf"));
            lines.push(format!("# {path} (pinned: its own [update_manager] left out)"));
            lines.push(format!("[include {own}]"));
            updates |= has_updates(&pinned);
            match files.iter_mut().find(|(p, _)| *p == own) {
                Some(f) => f.1 = pinned,
                None => files.push((own, pinned)),
            }
            continue;
        }
        updates |= has_updates(&text);
        lines.push(format!("[include {path}]"));
    }
    if updates {
        lines.push("[update_manager]".into());
        lines.push("enable_system_updates: False".into());
    }
    lines.join("\n") + "\n"
}

/// write_moonraker: the list and the pinned plugins' files in
/// .kiln-pinned/ next to it, old ones removed; Ok(true) if anything
/// changed, Err the OSError's str()
#[optimize(size)]
pub fn write_moonraker(path: &str, names: &[String], found: &OrderedMap<Info>, ifs_flag: &str) -> Result<bool, String> {
    let pdir = pyos::join(&pyos::dirname(path), PINNED_DIR_NAME);
    let mut files = Vec::new();
    let text = moonraker_text(names, found, ifs_flag, &pdir, &mut files);
    let st = match std::fs::symlink_metadata(&pdir) {
        Ok(m) => Some(m),
        Err(e) if e.kind() == io::ErrorKind::NotFound => None,
        Err(e) => return Err(os_error(&e, &pdir)),
    };
    let is_dir = st.as_ref().is_some_and(|m| m.file_type().is_dir());
    let mut changed = false;
    if !files.is_empty() {
        if st.is_none() {
            use std::os::unix::fs::DirBuilderExt;
            std::fs::DirBuilder::new().mode(0o755).create(&pdir).map_err(|e| os_error(&e, &pdir))?;
        } else if !is_dir {
            return Err(format!("{pdir} isn't a folder"));
        }
        kiln_py::sort(&mut files);
        for (p, t) in &files {
            changed |= kp::write_if_changed(p, t)?;
        }
    }
    changed |= kp::write_if_changed(path, &text)?;
    if is_dir {
        let rd = std::fs::read_dir(&pdir).map_err(|e| os_error(&e, &pdir))?;
        for e in rd.flatten() {
            let fname = e.file_name().to_string_lossy().into_owned();
            let p = pyos::join(&pdir, &fname);
            if fname.ends_with(".conf") && !files.iter().any(|(f, _)| *f == p) {
                std::fs::remove_file(&p).map_err(|e| os_error(&e, &p))?;
                changed = true;
            }
        }
    }
    Ok(changed)
}

// ---- AD5XPlugins: startup ----

// AD5XPlugins._write_active: plugins-active.cfg; the plugins that run
#[optimize(size)]
fn write_active(h: &mut Host) -> Vec<String> {
    let p = pl(h);
    let plan_now = |p: &Plugins| kp::plan(&read_enabled(&p.plugins_file).0, &p.found, None, &p.ifs_flag).0;
    if !p.uses_active {
        return plan_now(p);
    }
    match kp::write_active(&p.plugins_file, (&p.shipped_dir, &p.user_dir), &p.found, &p.ifs_flag, &p.device, &|m| log::warning(m)) {
        Ok(a) => a.0,
        Err(e) => {
            log::info(&format!("ad5x_plugins: can't write {}: {e}", kp::active_path(&p.plugins_file)));
            plan_now(p)
        }
    }
}

// AD5XPlugins._sync_ifs_mcu
#[optimize(size)]
fn sync_ifs_mcu(h: &mut Host, names: &[String]) -> bool {
    let p = pl(h);
    match kp::sync_ifs_mcu(names, &p.found, &p.ifs_mcu_dir, &p.ifs_flag, &p.generic_ifs_cfg) {
        Ok(c) => c,
        Err(e) => {
            log::info(&format!("ad5x_plugins: can't update {}: {e}", p.ifs_mcu_dir));
            false
        }
    }
}

// AD5XPlugins._handle_ready
#[optimize(size)]
fn handle_ready(h: &mut Host) {
    let names = pl(h).loaded.clone();
    write_moonraker_rt(h, &names);
    check_root_updates(h);
}

// AD5XPlugins._write_moonraker
#[optimize(size)]
fn write_moonraker_rt(h: &mut Host, names: &[String]) -> bool {
    let p = pl(h);
    match write_moonraker(&p.moonraker_file, names, &p.found, &p.ifs_flag) {
        Ok(c) => c,
        Err(e) => {
            log::info(&format!("ad5x_plugins: can't write {}: {e}", p.moonraker_file));
            false
        }
    }
}

// AD5XPlugins._write_enabled: plugins.cfg with include lines added for
// enable and dropped for disable (and duplicates); Err the OSError's str()
#[optimize(size)]
fn write_enabled(h: &mut Host, enable: &[String], disable: &[String]) -> Result<Vec<String>, String> {
    let p = pl(h);
    let lines = read_enabled(&p.plugins_file).1.unwrap_or_else(|| kp::splitlines(PLUGINS_HEADER));
    let mut out = Vec::new();
    let mut seen: Vec<String> = Vec::new();
    for line in lines {
        if let Some(name) = kp::include_name(&line) {
            if disable.contains(&name) || seen.contains(&name) {
                continue;
            }
            seen.push(name);
        }
        out.push(line);
    }
    for name in enable {
        if !seen.contains(name) {
            out.push(format!("[include {}/plugi[n].cfg]", p.found.get(name).map(|i| i.dir.as_str()).unwrap_or("")));
        }
    }
    kp::write_if_changed(&p.plugins_file, &(out.join("\n") + "\n"))?;
    let names = read_enabled(&p.plugins_file).0;
    let active = write_active(h);
    sync_ifs_mcu(h, &active);
    Ok(names)
}

// ---- AD5XPlugins: commands ----

// AD5XPlugins._check_idle
#[optimize(size)]
fn check_idle(h: &mut Host) -> CResult {
    check_idle_as(h, "switched", "Klipper restarts")
}

// AD5XPlugins._check_idle_job (Kiln f77f931f): install, update, list
// check refused while printing or paused (their end reads every plugin
// folder in the reactor)
#[optimize(size)]
fn check_idle_job(h: &mut Host, doing: &str) -> CResult {
    check_idle_as(h, doing, "try again once it has ended")
}

// AD5XPlugins._check_idle(gcmd, doing, why)
#[optimize(size)]
fn check_idle_as(h: &mut Host, doing: &str, why: &str) -> CResult {
    if h.pstats.is_some() {
        let now = h.monotonic();
        let st = h.print_stats_status(now);
        if let Some(PyVal::Str(s)) = dict_get(&st, "state")
            && BUSY_STATES.contains(&s.as_str())
        {
            return Err(cerr(format!("Plugins can't be {doing} during a print ({why})")));
        }
    }
    Ok(())
}

#[optimize(size)]
fn dict_get<'a>(d: &'a PyVal, k: &str) -> Option<&'a PyVal> {
    match d {
        PyVal::Dict(items) => items.iter().find(|(n, _)| matches!(n, PyVal::Str(s) if s == k)).map(|(_, v)| v),
        _ => None,
    }
}

/// A step's failure: Python's Exception(msg) in a background job, the
/// command's error (gcmd.error, or an exception klippy reports as an
/// internal error) in a command
enum Fail {
    Cmd(kiln_motion::CommandError),
    Exc(String),
}

impl From<kiln_motion::CommandError> for Fail {
    #[optimize(size)]
    fn from(e: kiln_motion::CommandError) -> Fail {
        Fail::Cmd(e)
    }
}

impl Fail {
    /// str(e) of the exception a background step sees
    #[optimize(size)]
    fn text(self) -> String {
        match self {
            Fail::Cmd(e) => e.0.trim_start_matches(crate::gcode::INTERNAL).to_string(),
            Fail::Exc(s) => s,
        }
    }
    #[optimize(size)]
    fn cmd(self) -> kiln_motion::CommandError {
        match self {
            Fail::Cmd(e) => e,
            Fail::Exc(s) => internal(s),
        }
    }
}

// AD5XPlugins._apply: plugins.cfg written, Moonraker restarted if its
// parts changed, then Klipper (RESTART=0: later). gcmd None: from a
// background job (restart given)
#[optimize(size)]
fn apply(h: &mut Host, gcmd: Option<&GCodeCommand>, enable: &[String], disable: &[String], restart: Option<bool>) -> Result<(), Fail> {
    let from_cmd = gcmd.is_some();
    let restart = match restart {
        Some(r) => r,
        None => int_param(gcmd.unwrap(), "RESTART", 1)? != 0,
    };
    let names = match write_enabled(h, enable, disable) {
        Ok(n) => n,
        Err(e) => {
            let msg = format!("Can't write {}: {e}", pl(h).plugins_file);
            return Err(if from_cmd { Fail::Cmd(cerr(msg)) } else { Fail::Exc(msg) });
        }
    };
    let changed = write_moonraker_rt(h, &names);
    let touches = enable.iter().chain(disable).any(|n| kp::touches_moonraker(pl(h).found.get(n)));
    if changed || touches {
        restart_moonraker(h);
    }
    if restart {
        h.respond_info("Restarting Klipper", true);
        if from_cmd {
            h.run_script_from_command("RESTART")?;
        } else {
            h.run_script("RESTART")?;
        }
    } else {
        h.respond_info("Takes effect at the next RESTART", true);
    }
    Ok(())
}

// AD5XPlugins._restart_moonraker: the root update agent restarts it
#[optimize(size)]
fn restart_moonraker(h: &mut Host) {
    let f = pl(h).restart_file.clone();
    let msg = match std::fs::write(&f, "plugins\n") {
        Ok(()) => "Moonraker restarts for the plugin's Moonraker part",
        Err(e) => {
            log::info(&format!("ad5x_plugins: {f}: {}", os_error(&e, &f)));
            "The Moonraker part changes when Moonraker restarts (reboot)"
        }
    };
    h.respond_info(msg, true);
}

// AD5XPlugins._catalog_entry
#[optimize(size)]
fn catalog_entry(h: &mut Host, gcmd: &GCodeCommand) -> Result<(String, CatalogEntry), kiln_motion::CommandError> {
    let name = name_param(gcmd)?;
    let p = pl(h);
    read_catalog(p);
    // (Kiln 602b2fc6) an entry made for other printers only
    if !p.catalog.contains(&name)
        && let Some(hidden) = p.catalog_all.get(&name)
    {
        return Err(cerr(format!("Plugin {name} is made for {}; the AD5X doesn't offer it", kp::made_for(hidden.devices.as_deref()))));
    }
    match p.catalog.get(&name) {
        Some(e) => Ok((name, e.clone())),
        None => {
            let mut names: Vec<&String> = p.catalog.keys().collect();
            kiln_py::sort(&mut names);
            let offered = names.iter().map(|s| s.as_str()).collect::<Vec<_>>().join(", ");
            Err(cerr(format!("'{name}' is not in the plugin catalog. Offered: {}", if offered.is_empty() { "none" } else { &offered })))
        }
    }
}

// AD5XPlugins._start_job
#[optimize(size)]
fn start_job(h: &mut Host, name: &str, action: &str, a: Vec<String>, done: Done) -> CResult {
    let p = pl(h);
    if p.job.state == "running" {
        return Err(cerr(format!("Busy: {} {}", p.job.action, p.job.name)));
    }
    if let Err(e) = spawn_job(h, name, action, a, done, &[], None) {
        return Err(cerr(format!("Can't run git: {e}")));
    }
    let m = pl(h).job.message.clone();
    h.respond_info(&m, true);
    Ok(())
}

// AD5XPlugins._spawn: argv in the background as the job; Err the
// OSError's str() (the job left as it was)
#[optimize(size)]
fn spawn_job(h: &mut Host, name: &str, action: &str, a: Vec<String>, done: Done, extra_env: &[(String, String)], message: Option<String>) -> Result<(), String> {
    let env = git_env(&[("GIT_TERMINAL_PROMPT", "0")], extra_env);
    // a session of its own: a timeout kills git and what it started
    let spec = Spec { argv: a.clone(), env: Some(env), stdout: Out::Pipe, stderr: Out::Stdout, new_session: true };
    let child = spawn::spawn(&spec).map_err(|e| spawn::py_error(&e, &a[0]))?;
    let now = h.monotonic();
    let p = pl(h);
    p.proc = Some(child);
    p.job = Job::new(name, action, "running", &message.unwrap_or_else(|| format!("{action} {name}...")));
    p.job_id += 1;
    p.job_done = Some(done);
    p.job_end = now + GIT_TIMEOUT;
    h.reactor.register_timer("_poll_job", Rc::new(poll_job), now + 0.5);
    Ok(())
}

// AD5XPlugins._poll_job
#[optimize(size)]
fn poll_job(h: &mut Host, eventtime: f64) -> f64 {
    let p = pl(h);
    let Some(proc) = p.proc.as_mut() else { return kiln_reactor::NEVER };
    let (rc, out) = match proc.poll() {
        Some(rc) => (rc, git_output(&String::from_utf8_lossy(&proc.read_output()))),
        None => {
            if eventtime < p.job_end {
                return eventtime + 0.5;
            }
            if proc.killpg(libc::SIGKILL).is_err() {
                let _ = proc.kill();
            }
            (proc.wait(), "timed out".to_string())
        }
    };
    p.proc = None;
    let (id, action, name) = (p.job_id, p.job.action.clone(), p.job.name.clone());
    let done = p.job_done.take().expect("the job's done");
    let (msg, state) = match run_done(h, done, rc, strip(&out)) {
        Ok(m) => (m, "done"),
        Err(e) => (e, "failed"),
    };
    h.respond_info(&format!("{action} {name}: {msg}"), true);
    // done may have started the next job: that one reports itself
    if pl(h).job_id == id {
        let p = pl(h);
        p.job.state = state.into();
        p.job.message = msg;
        save_job(h);
    }
    kiln_reactor::NEVER
}

// AD5XPlugins._save_job
#[optimize(size)]
fn save_job(h: &mut Host) {
    let p = pl(h);
    let text = pyval::json_dumps(&p.job.py()).unwrap_or_default();
    if let Err(e) = kp::write_if_changed(&p.job_file, &text) {
        log::info(&format!("ad5x_plugins: {}: {e}", p.job_file));
    }
}

/// done(rc, out) of a job's step
#[optimize(size)]
fn run_done(h: &mut Host, done: Done, rc: i32, out: &str) -> Result<String, String> {
    match done {
        Done::Clone(c) => install_done(h, c, rc, out),
        Done::InstallSubmodules(c) => {
            if rc != 0 {
                rmtree_quiet(&c.tmp);
                return Err(format!("git submodule update failed: {}", tail(out, 300)));
            }
            installed(h, &c)
        }
        Done::PinFetched { d, commit, then, cleanup } => {
            let fail = |msg: String| {
                if let Some(c) = &cleanup {
                    rmtree_quiet(c);
                }
                Err(msg)
            };
            if rc != 0 {
                return fail(format!("the catalog's commit {} isn't on the plugin's repository: {}", head(&commit, 7), tail(out, 300)));
            }
            let (rc, out) = git(&["git", "-C", &d, "checkout", "-q", "--detach", &commit]);
            if rc != Some(0) {
                return fail(format!("can't check out the catalog's commit {}: {}", head(&commit, 7), tail(&out, 300)));
            }
            run_then(h, then)
        }
        Done::Pull(u) => update_done(h, u, rc, out),
        Done::Fetch(u, commit) => {
            if rc != 0 {
                return Err(format!("git fetch failed: {}", tail(out, 300)));
            }
            let (d, name) = (u.d.clone(), u.name.clone());
            pin(h, &d, &commit, Then::Updated(u), &name, "update", None)
        }
        Done::UpdateSubmodules(u) => {
            if rc != 0 {
                return Err(format!("git submodule update failed: {}{}", tail(out, 300), back(h, &u)));
            }
            updated(h, &u)
        }
        Done::Catalog => catalog_done(h, rc, out),
    }
}

#[optimize(size)]
fn run_then(h: &mut Host, then: Then) -> Result<String, String> {
    match then {
        Then::Cloned(c) => cloned(h, c),
        Then::Updated(u) => {
            // UPDATE_PLUGIN's pinned()
            if u.pin_now {
                git(&["git", "-C", &u.d, "config", kp::PIN_GIT_KEY, "true"]);
            }
            update_done(h, u, 0, "")
        }
    }
}

// ---- root requests ----

// AD5XPlugins._root_request: root/<action>.sh run by root, in the
// background; done(answer) when root answers
#[optimize(size)]
fn root_request(h: &mut Host, name: &str, action: &str, done: RootDone) -> CResult {
    let p = pl(h);
    if p.job.state == "running" {
        return Err(cerr(format!("Busy: {} {}", p.job.action, p.job.name)));
    }
    // Another printer may have no root update agent yet (Kiln 2ed98414):
    // refused at once; the AD5X is unchanged
    if !p.device.ad5x && !std::path::Path::new(&p.agent_dir).is_dir() {
        return Err(cerr(format!(
            "Plugin {name}: its root/{action}.sh can't run on this printer: Kiln OS has no root update agent here yet ({} missing)",
            p.agent_dir
        )));
    }
    let tar = pyos::join(&p.agent_dir, &format!("plugin-{name}.tar"));
    let request = pyos::join(&p.agent_dir, "plugin-request");
    let (mut data, mut sha) = (Vec::new(), String::new());
    if action != "uninstall" {
        let r = match p.found.get(name) {
            None => Err(repr_str(name)),
            Some(i) => pack_root(&pyos::join(&i.dir, "root")),
        };
        match r {
            Ok((d, s)) => (data, sha) = (d, s),
            Err(e) => return Err(cerr(format!("Plugin {name}: its root/ folder can't be packed: {e}"))),
        }
    }
    // plugin API 1.22: for a plugin that runs on this printer by its
    // owner's confirmation, the key of the confirmed copy (root marks its
    // copy with it; lib/plugin-root.sh)
    let key = match p.found.get(name) {
        Some(i) if !i.confirm.is_empty() && action != "uninstall" && !i.confirm_key.is_empty() => format!("{}\n", i.confirm_key),
        _ => String::new(),
    };
    // an answer to an older request (Klipper restarted meanwhile)
    unlink_quiet(&pyos::join(&p.agent_dir, "plugin-status"));
    let w = (|| {
        if action != "uninstall" {
            write_new(&tar, &data)?;
        }
        write_new(&request, format!("{action}\n{name}\n{sha}\n{key}").as_bytes())
    })();
    if let Err(e) = w {
        unlink_quiet(&tar);
        return Err(cerr(format!("Can't ask root to run {name}'s root/{action}.sh: {e}")));
    }
    let now = h.monotonic();
    let p = pl(h);
    p.job = Job::new(name, &format!("root {action}"), "running", &format!("running root/{action}.sh as root..."));
    p.job_id += 1;
    p.root_done = Some(done);
    p.root_end = now + ROOT_WAIT;
    let msg = format!("Plugin {name}: {}", p.job.message);
    h.reactor.register_timer("_poll_root", Rc::new(poll_root), now + 1.);
    h.respond_info(&msg, true);
    Ok(())
}

// AD5XPlugins._poll_root
#[optimize(size)]
fn poll_root(h: &mut Host, eventtime: f64) -> f64 {
    let p = pl(h);
    let status = pyos::join(&p.agent_dir, "plugin-status");
    let answer = match kp::read_regular(&status, 512) {
        Ok(t) => Some(kp::splitlines(strip(&t)).into_iter().next().unwrap_or_else(|| "failed: empty answer".into())),
        Err(kp::ReadErr::NotFound(_)) => None,
        Err(kp::ReadErr::Other(e)) => Some(format!("failed: root's answer can't be read ({e})")),
    };
    let answer = match answer {
        Some(a) => a,
        None if eventtime < p.root_end => return eventtime + 1.,
        None => format!("failed: no answer from root in {} s (is S68ad5x-update-agent running?)", ROOT_WAIT as i64),
    };
    // Klipper's own files: gone when root took them
    let name = p.job.name.clone();
    for f in ["plugin-status".to_string(), "plugin-request".to_string(), format!("plugin-{name}.tar")] {
        unlink_quiet(&pyos::join(&p.agent_dir, &f));
    }
    let Some(done) = p.root_done.take() else { return kiln_reactor::NEVER };
    if let Err(e) = run_root_done(h, done, &answer) {
        end_job(h, "failed", &e);
    }
    kiln_reactor::NEVER
}

/// done(answer) of a root request
#[optimize(size)]
fn run_root_done(h: &mut Host, done: RootDone, answer: &str) -> Result<(), String> {
    let ok = answer == "ok";
    match done {
        RootDone::Update => {
            if ok {
                end_job(h, "done", "root/update.sh ok");
            } else {
                end_job(h, "failed", &format!("root/update.sh {answer}"));
            }
            Ok(())
        }
        RootDone::Install { name, version, source, restart, confirm_key, saved_sections } => {
            if !ok {
                return Err(format!("root/install.sh {answer}; the plugin stays off"));
            }
            if let Some(k) = &confirm_key {
                save_confirm(h, &name, Some(k))?;
                rescan(h);
            }
            end_job(h, "done", &format!("root/install.sh ok; {name} {version} enabled ({source})"));
            // plugin API 1.23: its calibration moved aside back
            let back = put_back(h, &name, &saved_sections);
            if !back.is_empty() {
                h.respond_info(&back, true);
            }
            apply(h, None, &[name], &[], Some(restart)).map_err(Fail::text)
        }
        RootDone::Confirm { name, action, key, restart } => {
            if !ok {
                return Err(format!("root/{action}.sh {answer}; not confirmed"));
            }
            save_confirm(h, &name, Some(&key))?;
            // scanned again: the confirmed plugin runs (plan)
            rescan(h);
            end_job(h, "done", &format!("root/{action}.sh ok; {name} confirmed for this printer"));
            apply(h, None, &[], &[], Some(restart)).map_err(Fail::text)
        }
        RootDone::UpdateOff { name, d, msg } => {
            update_off(h, &name)?;
            end_job(h, if ok { "done" } else { "failed" }, &format!("root/uninstall.sh {answer}; {msg}"));
            update(h, false, &name, &d, true, true).map_err(Fail::text)
        }
        RootDone::Disable { name, restart } => {
            let mut msg = if ok { "disabled".to_string() } else { format!("disabled; root/uninstall.sh {answer}") };
            if std::path::Path::new(&root_copy(h, &name)).is_dir() {
                msg += &format!(". Root's copy of its root/ is still there: DISABLE_PLUGIN NAME={name} runs uninstall.sh again");
            }
            end_job(h, if ok { "done" } else { "failed" }, &msg);
            apply(h, None, &[], &[name], Some(restart)).map_err(Fail::text)
        }
        RootDone::Uninstall => {
            end_job(h, if ok { "done" } else { "failed" }, &format!("root/uninstall.sh {answer}"));
            Ok(())
        }
        RootDone::Remove { name, info, on } => {
            let mut msg = if ok { "removed".to_string() } else { format!("removed; root/uninstall.sh {answer}") };
            if std::path::Path::new(&root_copy(h, &name)).is_dir() {
                msg += &format!(". Root's copy of its root/ is still there: DISABLE_PLUGIN NAME={name} runs uninstall.sh again");
            }
            remove_now(h, false, &name, info.as_ref(), on, &msg, if ok { "done" } else { "failed" }).map_err(Fail::text)
        }
    }
}

// AD5XPlugins._root_copy
#[optimize(size)]
fn root_copy(h: &mut Host, name: &str) -> String {
    pyos::join(&pl(h).roots_dir, name)
}

// AD5XPlugins._end_job: done or failed, saved, in the console
#[optimize(size)]
fn end_job(h: &mut Host, state: &str, msg: &str) {
    let p = pl(h);
    p.job.state = state.into();
    p.job.message = msg.into();
    save_job(h);
    let p = pl(h);
    let line = format!("{} {}: {msg}", p.job.action, p.job.name);
    h.respond_info(&line, true);
}

// AD5XPlugins._root_gate: root scripts only with ROOT=1
/// AD5XPlugins._host_warning (stage 8 H1): ENABLE_PLUGIN on kiln-host of
/// a plugin that can't run there takes Klipper's next start to Python
/// klippy; said, with the record's native ports, then (Kiln v1.2.0-rc5)
/// its plugin.cfg's sections with the record's --unported table
#[optimize(size)]
fn host_warning(h: &mut Host, name: &str, info: &Info) {
    let p = pl(h);
    if p.host != "kiln-host" {
        return;
    }
    let Some(rec) = &p.host_record else { return };
    let ports = kp::record_ports(rec.get("native_ports"));
    let mut why = kp::kiln_host_problem(name, info, &ports).unwrap_or_default();
    if why.is_empty()
        && let Some(table) = kp::record_unported(rec.get("unported"))
    {
        let config_dir = pyos::dirname(&pyos::abspath(&p.plugins_file));
        let files = kp::cfg_files(&info.dir, &info.parts_on);
        let sections = kp::read_config_sections(&files[0], &files[1..]);
        let problems = kp::section_problems(&sections, &table, &[(name.to_string(), info.dir.clone())], &config_dir);
        let problems: Vec<_> = problems.into_iter().map(|(_, w)| (None, w)).collect();
        why = kp::problem_text(&problems, 3);
    }
    if !why.is_empty() {
        h.respond_info(&format!("Plugin {name} can't run on kiln-host ({why}): Klipper's next start runs Python klippy"), true);
    }
}

#[optimize(size)]
fn root_gate(gcmd: &GCodeCommand, name: &str, info: &Info) -> CResult {
    if info.root && int_param(gcmd, "ROOT", 0)? == 0 {
        return Err(cerr(format!(
            "Plugin {name} runs code as root (its root/ scripts run as root when it is enabled, updated and disabled). Read them first ({}/root); to go ahead: ENABLE_PLUGIN NAME={name} ROOT=1",
            info.dir
        )));
    }
    Ok(())
}

// AD5XPlugins._root_changed: root/ differs from root's copy (.sha256)
#[optimize(size)]
fn root_changed(h: &mut Host, name: &str, info: &Info) -> Result<bool, String> {
    let sha = pack_root(&pyos::join(&info.dir, "root"))?.1;
    let copy = pyos::join(&root_copy(h, name), ".sha256");
    let have = kp::read_regular(&copy, 128).map(|t| strip(&t).to_string()).unwrap_or_default();
    Ok(have != sha)
}

// AD5XPlugins._check_root_updates (klippy:ready)
#[optimize(size)]
fn check_root_updates(h: &mut Host) {
    pl(h).root_updates.clear();
    let active = pl(h).active.clone();
    for name in active {
        let Some(info) = pl(h).found.get(&name).cloned() else { continue };
        if !info.root {
            continue;
        }
        if !info.root_installed {
            warn(
                h,
                &format!("Plugin {name} has root scripts that were never installed: DISABLE_PLUGIN NAME={name}, then ENABLE_PLUGIN NAME={name} ROOT=1"),
            );
            continue;
        }
        let changed = match root_changed(h, &name, &info) {
            Ok(c) => c,
            Err(e) => {
                warn(h, &format!("Plugin {name}: its root/ folder can't be packed, no update.sh: {e}"));
                continue;
            }
        };
        if !changed {
            continue;
        }
        if info.source == "shipped" || root_from_git(&info.dir) {
            pl(h).root_updates.push(name);
        } else {
            warn(
                h,
                &format!(
                    "Plugin {name}: its root/ changed outside git (uploaded or copied in), so update.sh doesn't run by itself. Read {}/root, then: ENABLE_PLUGIN NAME={name} ROOT=1",
                    info.dir
                ),
            );
        }
    }
    if !pl(h).root_updates.is_empty() {
        let now = h.monotonic();
        h.reactor.register_timer("_next_root_update", Rc::new(next_root_update), now + 1.);
    }
}

// AD5XPlugins._next_root_update
#[optimize(size)]
fn next_root_update(h: &mut Host, eventtime: f64) -> f64 {
    let p = pl(h);
    if p.job.state == "running" {
        return eventtime + 2.;
    }
    if p.root_updates.is_empty() {
        return kiln_reactor::NEVER;
    }
    let name = p.root_updates.remove(0);
    if let Err(e) = root_request(h, &name, "update", RootDone::Update) {
        let e = e.0.trim_start_matches(crate::gcode::INTERNAL).to_string();
        warn(h, &format!("Plugin {name}: update.sh not run: {e}"));
    }
    if !pl(h).root_updates.is_empty() {
        return eventtime + 2.;
    }
    kiln_reactor::NEVER
}

// AD5XPlugins._restart_after: what a changed enabled plugin needs
#[optimize(size)]
fn restart_after(h: &mut Host, info: Option<Info>, msg: &str) -> Result<String, String> {
    let msg = format!("{msg}; restarting Klipper");
    let p = pl(h);
    p.job.state = "done".into();
    p.job.message = msg.clone();
    save_job(h);
    let active = write_active(h);
    sync_ifs_mcu(h, &active);
    if kp::touches_moonraker(info.as_ref()) {
        restart_moonraker(h);
    }
    h.run_script("RESTART").map_err(|e| Fail::Cmd(e).text())?;
    Ok(msg)
}

// AD5XPlugins._pin: check out the catalog's commit in d, fetching it
// first when the clone or fetch didn't bring it
#[optimize(size)]
fn pin(h: &mut Host, d: &str, commit: &str, then: Then, name: &str, action: &str, cleanup: Option<String>) -> Result<String, String> {
    let fail = |msg: String| {
        if let Some(c) = &cleanup {
            rmtree_quiet(c);
        }
        Err(msg)
    };
    let (rc, out) = git(&["git", "-C", d, "checkout", "-q", "--detach", commit]);
    if rc == Some(0) {
        return run_then(h, then);
    }
    let (rc2, _) = git(&["git", "-C", d, "cat-file", "-e", &format!("{commit}^{{commit}}")]);
    if rc2 == Some(0) {
        return fail(format!("can't check out the catalog's commit {}: {}", head(commit, 7), tail(&out, 300)));
    }
    let short = head(commit, 7).to_string();
    let done = Done::PinFetched { d: d.into(), commit: commit.into(), then, cleanup: cleanup.clone() };
    if let Err(e) = spawn_job(h, name, action, argv(&["git", "-C", d, "fetch", "-q", "origin", commit]), done, &[], Some(format!("{action} {name}: fetching {short}..."))) {
        return fail(format!("Can't run git: {e}"));
    }
    Ok(format!("fetching the catalog's commit {short}"))
}

// ---- INSTALL_PLUGIN ----

// AD5XPlugins.cmd_INSTALL_PLUGIN
#[optimize(size)]
fn cmd_install(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    check_idle_job(h, "installed")?;
    let (name, entry) = catalog_entry(h, gcmd)?;
    let enable = int_param(gcmd, "ENABLE", 0)? != 0;
    let root = int_param(gcmd, "ROOT", 0)? != 0;
    let p = pl(h);
    let dest = pyos::join(&p.user_dir, &name);
    if exists(&dest) {
        return Err(cerr(format!("Plugin {name} is installed already (UPDATE_PLUGIN / REMOVE_PLUGIN)")));
    }
    if !kp::api_compatible(&entry.requires_os) {
        return Err(cerr(format!("Plugin {name} needs plugin API {}; this system has {}", entry.requires_os, kp::plugin_api_version())));
    }
    let force = int_param(gcmd, "FORCE", 0)? != 0;
    // plugin API 1.22: the catalog's plugins that don't fit this printer
    // aren't installed from it (never on the AD5X)
    let p = pl(h);
    p.device = read_device(p);
    if !p.device.ad5x {
        let srt = kp::sort_plugin(entry.devices.as_deref(), entry.hardware.as_ref(), &p.device);
        if srt.group == "addable" {
            return Err(cerr(format!("Plugin {name} needs {}; this printer has none", srt.missing.join(", "))));
        }
        if srt.group == "other" {
            return Err(cerr(if srt.reason == "device" {
                format!("Plugin {name} is made for {}", kp::made_for(entry.devices.as_deref()))
            } else {
                format!("Plugin {name} is not for this printer's hardware ({})", srt.missing.join(", "))
            }));
        }
    }
    if enable {
        check_idle(h)?;
    }
    let p = pl(h);
    let tmp = pyos::join(&p.staging_dir, &name);
    rmtree_quiet(&tmp);
    // left by an install before STAGING_DIR (cut by a power loss)
    rmtree_quiet(&pyos::join(&p.user_dir, &format!(".install-{name}")));
    for d in [p.user_dir.clone(), p.staging_dir.clone()] {
        // os.makedirs(d, exist_ok=True)
        if let Err(e) = std::fs::create_dir_all(&d) {
            return Err(cerr(format!("Can't create {d}: {}", makedirs_error(&d, &e))));
        }
    }
    let url = entry.url.clone();
    let c = Rc::new(Install { name: name.clone(), entry, enable, root, force, tmp: tmp.clone(), dest });
    start_job(h, &name, "install", argv(&["git", "clone", "-q", &url, &tmp]), Done::Clone(c))
}

/// str() of os.makedirs' OSError: the path of the call that failed
#[optimize(size)]
fn makedirs_error(d: &str, e: &io::Error) -> String {
    // the first missing parent whose mkdir failed, as os.makedirs makes
    // them one by one
    let mut p = std::path::Path::new(d);
    let mut failed = d.to_string();
    while let Some(parent) = p.parent() {
        if parent.as_os_str().is_empty() || parent.exists() {
            break;
        }
        failed = parent.to_string_lossy().into_owned();
        p = parent;
    }
    os_error(e, &failed)
}

// INSTALL_PLUGIN's done(rc, out): the clone
#[optimize(size)]
fn install_done(h: &mut Host, c: Rc<Install>, rc: i32, out: &str) -> Result<String, String> {
    if rc != 0 {
        rmtree_quiet(&c.tmp);
        return Err(format!("git clone failed: {}", tail(out, 300)));
    }
    if c.entry.commit.is_empty() {
        return cloned(h, c);
    }
    let (tmp, commit, name) = (c.tmp.clone(), c.entry.commit.clone(), c.name.clone());
    pin(h, &tmp, &commit, Then::Cloned(c), &name, "install", Some(tmp.clone()))
}

// INSTALL_PLUGIN's cloned()
#[optimize(size)]
fn cloned(h: &mut Host, c: Rc<Install>) -> Result<String, String> {
    if !c.entry.commit.is_empty() {
        // marks a pinned install
        git(&["git", "-C", &c.tmp, "config", kp::PIN_GIT_KEY, "true"]);
    }
    let meta = kp::read_metadata(&c.tmp, &c.name);
    if let Some(e) = meta.error {
        rmtree_quiet(&c.tmp);
        return Err(format!("not a valid plugin: {e}"));
    }
    if !has_submodules(&c.tmp) {
        return installed(h, &c);
    }
    let errors = submodule_errors(&c.tmp, Some(&c.entry.url));
    if !errors.is_empty() {
        rmtree_quiet(&c.tmp);
        return Err(format!("submodules refused: {}", errors.join("; ")));
    }
    let (a, name) = (submodule_update_argv(&c.tmp), c.name.clone());
    let msg = format!("install {name}: submodules...");
    if let Err(e) = spawn_job(h, &name, "install", a, Done::InstallSubmodules(c.clone()), &submodule_env(None), Some(msg)) {
        rmtree_quiet(&c.tmp);
        return Err(format!("Can't run git: {e}"));
    }
    Ok("cloned, fetching its submodules".into())
}

// INSTALL_PLUGIN's installed()
#[optimize(size)]
fn installed(h: &mut Host, c: &Install) -> Result<String, String> {
    if let Err(e) = std::fs::rename(&c.tmp, &c.dest) {
        // staging_dir on another file system: copied, then removed
        if e.raw_os_error() != Some(libc::EXDEV) {
            rmtree_quiet(&c.tmp);
            return Err(os_error2(&e, &c.tmp, &c.dest));
        }
        move_tree(&c.tmp, &c.dest)?;
    }
    rescan(h);
    let name = &c.name;
    let has_root = pl(h).found.get(name).is_some_and(|i| i.root);
    if c.enable && (c.root || !has_root) {
        // saved first: enabling restarts Klipper
        let p = pl(h);
        p.job.state = "done".into();
        p.job.message = "installed and enabled".into();
        save_job(h);
        h.run_script(&format!("ENABLE_PLUGIN NAME={name}{}{}", if c.root { " ROOT=1" } else { "" }, if c.force { " FORCE=1" } else { "" }))
            .map_err(|e| Fail::Cmd(e).text())?;
        return Ok(if has_root { "installed, enabling".into() } else { "installed and enabled".into() });
    }
    if has_root {
        return Ok(format!(
            "installed, not enabled: it runs code as root (its root/ scripts). Read them, then ENABLE_PLUGIN NAME={name} ROOT=1"
        ));
    }
    Ok(format!("installed (ENABLE_PLUGIN NAME={name})"))
}

// ---- UPDATE_PLUGIN ----

// AD5XPlugins.cmd_UPDATE_PLUGIN
#[optimize(size)]
fn cmd_update(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    check_idle_job(h, "updated")?;
    let name = name_param(gcmd)?;
    let p = pl(h);
    let d = pyos::join(&p.user_dir, &name);
    if !std::path::Path::new(&pyos::join(&d, ".git")).is_dir() {
        return Err(cerr(format!("Plugin {name} isn't a git install in {}", p.user_dir)));
    }
    let on = read_enabled(&p.plugins_file).0.contains(&name);
    if on {
        check_idle(h)?;
    }
    // plugin API 1.22: a plugin that runs on this printer by its owner's
    // confirmation is switched off first (its root/uninstall.sh runs), so
    // the owner is asked again for the new copy
    rescan(h);
    let confirmed = pl(h).found.get(&name).is_some_and(|i| !i.confirm.is_empty() && i.confirmed);
    if on && confirmed {
        let msg = format!("Plugin {name} runs here by your confirmation: switched off for the update; ENABLE_PLUGIN NAME={name} FORCE=1 after it confirms the new copy");
        if std::path::Path::new(&root_copy(h, &name)).is_dir() {
            return root_request(h, &name, "uninstall", RootDone::UpdateOff { name: name.clone(), d, msg });
        }
        if let Err(e) = update_off(h, &name) {
            return Err(cerr(format!("Can't switch plugin {name} off: {e}")));
        }
        h.respond_info(&msg, true);
        return update(h, true, &name, &d, true, true).map_err(Fail::cmd);
    }
    update(h, true, &name, &d, on, false).map_err(Fail::cmd)
}

// UPDATE_PLUGIN of a confirmed plugin: its confirmation dropped, off,
// the Moonraker list written (off() in cmd_UPDATE_PLUGIN); Err the
// OSError's str()
#[optimize(size)]
fn update_off(h: &mut Host, name: &str) -> Result<(), String> {
    save_confirm(h, name, None)?;
    write_enabled(h, &[], &[name.to_string()])?;
    let names = read_enabled(&pl(h).plugins_file).0;
    write_moonraker_rt(h, &names);
    Ok(())
}

// AD5XPlugins._update: UPDATE_PLUGIN's work; from_cmd false: from root's
// answer (a background step: errors are the job's, the first message in
// the console). on: Klipper restarts after a change; reask: also when
// nothing changed
#[optimize(size)]
fn update(h: &mut Host, from_cmd: bool, name: &str, d: &str, on: bool, reask: bool) -> Result<(), Fail> {
    let error = |msg: String| if from_cmd { Fail::Cmd(cerr(msg)) } else { Fail::Exc(msg) };
    let (name, d) = (name.to_string(), d.to_string());
    let p = pl(h);
    read_catalog(p);
    let entry = p.catalog.get(&name).cloned();
    // Kiln's own plugins (plugin API 1.17: pinned in the catalog too) get
    // pinned here when they come from the catalog's repository
    let pin_now = entry.as_ref().is_some_and(|e| !e.commit.is_empty() && !kp::is_pinned(&d) && !e.community);
    let mut commit = match &entry {
        Some(e) if kp::is_pinned(&d) || pin_now => e.commit.clone(),
        _ => String::new(),
    };
    if !commit.is_empty() {
        let e = entry.as_ref().unwrap();
        let (mut rc, mut origin) = git(&["git", "-C", &d, "config", "--get", "remote.origin.url"]);
        if rc == Some(0) && kp::same_address(&origin, &e.url) == Some(false) && e.old_urls.iter().any(|u| same_repo(&origin, u) == Some(true)) {
            // The repository moved or was renamed (the catalog names its
            // old URL): the install follows it and stays pinned. Moonraker
            // then sees the origin the plugin's own [update_manager]
            // names, as after a fresh install.
            let (rc2, out) = git(&["git", "-C", &d, "remote", "set-url", "origin", &e.url]);
            rc = rc2;
            if rc != Some(0) {
                return Err(error(format!("Plugin {name}: can't move its origin to {}: {}", e.url, tail(&out, 200))));
            }
            h.respond_info(&format!("Plugin {name} moved: {} -> {}", strip(&origin), e.url), true);
            origin = e.url.clone();
        }
        if rc != Some(0) || same_repo(&origin, &e.url) == Some(false) {
            commit.clear();
        }
    }
    let before = rev(&d, "--short");
    let before_full = rev(&d, "--verify");
    let subs_before = submodule_state(&d);
    let u = Rc::new(Update { name: name.clone(), d: d.clone(), on, before, before_full, subs_before, after: RefCell::new(None), pin_now, reask });
    let (a, done) = if !commit.is_empty() {
        (argv(&["git", "-C", &d, "fetch", "-q", "--no-recurse-submodules", "origin"]), Done::Fetch(u, commit))
    } else {
        // submodules only in the step after, with only https allowed
        (argv(&["git", "-C", &d, "pull", "-q", "--ff-only", "--no-recurse-submodules"]), Done::Pull(u))
    };
    // AD5XPlugins._job: _start_job, or from a background step the job
    // started here (an OSError is the step's), its first message shown
    if from_cmd {
        return start_job(h, &name, "update", a, done).map_err(Fail::Cmd);
    }
    spawn_job(h, &name, "update", a, done, &[], None).map_err(Fail::Exc)?;
    let m = pl(h).job.message.clone();
    h.respond_info(&m, true);
    Ok(())
}

// ---- UPDATE_PLUGIN_CATALOG ----

// AD5XPlugins.cmd_UPDATE_PLUGIN_CATALOG: the paired klippy's
// ad5x_plugins.py does the download, the signature check and the write
// (catalog-fetch, fetch_catalog); kiln-host only runs it as the job
#[optimize(size)]
fn cmd_catalog(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    check_idle_job(h, "checked for updates")?;
    let p = pl(h);
    let download = kp::resolve_download(&p.catalog_file, p.catalog_download.as_deref());
    if download.is_empty() {
        return Err(cerr("No catalog_download set: plugin list updates are off"));
    }
    let script = pyos::join(&p.klippy_dir, "extras/ad5x_plugins.py");
    let mut a = vec![PYTHON.to_string(), script, "catalog-fetch".into(), p.catalog_file.clone(), download, p.catalog_key_file.clone()];
    if let Some(url) = gcmd.params.get("URL") {
        // tests (file://); the address is checked like the default one
        a.push(url.clone());
    }
    start_job(h, "catalog", "check", a, Done::Catalog)
}

// UPDATE_PLUGIN_CATALOG's done(rc, out)
#[optimize(size)]
fn catalog_done(h: &mut Host, rc: i32, out: &str) -> Result<String, String> {
    let out = strip(out);
    if rc != 0 {
        let t = tail(out, 300);
        return Err(if t.is_empty() { "the plugin list check failed".into() } else { t.to_string() });
    }
    rescan(h);
    read_catalog(pl(h));
    Ok(out.to_string())
}

/// same_repo (kiln-config's, which the scan uses too)
pub use kp::same_repo;

// UPDATE_PLUGIN's back(): the previous version back after a failed
// submodule step ("" when nothing was pulled)
#[optimize(size)]
fn back(h: &mut Host, u: &Update) -> String {
    let after = u.after.borrow().clone();
    match after {
        Some(a) if a != u.before => go_back(h, &u.d, &u.before_full),
        _ => String::new(),
    }
}

// UPDATE_PLUGIN's done(rc, out): the pull
#[optimize(size)]
fn update_done(h: &mut Host, u: Rc<Update>, rc: i32, out: &str) -> Result<String, String> {
    if rc != 0 {
        return Err(format!("git pull failed: {}", tail(out, 300)));
    }
    let a = rev(&u.d, "--short");
    *u.after.borrow_mut() = Some(a.clone());
    if !has_submodules(&u.d) {
        return updated(h, &u);
    }
    let (rc, origin) = git(&["git", "-C", &u.d, "config", "--get", "remote.origin.url"]);
    let errors = submodule_errors(&u.d, if rc == Some(0) { Some(&origin) } else { None });
    if !errors.is_empty() {
        let j = errors.join("; ");
        return Err(format!("submodules refused: {j}{}", back(h, &u)));
    }
    let (rc, out) = run_git(submodule_git(&u.d, &["submodule", "--quiet", "sync", "--recursive"]), &submodule_env(None), GIT_LOCAL_TIMEOUT, None);
    if rc != Some(0) {
        let t = tail(&out, 300).to_string();
        return Err(format!("git submodule sync failed: {t}{}", back(h, &u)));
    }
    let (name, d) = (u.name.clone(), u.d.clone());
    let msg = format!("update {name}: submodules...");
    if let Err(e) = spawn_job(h, &name, "update", submodule_update_argv(&d), Done::UpdateSubmodules(u.clone()), &submodule_env(None), Some(msg)) {
        return Err(format!("Can't run git: {e}{}", back(h, &u)));
    }
    if a == u.before {
        return Ok(format!("up to date ({a}), checking its submodules"));
    }
    Ok(format!("pulled {} -> {a}, fetching its submodules", u.before))
}

// UPDATE_PLUGIN's updated()
#[optimize(size)]
fn updated(h: &mut Host, u: &Update) -> Result<String, String> {
    rescan(h);
    let subs_changed = submodule_state(&u.d) != u.subs_before;
    let after = u.after.borrow().clone().unwrap_or_default();
    if after == u.before && !subs_changed {
        if u.reask {
            let info = pl(h).found.get(&u.name).cloned();
            return restart_after(h, info, &format!("up to date ({after})"));
        }
        return Ok(format!("up to date ({after})"));
    }
    let msg = if after == u.before { format!("submodules updated ({after})") } else { format!("updated {} -> {after}", u.before) };
    if u.on {
        let info = pl(h).found.get(&u.name).cloned();
        return restart_after(h, info, &msg);
    }
    Ok(msg)
}

// AD5XPlugins._go_back: after a failed submodule step, the plugin back
// at its previous commit with its submodules (no network)
#[optimize(size)]
fn go_back(h: &mut Host, d: &str, commit: &str) -> String {
    if commit.is_empty() || commit == "?" {
        return "; the new version stays (its previous commit unknown)".into();
    }
    let (rc, out) = git(&["git", "-C", d, "reset", "-q", "--keep", commit]);
    if rc != Some(0) {
        return format!("; couldn't go back to the previous version ({}): {}", head(commit, 7), tail(&out, 200));
    }
    rescan(h);
    let local = submodule_env(Some("none"));
    let (rc1, out1) = run_git(submodule_git(d, &["submodule", "--quiet", "sync", "--recursive"]), &local, GIT_LOCAL_TIMEOUT, None);
    let (rc2, out2) = run_git(submodule_git(d, &["submodule", "--quiet", "update", "--no-fetch", "--recursive"]), &local, GIT_LOCAL_TIMEOUT, None);
    if rc1 != Some(0) || rc2 != Some(0) {
        let o = if out2.is_empty() { out1 } else { out2 };
        return format!("; the previous version ({}) is back, but its submodules may not be: {}", head(commit, 7), tail(&o, 200));
    }
    format!("; the previous version ({}) is back", head(commit, 7))
}

// ---- REMOVE_PLUGIN ----

// AD5XPlugins.cmd_REMOVE_PLUGIN
#[optimize(size)]
fn cmd_remove(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    rescan(h);
    let name = name_param(gcmd)?;
    let p = pl(h);
    let info = p.found.get(&name).cloned();
    let d = pyos::join(&p.user_dir, &name);
    if info.as_ref().is_none_or(|i| i.source != "user") || !std::path::Path::new(&d).is_dir() {
        return Err(cerr(format!("Plugin {name} isn't installed in {} (shipped plugins can only be disabled)", p.user_dir)));
    }
    if p.job.state == "running" && p.job.name == name {
        return Err(cerr(format!("Busy: {} {name}", p.job.action)));
    }
    let enabled = read_enabled(&p.plugins_file).0;
    let on = enabled.contains(&name);
    let users: Vec<&String> = enabled.iter().filter(|n| **n != name && p.found.get(n).is_some_and(|i| i.requires.contains(&name))).collect();
    if !users.is_empty() {
        return Err(cerr(format!("Plugin {name} is needed by {}: disable that first", users.iter().map(|s| s.as_str()).collect::<Vec<_>>().join(", "))));
    }
    let root = std::path::Path::new(&root_copy(h, &name)).is_dir();
    if on || root {
        check_idle(h)?;
    }
    if on {
        // plugin API 1.23: its calibration out of printer.cfg first (kept
        // aside: installed again and enabled, it comes back)
        let saved = info.as_ref().map(|i| i.saved_sections.clone()).unwrap_or_default();
        let moved = move_aside(h, &name, &saved, "removed")?;
        if !moved.is_empty() {
            h.respond_info(&moved, true);
        }
    }
    if root {
        // root/uninstall.sh first (root's copy), then the removal,
        // whatever it answered
        return root_request(h, &name, "uninstall", RootDone::Remove { name: name.clone(), info, on });
    }
    remove_now(h, true, &name, info.as_ref(), on, "removed", "done").map_err(Fail::cmd)
}

// AD5XPlugins._remove_now: off, deleted, Klipper restarted if it was on;
// from_cmd false: from root's answer
#[optimize(size)]
fn remove_now(h: &mut Host, from_cmd: bool, name: &str, info: Option<&Info>, on: bool, msg: &str, state: &str) -> Result<(), Fail> {
    let d = pyos::join(&pl(h).user_dir, name);
    let mut names = Vec::new();
    if on {
        names = match write_enabled(h, &[], &[name.to_string()]) {
            Ok(n) => n,
            Err(e) => {
                let err = format!("Plugin {name} not removed: can't write {}: {e}", pl(h).plugins_file);
                return Err(if from_cmd { Fail::Cmd(cerr(err)) } else { Fail::Exc(err) });
            }
        };
    }
    let (mut msg, mut state) = (msg.to_string(), state.to_string());
    if let Err(e) = rmtree(&d) {
        let rest = msg.strip_prefix("removed").unwrap_or("").to_string();
        msg = format!("{}not deleted: {d} can't be deleted ({e}); delete it as root: rm -rf {d}{rest}", if on { "switched off, " } else { "" });
        state = "failed".into();
        log::warning(&format!("ad5x_plugins: REMOVE_PLUGIN {name}: {e}"));
    } else if let Err(e) = save_confirm(h, name, None) {
        // plugin API 1.22: its confirmation goes with it
        log::info(&format!("ad5x_plugins: {}: {e}", pl(h).confirm_file));
    }
    rescan(h);
    let p = pl(h);
    p.job = Job::new(name, "remove", &state, &msg);
    p.job_id += 1;
    save_job(h);
    h.respond_info(&format!("Plugin {name} {msg}"), true);
    if on {
        if write_moonraker_rt(h, &names) || kp::touches_moonraker(info) {
            restart_moonraker(h);
        }
        h.respond_info("Restarting Klipper", true);
        if from_cmd {
            h.run_script_from_command("RESTART")?;
        } else {
            h.run_script("RESTART")?;
        }
    }
    Ok(())
}

// ---- ENABLE_PLUGIN, DISABLE_PLUGIN, LIST_PLUGINS ----

// AD5XPlugins.cmd_ENABLE_PLUGIN
#[optimize(size)]
fn cmd_enable(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    rescan(h);
    let name = name_param(gcmd)?;
    let p = pl(h);
    let Some(info) = p.found.get(&name).cloned() else {
        let mut names: Vec<&String> = p.found.keys().collect();
        kiln_py::sort(&mut names);
        let avail = names.iter().map(|s| s.as_str()).collect::<Vec<_>>().join(", ");
        return Err(cerr(format!("Unknown plugin '{name}'. Available: {}", if avail.is_empty() { "none" } else { &avail })));
    };
    let enabled = read_enabled(&p.plugins_file).0;
    if enabled.contains(&name) {
        if !info.confirm.is_empty() && !info.confirmed && info.error.is_none() && info.compatible {
            // plugin API 1.22: on, but skipped on this printer until its
            // owner confirms it (FORCE=1)
            device_gate(h, gcmd, &name, &info)?;
            check_idle(h)?;
            return confirm_enabled(h, gcmd, &name, &info);
        }
        // root/ changed in a way that doesn't run by itself: ROOT=1 runs
        // update.sh now (_root_changed's errors are not caught: klippy's
        // internal error)
        if info.root && info.root_installed && root_changed(h, &name, &info).map_err(internal)? {
            check_idle(h)?;
            root_gate(gcmd, &name, &info)?;
            return root_request(h, &name, "update", RootDone::Update);
        }
        h.respond_info(&format!("Plugin {name} is already enabled"), true);
        return Ok(());
    }
    if let Some(e) = &info.error {
        return Err(cerr(format!("Plugin {name}: {e}")));
    }
    if !info.compatible {
        return Err(cerr(format!("Plugin {name} needs plugin API {}; this system has {}", info.requires_os, kp::plugin_api_version())));
    }
    // plugin API 1.22: its hardware, its printers (never on the AD5X)
    let confirm = device_gate(h, gcmd, &name, &info)?;
    let missing: Vec<&String> = info.requires.iter().filter(|r| !enabled.contains(r)).collect();
    if !missing.is_empty() {
        return Err(cerr(format!("Plugin {name} needs {}: enable it first", join(&missing))));
    }
    let p = pl(h);
    let clash: Vec<&String> =
        enabled.iter().filter(|c| info.conflicts.contains(c) || p.found.get(c).is_some_and(|i| i.conflicts.contains(&name))).collect();
    if !clash.is_empty() {
        return Err(cerr(format!("Plugin {name} can't be on together with {}: disable it first", join(&clash))));
    }
    if info.owns_ifs {
        let owners = kp::ifs_owners(&enabled, &p.found);
        if let Some(o) = owners.first() {
            return Err(cerr(format!("Plugin {name} can't be on together with {o}: both drive the IFS and only one can; disable {o} first")));
        }
        if !exists(&p.ifs_flag) {
            return Err(cerr(format!(
                "Plugin {name} drives the IFS, which needs the IFS on Klipper firmware (/data/ad5x/ifs-klipper.enable, then reboot)"
            )));
        }
    }
    if info.provides.iter().any(|r| r == "probe") {
        // plugin API 1.23: one probe, in the printer's probe slot
        if p.device.probe_config.is_empty() {
            return Err(cerr(format!("Plugin {name} {}", kp::NO_PROBE_SLOT)));
        }
        if let Some(o) = kp::probe_providers(&enabled, &p.found).first() {
            return Err(cerr(format!("Plugin {name} can't be on together with {o}: both provide the printer's probe and only one can; disable {o} first")));
        }
    }
    check_idle(h)?;
    put_back_check(h, &name, &info)?;
    root_gate(gcmd, &name, &info)?;
    host_warning(h, &name, &info);
    if info.root {
        // root/install.sh first; plugins.cfg only after it said ok
        let restart = int_param(gcmd, "RESTART", 1)? != 0;
        let confirm_key = confirm.then(|| info.confirm_key.clone());
        let done = RootDone::Install {
            name: name.clone(),
            version: info.version.clone(),
            source: info.source.clone(),
            restart,
            confirm_key,
            saved_sections: info.saved_sections.clone(),
        };
        return root_request(h, &name, "install", done);
    }
    if confirm {
        if let Err(e) = save_confirm(h, &name, Some(&info.confirm_key)) {
            return Err(cerr(format!("Can't save the confirmation in {}: {e}", pl(h).confirm_file)));
        }
        // scanned again: plugins-active.cfg has it from now on
        rescan(h);
    }
    h.respond_info(&format!("Plugin {name} {} enabled ({}){}", info.version, info.source, if confirm { ", confirmed for this printer" } else { "" }), true);
    // plugin API 1.23: its calibration moved aside back in printer.cfg
    let back = put_back(h, &name, &info.saved_sections);
    if !back.is_empty() {
        h.respond_info(&back, true);
    }
    apply(h, Some(gcmd), &[name], &[], None).map_err(Fail::cmd)
}

// ---- plugin API 1.23: a probe plugin's calibration in printer.cfg
// (Kiln be793847) ----

// AD5XPlugins._saved_path
#[optimize(size)]
fn saved_path(p: &Plugins, name: &str) -> String {
    pyos::join(&p.saved_dir, &format!("{name}.cfg"))
}

// AD5XPlugins._config_file: printer.cfg as Klipper started with it
#[optimize(size)]
fn config_file(h: &Host) -> Option<String> {
    h.printer.get_start_args().get("config_file").filter(|p| !p.is_empty()).cloned()
}

// AD5XPlugins._save_pending: configfile's save_config_pending
#[optimize(size)]
fn save_pending(h: &Host) -> bool {
    h.printer.configfile().borrow().autosave.save_config_pending
}

// AD5XPlugins._autosave_sync: Klipper's own copy of the SAVE_CONFIG block
// like printer.cfg now (a SAVE_CONFIG before the restart writes it as it is)
#[optimize(size)]
fn autosave_sync(h: &Host, drop: &[String], add: &[kp::Chunk]) {
    let cf = h.printer.configfile();
    let mut cf = cf.borrow_mut();
    let fc = &mut cf.autosave.fileconfig;
    for sec in fc.sections() {
        if drop.contains(&kp::section_key(&sec)) {
            fc.remove_section(&sec);
        }
    }
    if !add.is_empty() {
        let text: Vec<String> = add.iter().flat_map(|(_, c)| c.iter().map(|l| l.chars().skip(4).collect::<String>())).collect();
        if let Err(e) = fc.read_string(&(text.join("\n") + "\n"), "<string>") {
            log::error(&format!("ad5x_plugins: Klipper's SAVE_CONFIG copy: {}", e.0));
        }
    }
}

// AD5XPlugins._refuse_pending
#[optimize(size)]
fn refuse_pending(h: &Host, name: &str, what: &str) -> CResult {
    if save_pending(h) {
        return Err(cerr(format!(
            "Plugin {name} not {what}: printer.cfg's SAVE_CONFIG block changes for its calibration, and Klipper has SAVE_CONFIG changes not written yet. SAVE_CONFIG (or RESTART to drop them) first, then try again"
        )));
    }
    Ok(())
}

/// time.strftime(fmt) of the wall clock: "%Y%m%d_%H%M%S" (stamp) or
/// "%Y-%m-%d %H:%M"
#[optimize(size)]
fn strftime_now(stamp: bool) -> String {
    let tm = crate::live::log::localtime(crate::live::log::time_time() as i64);
    if stamp {
        format!("{:04}{:02}{:02}_{:02}{:02}{:02}", tm.year, tm.mon, tm.mday, tm.hour, tm.min, tm.sec)
    } else {
        format!("{:04}-{:02}-{:02} {:02}:{:02}", tm.year, tm.mon, tm.mday, tm.hour, tm.min)
    }
}

/// re.match(re.escape(base) + r"-\d{8}_\d{6}\.cfg$", f)
#[optimize(size)]
fn first_copy_name(base: &str, f: &str) -> bool {
    let Some(rest) = f.strip_prefix(base).and_then(|r| r.strip_prefix('-')) else { return false };
    // $: also before a final newline
    let rest = rest.strip_suffix('\n').unwrap_or(rest);
    let c: Vec<char> = rest.chars().collect();
    c.len() == 19
        && c[..8].iter().all(|&d| kiln_py::text::is_re_digit(d))
        && c[8] == '_'
        && c[9..15].iter().all(|&d| kiln_py::text::is_re_digit(d))
        && c[15..].iter().collect::<String>() == ".cfg"
}

/// "[a], [b]" of the sections' names as their first line has them
#[optimize(size)]
fn chunk_names(taken: &[kp::Chunk], sep: &str) -> String {
    taken
        .iter()
        .map(|(_, c)| {
            let rest: String = c[0].chars().skip(4).collect();
            let n = strip(&rest);
            let inner: String = n.chars().skip(1).take(n.chars().count().saturating_sub(2)).collect();
            format!("[{inner}]")
        })
        .collect::<Vec<_>>()
        .join(sep)
}

// AD5XPlugins._move_aside: before plugin name goes off, its saved_sections
// out of printer.cfg's SAVE_CONFIG block into SAVED_DIR_NAME/<name>.cfg;
// the console message ("" nothing moved); an error keeps it on
#[optimize(size)]
fn move_aside(h: &mut Host, name: &str, saved_sections: &[String], what: &str) -> Result<String, kiln_motion::CommandError> {
    let keys: Vec<String> = saved_sections.iter().map(|s| kp::section_key(s)).collect();
    let Some(path) = config_file(h).filter(|_| !keys.is_empty()) else { return Ok(String::new()) };
    let (text, new, taken, nxt) = match kp::read_printer_cfg(&path).and_then(|t| kp::take_sections(&t, &keys).map(|r| (t, r))) {
        Ok((t, (n, tk, nx))) => (t, n, tk, nx),
        Err(e) => return Err(cerr(format!("Plugin {name} not {what}: can't read the SAVE_CONFIG block of {path} ({e}) to move its calibration aside"))),
    };
    if taken.is_empty() {
        return Ok(String::new());
    }
    refuse_pending(h, name, what)?;
    let p = pl(h);
    let saved = saved_path(p, name);
    let saved_dir = p.saved_dir.clone();
    let res = (|| -> Result<(), String> {
        std::fs::create_dir_all(&saved_dir).map_err(|e| os_error(&e, &saved_dir))?;
        let base = pyos::splitext(&pyos::split(&path).1).0;
        let listing = std::fs::read_dir(&saved_dir).map_err(|e| os_error(&e, &saved_dir))?;
        let have = listing.filter_map(|e| e.ok()).any(|e| first_copy_name(&base, &e.file_name().to_string_lossy()));
        if !have {
            // printer.cfg as it was, the first time
            write_new(&pyos::join(&saved_dir, &format!("{base}-{}.cfg", strftime_now(true))), text.as_bytes())?;
        }
        write_new(&saved, kp::saved_text(name, &path, &taken, &nxt, &strftime_now(false)).as_bytes())?;
        write_new(&path, new.as_bytes())
    })();
    if let Err(e) = res {
        return Err(cerr(format!("Plugin {name} not {what}: can't move its calibration aside: {e}")));
    }
    autosave_sync(h, &keys, &[]);
    let names = chunk_names(&taken, ", ");
    log::info(&format!("ad5x_plugins: {name}: {names} moved from {path} to {saved}"));
    Ok(format!(
        "Plugin {name}: its calibration {names} moved out of {}'s SAVE_CONFIG block to {saved}; ENABLE_PLUGIN NAME={name} puts it back",
        pyos::split(&path).1
    ))
}

// AD5XPlugins._put_back_check: ENABLE_PLUGIN refused while Klipper has
// SAVE_CONFIG changes waiting and the calibration would go back
#[optimize(size)]
fn put_back_check(h: &mut Host, name: &str, info: &Info) -> CResult {
    if kp::isfile(&saved_path(pl(h), name)) && !info.saved_sections.is_empty() && config_file(h).is_some() {
        refuse_pending(h, name, "enabled")?;
    }
    Ok(())
}

// AD5XPlugins._put_back: after plugin name went on, its sections moved
// aside back into printer.cfg's SAVE_CONFIG block (printer.cfg's own win)
#[optimize(size)]
fn put_back(h: &mut Host, name: &str, saved_sections: &[String]) -> String {
    let saved = saved_path(pl(h), name);
    let keys: Vec<String> = saved_sections.iter().map(|s| kp::section_key(s)).collect();
    let Some(path) = config_file(h).filter(|_| !keys.is_empty() && kp::isfile(&saved)) else { return String::new() };
    let read = (|| -> Result<_, String> {
        let (every, nxt) = kp::read_saved(&kp::read_regular(&saved, kp::READ_LIMIT).map_err(|e| e.text().to_string())?)?;
        let text = kp::read_printer_cfg(&path)?;
        let there = kp::split_autosave(&text)?.1;
        Ok((every, nxt, text, there))
    })();
    let (every, nxt, text, there) = match read {
        Ok(r) => r,
        Err(e) => return format!("Plugin {name}: its calibration in {saved} didn't go back into {path}: {e}"),
    };
    let taken: Vec<kp::Chunk> = every.iter().filter(|c| keys.contains(&c.0)).cloned().collect();
    let have: Vec<String> = there.map(|b| b.1).unwrap_or_default().into_iter().map(|c| c.0).filter(|k| keys.contains(k)).collect();
    if !have.is_empty() {
        let list = have.iter().map(|k| repr_str(k)).collect::<Vec<_>>().join(", ");
        log::info(&format!("ad5x_plugins: {name}: {path} has [{list}], {saved} kept aside"));
        return format!(
            "Plugin {name}: {} has its calibration ([{}]), calibrated again since it was moved aside: that one is used; the old one stays in {saved}",
            pyos::split(&path).1,
            have.join("], [")
        );
    }
    if taken.is_empty() {
        return String::new();
    }
    if let Err(e) = kp::put_sections(&text, &taken, &nxt).and_then(|t| write_new(&path, t.as_bytes())) {
        return format!("Plugin {name}: its calibration in {saved} didn't go back into {path}: {e}");
    }
    if taken.len() == every.len() {
        unlink_quiet(&saved);
    }
    autosave_sync(h, &[], &taken);
    log::info(&format!("ad5x_plugins: {name}: {saved} back in {path}"));
    format!("Plugin {name}: its calibration {} is back in {}'s SAVE_CONFIG block", chunk_names(&taken, ", "), pyos::split(&path).1)
}

// ---- plugin API 1.22: which printers ----

// AD5XPlugins._save_confirm: the owner's confirmation of this copy of the
// plugin (key), or none (key None); Err the OSError's str()
#[optimize(size)]
fn save_confirm(h: &mut Host, name: &str, key: Option<&str>) -> Result<(), String> {
    let file = pl(h).confirm_file.clone();
    let mut data = kp::read_confirmed(&file);
    match key.filter(|k| !k.is_empty()) {
        Some(k) => match data.iter_mut().find(|(n, _)| n == name) {
            Some(e) => e.1 = k.to_string(),
            None => data.push((name.to_string(), k.to_string())),
        },
        None => {
            if !data.iter().any(|(n, _)| n == name) {
                return Ok(());
            }
            data.retain(|(n, _)| n != name);
        }
    }
    // json.dumps(data, indent=2, sort_keys=True) + "\n"
    kiln_py::sort(&mut data);
    let mut text = String::from("{");
    for (i, (k, v)) in data.iter().enumerate() {
        text.push_str(if i == 0 { "\n  " } else { ",\n  " });
        pyval::json_str(k, &mut text);
        text.push_str(": ");
        pyval::json_str(v, &mut text);
    }
    text.push_str(if data.is_empty() { "}\n" } else { "\n}\n" });
    kp::write_if_changed(&file, &text).map(|_| ())
}

// AD5XPlugins._device_gate: ENABLE_PLUGIN off the AD5X refused when a need
// doesn't hold (FORCE=1 doesn't change that), when it needs its owner's
// confirmation without FORCE=1, or while a feature it needs isn't known
// yet; true when this ENABLE_PLUGIN confirms it
#[optimize(size)]
fn device_gate(h: &mut Host, gcmd: &GCodeCommand, name: &str, info: &Info) -> Result<bool, kiln_motion::CommandError> {
    let p = pl(h);
    if p.device.ad5x {
        return Ok(false);
    }
    let (missing, pending, _) = kp::needs_check(info.hardware.as_ref().unwrap_or(&kp::Needs::default()), &p.device);
    if !missing.is_empty() {
        return Err(cerr(format!("Plugin {name} needs {}; this printer has none", missing.join(", "))));
    }
    let confirm = !info.confirm.is_empty() && !info.confirmed;
    if confirm && int_param(gcmd, "FORCE", 0)? == 0 {
        return Err(cerr(format!("Plugin {name}: {} To turn it on anyway: ENABLE_PLUGIN NAME={name} FORCE=1", kp::confirm_text(info))));
    }
    if !pending.is_empty() {
        return Err(cerr(format!("Plugin {name}: waiting for {} to be detected; try again once it is", pending.join(", "))));
    }
    if confirm && info.confirm_key.is_empty() {
        return Err(cerr(format!("Plugin {name}: its files can't be read, so this copy can't be confirmed")));
    }
    Ok(confirm)
}

// AD5XPlugins._confirm_enabled: FORCE=1 for a plugin on in plugins.cfg but
// skipped until confirmed: the confirmation saved (with root scripts after
// root's install.sh, or update.sh when root has a copy, said ok), then
// Klipper restarts
#[optimize(size)]
fn confirm_enabled(h: &mut Host, gcmd: &GCodeCommand, name: &str, info: &Info) -> CResult {
    if info.root {
        root_gate(gcmd, name, info)?;
        let restart = int_param(gcmd, "RESTART", 1)? != 0;
        let action = if info.root_installed { "update" } else { "install" };
        let done = RootDone::Confirm { name: name.to_string(), action, key: info.confirm_key.clone(), restart };
        return root_request(h, name, action, done);
    }
    if let Err(e) = save_confirm(h, name, Some(&info.confirm_key)) {
        return Err(cerr(format!("Can't save the confirmation in {}: {e}", pl(h).confirm_file)));
    }
    // scanned again: plugins-active.cfg has it from now on
    rescan(h);
    h.respond_info(&format!("Plugin {name} confirmed for this printer"), true);
    apply(h, Some(gcmd), &[], &[], None).map_err(Fail::cmd)
}

// AD5XPlugins._printer_notes: LIST_PLUGINS' notes on this printer (never
// on the AD5X)
#[optimize(size)]
fn printer_notes(info: &Info) -> Vec<String> {
    let (srt, mut notes) = (&info.sort, Vec::new());
    if srt.group == "addable" {
        notes.push(format!("needs extra hardware: {}", srt.missing.join(", ")));
    } else if srt.group == "other" {
        notes.push(if srt.reason == "device" { format!("made for {}", kp::made_for(info.devices.as_deref())) } else { format!("not for this printer's hardware: {}", srt.missing.join(", ")) });
    }
    if !srt.pending.is_empty() {
        notes.push(format!("waiting for {}", srt.pending.join(", ")));
    }
    if info.confirm == "undeclared" && !info.confirmed {
        notes.push("doesn't say which printers: ENABLE_PLUGIN FORCE=1".into());
    } else if info.confirm == "other" && !info.confirmed {
        notes.push("ENABLE_PLUGIN FORCE=1".into());
    } else if info.confirmed {
        notes.push("confirmed for this printer".into());
    }
    if !info.parts_on.is_empty() {
        notes.push(format!("parts {}", info.parts_on.join(", ")));
    }
    notes
}

#[optimize(size)]
fn join(v: &[&String]) -> String {
    v.iter().map(|s| s.as_str()).collect::<Vec<_>>().join(", ")
}

// AD5XPlugins.cmd_DISABLE_PLUGIN
#[optimize(size)]
fn cmd_disable(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    rescan(h);
    let name = name_param(gcmd)?;
    let p = pl(h);
    let enabled = read_enabled(&p.plugins_file).0;
    // root has a copy of its root/ (enabled with ROOT=1): uninstall.sh
    let root = kp::name_ok(&name) && std::path::Path::new(&root_copy(h, &name)).is_dir();
    if !enabled.contains(&name) {
        if root {
            // off already: its root part goes now
            check_idle(h)?;
            return root_request(h, &name, "uninstall", RootDone::Uninstall);
        }
        if !pl(h).found.contains(&name) {
            return Err(cerr(format!("Unknown plugin '{name}'")));
        }
        h.respond_info(&format!("Plugin {name} is not enabled"), true);
        return Ok(());
    }
    let p = pl(h);
    let users: Vec<&String> = enabled.iter().filter(|n| **n != name && p.found.get(n).is_some_and(|i| i.requires.contains(&name))).collect();
    if !users.is_empty() {
        return Err(cerr(format!("Plugin {name} is needed by {}: disable that first", join(&users))));
    }
    check_idle(h)?;
    // plugin API 1.23: its calibration out of printer.cfg first
    let saved = pl(h).found.get(&name).map(|i| i.saved_sections.clone()).unwrap_or_default();
    let moved = move_aside(h, &name, &saved, "disabled")?;
    if !moved.is_empty() {
        h.respond_info(&moved, true);
    }
    if root {
        // root/uninstall.sh first (root's copy), then off
        let restart = int_param(gcmd, "RESTART", 1)? != 0;
        return root_request(h, &name, "uninstall", RootDone::Disable { name: name.clone(), restart });
    }
    h.respond_info(&format!("Plugin {name} disabled"), true);
    apply(h, Some(gcmd), &[], &[name], None).map_err(Fail::cmd)
}

// AD5XPlugins.cmd_LIST_PLUGINS
#[optimize(size)]
fn cmd_list(h: &mut Host, _gcmd: &mut GCodeCommand) -> CResult {
    rescan(h);
    let p = pl(h);
    let enabled = read_enabled(&p.plugins_file).0;
    let mut lines = vec![format!("Plugin API {}", kp::plugin_api_version())];
    let mut names: Vec<String> = p.found.keys().cloned().collect();
    for n in &enabled {
        if !names.contains(n) {
            names.push(n.clone());
        }
    }
    kiln_py::sort(&mut names);
    for name in names {
        let on = enabled.contains(&name);
        let Some(info) = p.found.get(&name) else {
            lines.push(format!("[on]  {name}: missing, skipped"));
            continue;
        };
        let mut notes: Vec<String> = Vec::new();
        if let Some(e) = &info.error {
            notes.push(e.clone());
        } else if !info.compatible {
            notes.push(format!("needs plugin API {}", info.requires_os));
        }
        if !info.requires.is_empty() {
            notes.push(format!("requires {}", info.requires.join(", ")));
        }
        if !info.conflicts.is_empty() {
            notes.push(format!("conflicts with {}", info.conflicts.join(", ")));
        }
        if info.owns_ifs {
            notes.push("drives the IFS".into());
        }
        if !info.saved_sections.is_empty() && kp::isfile(&saved_path(p, &name)) {
            notes.push("calibration moved aside: ENABLE_PLUGIN puts it back".into());
        }
        if info.root {
            notes.push(if info.root_installed { "root scripts installed".into() } else { "runs code as root: ENABLE_PLUGIN ROOT=1".into() });
        }
        if !p.device.ad5x {
            notes.extend(printer_notes(info));
        }
        if let Some(why) = p.skipped.get(&name)
            && on
        {
            notes.push(if info.error.is_some() || !info.compatible { "skipped".into() } else { format!("skipped: {why}") });
        }
        if on != p.loaded.contains(&name) {
            notes.push("until RESTART".into());
        }
        lines.push(format!(
            "{} {name} {} ({}{}): {}{}",
            if on { "[on] " } else { "[off]" },
            if info.version.is_empty() { "-" } else { &info.version },
            info.source,
            if info.author.is_empty() { String::new() } else { format!(", {}", info.author) },
            if info.description.is_empty() { "-" } else { &info.description },
            if notes.is_empty() { String::new() } else { format!(" [{}]", notes.join("; ")) }
        ));
    }
    lines.push("ENABLE_PLUGIN NAME=<name> / DISABLE_PLUGIN NAME=<name>".into());
    h.respond_info(&lines.join("\n"), true);
    Ok(())
}

/// The package's commands (pkg_p::command)
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    h.pkg_p.plugins.as_ref()?;
    Some(match name {
        "ENABLE_PLUGIN" => cmd_enable(h, gcmd),
        "DISABLE_PLUGIN" => cmd_disable(h, gcmd),
        "LIST_PLUGINS" => cmd_list(h, gcmd),
        "INSTALL_PLUGIN" => cmd_install(h, gcmd),
        "UPDATE_PLUGIN" => cmd_update(h, gcmd),
        "REMOVE_PLUGIN" => cmd_remove(h, gcmd),
        "UPDATE_PLUGIN_CATALOG" => cmd_catalog(h, gcmd),
        _ => return None,
    })
}

// ---- status ----

// AD5XPlugins._rescan_if_changed
#[optimize(size)]
fn rescan_if_changed(h: &mut Host, eventtime: f64) {
    let p = pl(h);
    if eventtime < p.next_dir_check {
        return;
    }
    p.next_dir_check = eventtime + DIR_CHECK;
    let mtime = dir_mtime(&p.user_dir);
    if mtime != p.user_dir_mtime {
        p.user_dir_mtime = mtime;
        rescan(h);
    }
}

/// AD5XPlugins.get_status
#[optimize(size)]
pub fn get_status(h: &mut Host, eventtime: f64) -> PyVal {
    rescan_if_changed(h, eventtime);
    let p = pl(h);
    let s = |v: &str| PyVal::str(v);
    let available = PyVal::Dict(
        p.found
            .iter()
            .map(|(n, i)| {
                let v = PyVal::dict(vec![
                    ("source", s(&i.source)),
                    ("description", s(&i.description)),
                    ("version", s(&i.version)),
                    ("author", s(&i.author)),
                    ("url", s(&i.url)),
                    ("requires_os", s(&i.requires_os)),
                    ("compatible", PyVal::Bool(i.compatible)),
                    ("owns_ifs", PyVal::Bool(i.owns_ifs)),
                    ("root", PyVal::Bool(i.root)),
                    ("root_installed", PyVal::Bool(i.root_installed)),
                    ("pinned", PyVal::Bool(i.pinned)),
                    ("update", PyVal::Bool(i.update)),
                    ("commit", s(&i.commit)),
                    // plugin API 1.23: what it takes over, its calibration
                    // and whether that is moved aside
                    ("provides", strs(&i.provides)),
                    ("saved_sections", strs(&i.saved_sections)),
                    ("saved_aside", PyVal::Bool(!i.saved_sections.is_empty() && kp::isfile(&saved_path(p, n)))),
                    ("community", PyVal::Bool(!kp::is_official(n, &i.source, &p.catalog_all))),
                ]);
                // plugin API 1.22: on this printer
                let mut v = v;
                if let PyVal::Dict(d) = &mut v {
                    d.extend(sort_keys(&i.sort));
                    let mut parts: Vec<&String> = i.parts.iter().flatten().map(|(f, _)| f).collect();
                    kiln_py::sort(&mut parts);
                    d.extend([
                        // the effective declaration (Kiln a00ceb98)
                        (s("devices"), i.devices.as_ref().map_or(PyVal::None, |v| strs(v))),
                        (s("legacy"), PyVal::Bool(i.legacy)),
                        (s("declared"), PyVal::Bool(i.declared)),
                        (s("confirm"), s(&i.confirm)),
                        (s("confirmed"), PyVal::Bool(i.confirmed)),
                        (s("blocked"), s(i.blocked.as_deref().unwrap_or(""))),
                        (s("parts"), PyVal::Dict(parts.into_iter().map(|f| (s(f), PyVal::Bool(i.parts_on.contains(f)))).collect())),
                    ]);
                }
                (s(n), v)
            })
            .collect(),
    );
    let catalog = PyVal::Dict(
        p.catalog
            .iter()
            .map(|(n, e)| {
                let v = PyVal::dict(vec![
                    ("title", s(&e.title)),
                    ("description", s(&e.description)),
                    ("url", s(&e.url)),
                    ("requires_os", s(&e.requires_os)),
                    ("author", s(&e.author)),
                    ("commit", s(&e.commit)),
                    ("community", PyVal::Bool(e.community)),
                    // plugin API 1.22: the fields as read
                    ("devices", e.devices.as_ref().map_or(PyVal::None, |d| strs(d))),
                    ("hardware", e.hardware.as_ref().map_or(PyVal::None, needs_py)),
                    ("parts", e.parts.as_ref().map_or(PyVal::None, |ps| PyVal::Dict(ps.iter().map(|(f, n)| (s(f), needs_py(n))).collect()))),
                    ("compatible", PyVal::Bool(kp::api_compatible(&e.requires_os))),
                    ("installed", PyVal::Bool(p.found.get(n).is_some_and(|i| i.source == "user"))),
                ]);
                // plugin API 1.22: its group on this printer; declared: an
                // entry with devices or hardware (owner 2026-12-10)
                let mut v = v;
                if let PyVal::Dict(d) = &mut v {
                    let declared = e.devices.is_some() || e.hardware.is_some();
                    d.extend(sort_keys(&kp::sort_plugin(e.devices.as_deref(), e.hardware.as_ref(), &p.device)));
                    d.extend([(s("declared"), PyVal::Bool(declared)), (s("legacy"), PyVal::Bool(!declared && kp::is_legacy(&e.requires_os)))]);
                }
                (s(n), v)
            })
            .collect(),
    );
    // plugin API 1.17: which catalog is used and its serial
    let ci = kp::catalog_info(&p.catalog_file, p.catalog_download.as_deref());
    let catalog_info = PyVal::dict(vec![
        ("source", s(&ci.source)),
        ("os_line", s(&ci.os_line)),
        ("serial", PyVal::Int(ci.serial as i128)),
        ("url", s(&ci.url)),
    ]);
    PyVal::dict(vec![
        ("api_version", s(kp::plugin_api_version())),
        ("enabled", PyVal::List(p.loaded.iter().map(|n| s(n)).collect())),
        ("available", available),
        ("ifs_owner", s(&p.ifs_owner)),
        ("catalog_info", catalog_info),
        ("catalog", catalog),
        ("job", p.job.py()),
        ("warnings", PyVal::List(p.warnings.iter().map(|w| s(w)).collect())),
        // plugin API 1.13 (stage 8 H1): the Klipper host of this start and why
        ("host", s(&p.host)),
        ("host_reason", s(&p.host_reason)),
        // plugin API 1.22: the printer the groups are for
        ("device", PyVal::dict(vec![("id", s(&p.device.id)), ("ad5x", PyVal::Bool(p.device.ad5x)), ("compatible", strs(&p.device.compatible))])),
    ])
}

// a list of str
#[optimize(size)]
fn strs(v: &[String]) -> PyVal {
    PyVal::List(v.iter().map(|x| PyVal::str(x)).collect())
}

// AD5XPlugins._sort_keys
#[optimize(size)]
fn sort_keys(srt: &kp::Sort) -> Vec<(PyVal, PyVal)> {
    vec![
        (PyVal::str("group"), PyVal::str(&srt.group)),
        (PyVal::str("missing"), strs(&srt.missing)),
        // each missing need's alternatives (Kiln a00ceb98)
        (PyVal::str("missing_choices"), PyVal::List(srt.missing_choices.iter().map(|c| strs(c)).collect())),
        (PyVal::str("reason"), PyVal::str(&srt.reason)),
        (PyVal::str("pending"), strs(&srt.pending)),
        (PyVal::str("uses_missing"), strs(&srt.uses_missing)),
    ]
}

// "hardware" or a part's needs as read (_needs' dict)
#[optimize(size)]
fn needs_py(n: &kp::Needs) -> PyVal {
    let mut d = vec![
        ("requires", strs(&n.requires)),
        ("requires_any", PyVal::List(n.requires_any.iter().map(|g| strs(g)).collect())),
        ("params", PyVal::Dict(n.params.iter().map(|(k, v)| (PyVal::str(k), super::pkg_w::from_json(v))).collect())),
    ];
    if let Some(u) = &n.uses {
        d.push(("uses", strs(u)));
    }
    PyVal::dict(d)
}

/// The job's state for the oracle's test module (edge_p): running, and
/// whether an update.sh is still to run
#[optimize(size)]
pub fn busy(h: &mut Host) -> bool {
    h.pkg_p.plugins.as_ref().is_some_and(|p| p.job.state == "running" || !p.root_updates.is_empty())
}

/// The running git process waited for in wall time, at most `timeout`
/// seconds (edge_p in batch mode)
#[optimize(size)]
pub fn wait_child(h: &mut Host, timeout: f64) {
    if let Some(c) = h.pkg_p.plugins.as_mut().and_then(|p| p.proc.as_mut())
        && matches!(c, Child::Real { .. })
    {
        c.wait_timeout(timeout);
    }
}

/// The agent dir (edge_p)
#[optimize(size)]
pub fn agent_dir(h: &mut Host) -> Option<String> {
    h.pkg_p.plugins.as_ref().map(|p| p.agent_dir.clone())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[optimize(size)]
    fn tmpdir(tag: &str) -> String {
        let d = std::env::temp_dir().join(format!("kiln-p-{tag}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d.to_string_lossy().into_owned()
    }

    /// pack_root: the bytes of CPython 3.14's tarfile (USTAR, names in
    /// order, modes 0755/0644, a folder, an empty folder, a file over one
    /// block); its sha256 printed by ad5x_plugins.pack_root
    #[test]
    #[optimize(size)]
    fn pack_root_as_tarfile() {
        use std::os::unix::fs::PermissionsExt;
        let d = tmpdir("tar");
        let r = format!("{d}/root");
        for sub in ["sub/deeper", "empty"] {
            std::fs::create_dir_all(format!("{r}/{sub}")).unwrap();
        }
        let files: [(&str, Vec<u8>, u32); 4] = [
            ("install.sh", b"#!/bin/sh\necho hi\n".to_vec(), 0o755),
            ("NOTE", b"x\n".to_vec(), 0o644),
            ("sub/big.txt", vec![b'a'; 1300], 0o644),
            ("sub/deeper/f", b"deep".to_vec(), 0o644),
        ];
        for (f, data, mode) in &files {
            let p = format!("{r}/{f}");
            std::fs::write(&p, data).unwrap();
            std::fs::set_permissions(&p, std::fs::Permissions::from_mode(*mode)).unwrap();
        }
        let (data, sha) = pack_root(&r).unwrap();
        assert_eq!(data.len(), 10240);
        assert_eq!(sha, "aae4e591302196c1646a2467bd721f3ed02b401ab124976fcd352646bbca15ba");
        // a link is refused, root/ itself or inside
        std::os::unix::fs::symlink("NOTE", format!("{r}/link")).unwrap();
        assert_eq!(pack_root(&r).unwrap_err(), "root/link is not a plain file or folder (links, FIFOs and devices are refused)");
        std::os::unix::fs::symlink(&r, format!("{d}/rootlink")).unwrap();
        assert_eq!(pack_root(&format!("{d}/rootlink")).unwrap_err(), "root/ is a link");
        assert_eq!(pack_root(&format!("{d}/none")).unwrap_err(), format!("[Errno 2] No such file or directory: '{d}/none/'"));
        // other content: another sha256; a FIFO is refused; over 8 MB
        std::fs::remove_file(format!("{r}/link")).unwrap();
        std::fs::write(format!("{r}/NOTE"), b"y\n").unwrap();
        assert_ne!(pack_root(&r).unwrap().1, sha);
        let fifo = std::ffi::CString::new(format!("{r}/sub/fifo")).unwrap();
        // SAFETY: mkfifo(3) on a C string
        assert_eq!(unsafe { libc::mkfifo(fifo.as_ptr(), 0o644) }, 0);
        assert_eq!(pack_root(&r).unwrap_err(), "root/sub/fifo is not a plain file or folder (links, FIFOs and devices are refused)");
        std::fs::remove_file(format!("{r}/sub/fifo")).unwrap();
        std::fs::write(format!("{r}/sub/huge"), vec![0u8; ROOT_TAR_MAX]).unwrap();
        assert_eq!(pack_root(&r).unwrap_err(), "root/ is over 8 MB");
        let _ = std::fs::remove_dir_all(&d);
    }

    /// config_sections and without_update_manager against ad5x_plugins.py
    /// (inline comments, Path:, =, a tab, continuations, an indented
    /// header, a commented path, "[ include x]", relative includes)
    #[test]
    #[optimize(size)]
    fn moonraker_sections_as_python() {
        let text = "# head comment\n[update_manager mine]\ntype: git_repo\nPath: /P/x   # its own\norigin = https://a/b.git ; inline\n\tchannel: dev\n[update_manager other]\npath: ~/other\n  continued: line\n[ include rel.conf]\n[include rel/two.conf]\n[include /abs.conf]\n  [update_manager indented]\npath=/P/x\n; path: /P/x\n[update_manager cont]\nx: 1\n  path: /P/x\n";
        let secs = config_sections(text);
        let names: Vec<&str> = secs.iter().map(|s| s.name.as_str()).collect();
        assert_eq!(names, ["", "update_manager mine", "update_manager other", " include rel.conf", "include rel/two.conf", "include /abs.conf", "update_manager indented", "update_manager cont"]);
        let m = &secs[1];
        assert_eq!(m.get("origin").unwrap(), &("https://a/b.git\nchannel: dev".to_string(), vec![4, 5]));
        assert_eq!(m.get("path").unwrap(), &("/P/x".to_string(), vec![3]));
        assert_eq!(m.lines, vec![1, 2, 3, 4, 5]);
        assert_eq!(secs[6].lines, vec![12, 13, 14]);
        assert_eq!(secs[7].get("x").unwrap().0, "1\npath: /P/x");
        let d = tmpdir("mr");
        let plug = format!("{d}/plug/x");
        std::fs::create_dir_all(&plug).unwrap();
        let out = without_update_manager(&text.replace("/P/x", &plug), &plug).unwrap();
        assert_eq!(
            out,
            format!("# head comment\n[update_manager other]\npath: ~/other\n  continued: line\n[ include rel.conf]\n[include {plug}/rel/two.conf]\n[include /abs.conf]\n[update_manager cont]\nx: 1\n  path: {plug}\n")
        );
        // nothing of its own: None
        assert!(without_update_manager("[update_manager a]\npath: ~/a\n", &plug).is_none());
        assert_eq!(moonraker_path("~/x", MOONRAKER_HOME).as_deref(), Some("/home/klipper/x"));
        assert_eq!(moonraker_path("~", MOONRAKER_HOME).as_deref(), Some("/home/klipper"));
        assert_eq!(moonraker_path("~nosuchuser-kiln/y", MOONRAKER_HOME), None);
        assert_eq!(moonraker_path("rel", MOONRAKER_HOME), None);
        let _ = std::fs::remove_dir_all(&d);
    }

    /// resolve_submodule_url, same_repo, git_output, the job file's JSON,
    /// tail/head by code points (values printed by ad5x_plugins.py)
    #[test]
    #[optimize(size)]
    fn small_helpers_as_python() {
        let r = |u: &str, p: Option<&str>| resolve_submodule_url(u, p);
        assert_eq!(r("../lib.git", Some("https://h.example/a/b.git")).as_deref(), Some("https://h.example/a/lib.git"));
        assert_eq!(r("./x", Some("https://h/a")).as_deref(), Some("https://h/a/x"));
        assert_eq!(r("../../../x", Some("https://h/a")), None);
        assert_eq!(r("../x", None), None);
        assert_eq!(r("https://o/x", None).as_deref(), Some("https://o/x"));
        assert_eq!(r("../x/../y", Some("https://h/a/b")), None);
        assert_eq!(r(".././x", Some("ssh://g@h:2/p/q")).as_deref(), Some("ssh://g@h:2/p/x"));
        assert_eq!(same_repo("https://GitHub.com/a/b.git", "https://github.com/a/b/"), Some(true));
        assert_eq!(same_repo("https://h/A", "https://h/a"), Some(false));
        assert_eq!(same_repo("", "x"), None);
        assert_eq!(same_repo(" https://h/a.git ", "https://h/a"), Some(true));
        assert_eq!(git_output("a\r\nfatal: git-sh-i18n--envsubst x\n  b \x0bc\n\n"), "a\n  b \nc");
        let j = Job::new("n", "install", "failed", "x '\u{e9}' \"q\"");
        assert_eq!(pyval::json_dumps(&j.py()).unwrap(), r#"{"name": "n", "action": "install", "state": "failed", "message": "x '\u00e9' \"q\""}"#);
        assert_eq!(tail("ab\u{e9}cd", 3), "\u{e9}cd");
        assert_eq!(head("\u{e9}bcdefghi", 7), "\u{e9}bcdefg");
        assert_eq!(tail("ab", 300), "ab");
    }

    /// tools/test_plugin_submodules.py test_link_refused: a .gitmodules
    /// that is a link is refused before git reads it
    #[test]
    #[optimize(size)]
    fn gitmodules_link_refused() {
        let d = tmpdir("gm");
        std::fs::write(format!("{d}/real"), "").unwrap();
        std::os::unix::fs::symlink("real", format!("{d}/.gitmodules")).unwrap();
        assert_eq!(submodule_errors(&d, Some("https://h/a/b.git")), vec![".gitmodules: it is a link".to_string()]);
        let _ = std::fs::remove_dir_all(&d);
    }

    /// shutil.rmtree's errors (Python 3.14's fd walk): an unlink's names
    /// the entry, the other calls the full path; a link is refused
    #[test]
    #[optimize(size)]
    fn rmtree_errors_as_python() {
        use std::os::unix::fs::PermissionsExt;
        // SAFETY: geteuid(2)
        if unsafe { libc::geteuid() } == 0 {
            return;
        }
        let d = tmpdir("rm");
        std::fs::create_dir_all(format!("{d}/p/ro")).unwrap();
        std::fs::write(format!("{d}/p/ro/f"), b"").unwrap();
        std::fs::set_permissions(format!("{d}/p/ro"), std::fs::Permissions::from_mode(0o555)).unwrap();
        assert_eq!(rmtree(&format!("{d}/p")), Err("[Errno 13] Permission denied: 'f'".into()));
        std::fs::set_permissions(format!("{d}/p/ro"), std::fs::Permissions::from_mode(0o755)).unwrap();
        std::os::unix::fs::symlink(format!("{d}/p"), format!("{d}/l")).unwrap();
        assert_eq!(rmtree(&format!("{d}/l")), Err("Cannot call rmtree on a symbolic link".into()));
        rmtree_quiet(&format!("{d}/l"));
        assert!(std::path::Path::new(&format!("{d}/p/ro/f")).exists());
        assert_eq!(rmtree(&format!("{d}/p")), Ok(()));
        assert_eq!(rmtree(&format!("{d}/p")), Err(format!("[Errno 2] No such file or directory: '{d}/p'")));
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    #[optimize(size)]
    fn sha256_vectors() {
        assert_eq!(sha256_hex(b""), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
        assert_eq!(sha256_hex(b"abc"), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
        let long = vec![b'a'; 1000];
        assert_eq!(sha256_hex(&long), "41edece42d63e8d9bf515a9ba6932e1c20cbc9f5a5d134645adb5db1b9737ea3");
    }
}
