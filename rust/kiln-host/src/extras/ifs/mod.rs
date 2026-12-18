//! klipper/extras/ifs.py (Kiln v1.0.1-next c783e3df; v1.1.0's fixes since
//! stage 8 S0, each named where it is ported) in kiln-host, stage
//! 7 package I0: the IFS core. The module's load (over kiln-config's
//! shape), its events (klippy:connect, :disconnect, :ready), its timers
//! (the status poll, MCU mode's presence poll, the print watch, the
//! reconnect, the status light), the commands that don't move anything
//! and the status objects printer.ifs and printer.ifs_materials.
//!
//! The two backends are behind [`Backend`]: MCU mode (the IFS on Klipper
//! firmware: its status from the inlet sensors here, package I1 adds the
//! motion) and the stock firmware's serial link (package I2: serial.rs).
//! A path of a later package stops a command with "... is not ported
//! yet"; in a timer or callback it is logged and skipped
//! (skip_not_ported).
//!
//! Files: model.rs (constants, parsers, the flush volume), state.rs (the
//! IFS fields, save variables, the loaded slot, auto-refill matching),
//! status.rs (get_status), file_scan.rs (the file's filaments, the print
//! watch, zMod-compat's restore), serial.rs (I2: the F-code link and the
//! commands that only talk over it), run.rs (I2: _run), mcu.rs (I1:
//! McuBackend, the selector, the feeder's short moves), prim.rs (I1: the
//! primitives' common parts, the head sensor, the raw-move commands),
//! stock.rs (I3a: the primitives' stock-firmware branches), ops.rs (I3a:
//! the swap, unload, eject, heating, IFS_SWAP/LOAD/UNLOAD/EJECT/PREFEED)
//! and refill.rs (I3a: the pre-feeds, the runout around them, the
//! auto-refill), find.rs (I3b: IFS_FIND_HEAD_SLOT) and tune.rs (I3b:
//! IFS_TUNE and IFS_TUNE_SPEED/LOAD/UNLOAD).

pub mod file_scan;
pub mod find;
pub mod mcu;
pub mod model;
pub mod ops;
pub mod prim;
pub mod refill;
pub mod run;
pub mod serial;
pub mod state;
pub mod status;
pub mod stock;
pub mod tune;

pub use self::mcu::McuBackend;
pub use self::prim::OpError;
pub use serial::SerialBackend;

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::kiln_ifs;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_serial::log;

use self::model::{IfsError, LED_GREEN, LED_INTERVAL, LED_RED, MAP_MODES, MAX_CHANNELS, RECONNECT_INTERVAL, REFILL_MATCHES, TUNE_VARS, UNIT_CHANNELS};
use self::state::ifs;
use crate::gcode::{cerr, CResult};
use crate::load;
use crate::printer::Host;
use crate::pyval::PyVal;

/// The commands package I0 ports (the others stay "not ported yet")
pub const PORTED: [&str; 14] = [
    "IFS_SEND", "IFS_STATUS", "IFS_SET_CURRENT", "IFS_MAP_TOOL", "IFS_SET_CHANNEL", "IFS_SET_COLOR", "IFS_SET_MATERIAL",
    "IFS_MATERIALS", "IFS_TUNE_RESET", "IFS_SET_FLUSH", "IFS_AUTO_REFILL", "IFS_RUNOUT", "IFS_MAP_MODE", "IFS_LED",
];

/// The link to the IFS board: what differs between the IFS on Klipper
/// firmware (MCU mode) and Flashforge's firmware (the serial link).
/// Zero-size: the state is the Ifs object's. Package I1 fills the MCU
/// side's motion, I2 the serial side's link.
pub trait Backend {
    /// IFS._connect_now (serial): open the link and read the version
    /// (F19); Err the OSError's or IfsError's text
    fn connect_now(&self, h: &mut Host) -> Result<String, IfsError>;
    /// IFS._close's link part (the fd)
    fn close(&self, h: &mut Host);
    /// IFS._query_status: self.last_status from the board
    fn query_status(&self, h: &mut Host) -> Result<(), IfsError>;
    /// IFS._request(cmd): one command and its reply (caller holds the
    /// mutex)
    fn request(&self, h: &mut Host, cmd: &str) -> Result<String, IfsError>;
    /// IFS._status_event's second request (serial: F21's silk and stall
    /// counts; MCU mode: none)
    fn poll_counts(&self, h: &mut Host) -> Result<(), IfsError>;

    // Package I1: each primitive's part that differs between the modes
    // (prim.rs runs the common part, then this; McuBackend in mcu.rs).
    // The defaults are the serial link's, package I2's.

    /// IFS._select(chan)
    #[optimize(size)]
    fn select(&self, h: &mut Host, chan: i64) -> Result<(), OpError> {
        let _ = (h, chan);
        Err(prim::serial_np())
    }
    /// IFS._release(chan) after its first _track (phase: the one kept)
    #[optimize(size)]
    fn release(&self, h: &mut Host, chan: i64, phase: &str) -> Result<(), OpError> {
        let _ = (h, chan, phase);
        Err(prim::serial_np())
    }
    /// IFS._clear_inserted(chan)
    #[optimize(size)]
    fn clear_inserted(&self, h: &mut Host, chan: i64) -> Result<(), OpError> {
        let _ = (h, chan);
        Err(prim::serial_np())
    }
    /// IFS._wait_ready(timeout, what)
    #[optimize(size)]
    fn wait_ready(&self, h: &mut Host, timeout: f64, what: &str) -> Result<(), OpError> {
        let _ = (h, timeout, what);
        Err(prim::serial_np())
    }
    /// IFS._unload_start after its _track (timeout None: unload_timeout)
    #[optimize(size)]
    fn unload_start(&self, h: &mut Host, chan: i64, length: f64, speed: f64, timeout: Option<f64>, extrude: bool) -> Result<(), OpError> {
        let _ = (h, chan, length, speed, timeout, extrude);
        Err(prim::serial_np())
    }
    /// IFS._feed_until_head after its _track, start and last_feed = 0
    #[optimize(size)]
    fn feed_until_head(&self, h: &mut Host, chan: i64, length: f64, speed: f64, what: &str, start: f64) -> Result<bool, OpError> {
        let _ = (h, chan, length, speed, what, start);
        Err(prim::serial_np())
    }
    /// IFS._retract_until_clear after its _track and start
    #[allow(clippy::too_many_arguments)]
    #[optimize(size)]
    fn retract_until_clear(&self, h: &mut Host, chan: i64, length: f64, speed: f64, what: &str, extrude: bool, must_clear: bool, start: f64) -> Result<Option<f64>, OpError> {
        let _ = (h, chan, length, speed, what, extrude, must_clear, start);
        Err(prim::serial_np())
    }
    /// IFS._load after the toolhead check: the attempts
    #[optimize(size)]
    fn load(&self, h: &mut Host, chan: i64, length: f64, speed: f64) -> Result<(), OpError> {
        let _ = (h, chan, length, speed);
        Err(prim::serial_np())
    }
    /// IFS._push after its _track (length resolved)
    #[optimize(size)]
    fn push(&self, h: &mut Host, chan: i64, length: f64) -> Result<(), OpError> {
        let _ = (h, chan, length);
        Err(prim::serial_np())
    }
}

/// The backend of the mode the IFS runs in
#[optimize(size)]
pub fn backend(h: &Host) -> &'static dyn Backend {
    match &h.pkg_i.ifs {
        Some(s) if s.is_mcu_mode => &McuBackend,
        _ => &SerialBackend,
    }
}

/// A path kiln-host can't follow from a timer or callback (a later
/// package's, or a Python exception escaping the callback): it stops as
/// for its other limits
#[optimize(size)]
pub fn exit_in_callback(what: &str, msg: &str) -> ! {
    let m = if msg.starts_with("kiln-host: ") { format!("{msg} (in {what})") } else { format!("kiln-host: {msg} in {what} is not ported") };
    log::error(&m);
    eprintln!("{m}");
    std::process::exit(3);
}

/// A path of a later package met in a timer or callback: kiln-host logs
/// "kiln-host: ... is not ported yet" as a warning (once per text) and
/// goes on without it, as an unported command fails and the run goes
/// on; a live replay then shows that line as its first difference
#[optimize(size)]
pub fn skip_not_ported(h: &mut Host, msg: &str) {
    let s = ifs(h);
    if !s.not_ported_seen.iter().any(|m| m == msg) {
        s.not_ported_seen.push(msg.to_string());
        log::warning(msg);
    }
}

/// An IfsError raised from a command (`raise gcmd.error(...)` of its text;
/// a not-ported path stops the command)
#[optimize(size)]
fn ifs_cerr(prefix: &str, e: IfsError) -> kiln_motion::CommandError {
    if e.not_ported {
        return cerr(e.msg);
    }
    cerr(format!("{prefix}{}", e.msg))
}

#[optimize(size)]
fn int_check(min: i128, max: i128) -> Check {
    Check { minval: Some(Num::I(min)), maxval: Some(Num::I(max)), ..Check::NONE }
}

/// gcmd.get(name, None)
#[optimize(size)]
fn param(gcmd: &GCodeCommand, name: &str) -> Option<String> {
    gcmd.get_command_parameters().get(name).cloned()
}

// ifs.load_config / IFS.__init__: kiln-config's shape reads the options
// and registers the commands; the runtime object, its events and the
// ported commands here
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = kiln_ifs::load_config(p, config)?;
    let Ok(shape) = o.clone().downcast::<kiln_ifs::Ifs>() else {
        // enable: False (a plugin drives the IFS): no object
        return Ok(o);
    };
    let b = load::build(p);
    let (mutex, version) = {
        let b = b.borrow();
        let version = b.chips.iter().position(|c| c == "ifs").and_then(|i| b.parsers.get(i)).map(|mp| mp.version.clone());
        (b.reactor.mutex(false), version)
    };
    let mut s = state::Ifs::new(&shape, mutex, version);
    s.led_sent = [None, None];
    b.borrow_mut().x.pkg_i.ifs = Some(Box::new(s));
    load::ported(p, &PORTED)?;
    load::ported(p, &serial::PORTED)?;
    // package I1: the raw moves
    load::ported(p, &prim::PORTED)?;
    // package I3a: the operations
    load::ported(p, &ops::PORTED)?;
    // package I3b: the find and the tuning
    load::ported(p, &find::PORTED)?;
    load::ported(p, &tune::PORTED)?;
    load::on(p, "klippy:connect", |h, _| handle_connect(h));
    load::on(p, "klippy:disconnect", |h, _| {
        handle_disconnect(h);
        Ok(())
    });
    load::on(p, "klippy:ready", |h, _| {
        handle_ready(h);
        Ok(())
    });
    Ok(o)
}

/// A connect-time failure as klippy's exception
#[optimize(size)]
fn internal(msg: String) -> kiln_config::Error {
    kiln_config::Error::internal("Exception", msg)
}

/// T4..T15: the tool commands IFS._register_tools may add (T0-T3 are
/// ifs.cfg's macros)
pub const TOOL_CMDS: [&str; 12] = ["T4", "T5", "T6", "T7", "T8", "T9", "T10", "T11", "T12", "T13", "T14", "T15"];

// IFS._sync_tools: T4..T<n-1> while the channel count covers them (T0-T3
// are ifs.cfg's macros): registered when the count grows, removed when
// it shrinks. A name defined elsewhere is left to it; only the module's
// own are removed. A plain IFS registers none.
#[optimize(size)]
pub(super) fn sync_tools(h: &mut Host) {
    let sh = h.printer.shared.clone();
    for (i, name) in TOOL_CMDS.into_iter().enumerate() {
        let tool = i + UNIT_CHANNELS as usize;
        let s = ifs(h);
        let covered = s.tools().contains(&tool);
        let mine = s.tool_cmds.contains(&name);
        if covered && !mine {
            if h.printer.gcode.register_command(&sh, name, false, false).is_err() {
                log::info(&format!("ifs: {name} is defined elsewhere, left to it"));
                continue;
            }
            // the new entry: its handler and help (register_command's desc)
            let _ = h.printer.gcode.set_handler(name, kiln_config::gcode_commands::Cmd::Ported(name));
            h.printer.gcode.set_help(name, &format!("Load the slot the tool map names for {name}"));
            ifs(h).tool_cmds.push(name);
        } else if !covered && mine {
            let _ = h.printer.gcode.register_command(&sh, name, true, false);
            ifs(h).tool_cmds.retain(|n| *n != name);
        }
    }
}

// IFS._cmd_tool: T<n> loads the slot the tool map names
#[optimize(size)]
fn cmd_tool(h: &mut Host, gcmd: &mut GCodeCommand, tool: usize) -> CResult {
    let s = ifs(h);
    if !s.tools().contains(&tool) {
        return Err(cerr(format!("T{tool}: the IFS has {} channels (T0-T{})", s.count, s.count - 1)));
    }
    let slot = s.tool_map[tool];
    ops::tool_change(h, gcmd, slot)
}

// IFS._handle_connect
#[optimize(size)]
fn handle_connect(h: &mut Host) -> kiln_config::Result<()> {
    h.ifs_load_variables().map_err(internal)?;
    // [ifs] channels above 4: its tools from the start
    sync_tools(h);
    let (mode, feeder, selector, head_none) = {
        let c = &ifs(h).cfg;
        (c.mode.clone(), c.feeder_name.clone(), c.selector_name.clone(), c.head_sensor.is_none())
    };
    let has_mcu_ifs = h.printer.has_object("mcu ifs");
    let has_feeder = h.printer.has_object(&format!("manual_stepper {feeder}"));
    if mode == "mcu" || (mode == "auto" && (has_mcu_ifs || has_feeder)) {
        ifs(h).is_mcu_mode = true;
        let v = mcu_ifs_version(h);
        let s = ifs(h);
        s.version = Some(v);
        s.error = None;
        log::info(&format!("ifs: running in native Klipper MCU mode (feeder: {feeder}, selector: {selector})"));
        if head_none {
            log::warning("ifs: MCU mode without head_sensor: loads are refused (only the toolhead sensor can stop the feeder)");
        }
        // One IFS unit driven by Klipper: four channels, no splitter
        let fixed = ifs(h).cfg.channels_fixed;
        if let Some(f) = fixed.filter(|f| *f != UNIT_CHANNELS) {
            log::warning(&format!("ifs: [ifs] channels is {f}, MCU mode has {UNIT_CHANNELS}"));
        }
        h.ifs_set_channel_count(UNIT_CHANNELS);
        h.ifs_check_loaded_count();
        start_status(h);
        return Ok(());
    }
    match SerialBackend.connect_now(h) {
        Ok(reply) => {
            let port = ifs(h).cfg.serial_port.clone();
            log::info(&format!("ifs: connected on {port}, {reply}"));
        }
        Err(e) if e.not_ported => {
            // the link opened: what runs over it is package I2's; no
            // status poll, no retry
            skip_not_ported(h, &e.msg);
            return Ok(());
        }
        Err(e) => {
            let port = ifs(h).cfg.serial_port.clone();
            log::warning(&format!("ifs: not available on {port}: {}", e.msg));
            ifs(h).error = Some(format!("IFS not available on {port}: {}", e.msg));
            close(h);
            schedule_reconnect(h);
            return Ok(());
        }
    }
    start_status(h);
    Ok(())
}

// IFS._mcu_ifs_version: "Klipper v0.13.0-806" from [mcu ifs], "Klipper"
// without it
#[optimize(size)]
fn mcu_ifs_version(h: &mut Host) -> String {
    let mut version = String::new();
    if h.printer.has_object("mcu ifs") {
        version = match h.get_status("mcu ifs", 0.) {
            Some(Ok(st)) => match state::status_get(&st, "mcu_version") {
                Some(PyVal::Str(v)) => v.clone(),
                _ => String::new(),
            },
            // batch mode: [mcu ifs]'s dictionary (-d), as klippy's
            // mcu_version there
            _ => ifs(h).mcu_dict_version.clone().unwrap_or_default(),
        };
    }
    // v0.13.0-806-g131fffdc4 -> v0.13.0-806: the commit is in the log
    let v = version.split("-g").next().unwrap_or("").to_string();
    kiln_py::strip(&format!("Klipper {v}")).to_string()
}

// IFS._start_status
#[optimize(size)]
fn start_status(h: &mut Host) {
    let s = ifs(h);
    if s.cfg.status_interval != 0. && s.status_timer.is_none() {
        let t = h.reactor.register_timer("_status_event [ifs]", Rc::new(|h: &mut Host, e| status_event(h, e)), kiln_reactor::NOW);
        ifs(h).status_timer = Some(t);
    }
    let s = ifs(h);
    if s.is_mcu_mode && s.cfg.status_interval != 0. && s.presence_timer.is_none() {
        let t = h.reactor.register_timer("_presence_event [ifs]", Rc::new(|h: &mut Host, e| presence_event(h, e)), kiln_reactor::NOW);
        ifs(h).presence_timer = Some(t);
    }
}

// IFS._schedule_reconnect
#[optimize(size)]
pub(super) fn schedule_reconnect(h: &mut Host) {
    if ifs(h).retry_timer.is_none() {
        let w = h.monotonic() + RECONNECT_INTERVAL;
        let t = h.reactor.register_timer("_reconnect_event [ifs]", Rc::new(|h: &mut Host, e| reconnect_event(h, e)), w);
        ifs(h).retry_timer = Some(t);
    }
}

// IFS._reconnect_event
#[optimize(size)]
fn reconnect_event(h: &mut Host, eventtime: f64) -> f64 {
    let port = ifs(h).cfg.serial_port.clone();
    match SerialBackend.connect_now(h) {
        Err(e) if e.not_ported => {
            skip_not_ported(h, &e.msg);
            ifs(h).retry_timer = None;
            kiln_reactor::NEVER
        }
        Err(e) => {
            ifs(h).error = Some(format!("IFS not available on {port}: {}", e.msg));
            close(h);
            eventtime + RECONNECT_INTERVAL
        }
        Ok(reply) => {
            let s = ifs(h);
            s.error = None;
            s.retry_timer = None;
            log::info(&format!("ifs: reconnected on {port}, {reply}"));
            start_status(h);
            kiln_reactor::NEVER
        }
    }
}

// IFS._close: the status timers off, the link closed
#[optimize(size)]
pub(super) fn close(h: &mut Host) {
    if let Some(t) = ifs(h).status_timer.take() {
        h.reactor.unregister_timer(&t);
    }
    if let Some(t) = ifs(h).presence_timer.take() {
        h.reactor.unregister_timer(&t);
    }
    backend(h).close(h);
}

// IFS._handle_disconnect
#[optimize(size)]
fn handle_disconnect(h: &mut Host) {
    if let Some(t) = ifs(h).retry_timer.take() {
        h.reactor.unregister_timer(&t);
    }
    led_stop(h);
    close(h);
}

/// `with self.mutex:` around f
#[optimize(size)]
pub(super) fn with_mutex<T>(h: &mut Host, f: impl FnOnce(&mut Host) -> T) -> T {
    let m = ifs(h).mutex.clone();
    if let Err(e) = m.lock(h) {
        crate::printer::not_ported_pause_pub(&e);
    }
    let r = f(h);
    m.unlock();
    r
}

// IFS._presence_event: MCU mode's slot presence from the inlet sensors
#[optimize(size)]
fn presence_event(h: &mut Host, eventtime: f64) -> f64 {
    if let Err(e) = McuBackend.query_status(h) {
        skip_not_ported(h, &e.msg);
    }
    eventtime + ifs(h).cfg.presence_interval
}

// IFS._status_event: the status poll (F13 and F21, or MCU mode's
// sensors), the startup adopt, pre-feeds of new spools, auto-refill
#[optimize(size)]
fn status_event(h: &mut Host, eventtime: f64) -> f64 {
    if !ifs(h).busy && !ifs(h).mutex.test() {
        let r = with_mutex(h, |h| -> Result<bool, IfsError> {
            backend(h).query_status(h)?;
            if !ifs(h).is_mcu_mode {
                backend(h).poll_counts(h)?;
            }
            Ok(ifs(h).adopt_pending)
        });
        let adopt = match r {
            Err(e) if e.not_ported => {
                skip_not_ported(h, &e.msg);
                false
            }
            Err(e) => {
                log::info(&format!("ifs: status poll failed: {}", e.msg));
                false
            }
            Ok(a) => a,
        };
        if adopt && !h.gcode_mutex.test() {
            // Its save under the G-code mutex (_background_save, Kiln
            // 63c57ff3), taken before self.mutex as a command takes them; a
            // command running now: the next poll adopts
            h.gcode_mutex_lock();
            let r = adopt_after_poll(h);
            h.gcode_mutex_unlock();
            match r {
                Err(e) if e.not_ported => skip_not_ported(h, &e.msg),
                Err(e) => exit_in_callback("_status_event", &e.msg),
                Ok(()) => {}
            }
        }
        prefeed_inserted(h, eventtime);
        check_refill(h, eventtime);
    }
    let s = ifs(h);
    let (auto_refill, si, rp) = (s.auto_refill, s.cfg.status_interval, s.cfg.refill_poll);
    if auto_refill && h.ifs_in_print() {
        return eventtime + kiln_motion::py::min2(si, rp);
    }
    eventtime + si
}

// IFS._adopt_after_poll
#[optimize(size)]
fn adopt_after_poll(h: &mut Host) -> Result<(), IfsError> {
    with_mutex(h, |h| {
        if ifs(h).adopt_pending && !ifs(h).busy {
            adopt_loaded(h)?;
        }
        Ok(())
    })
}

// IFS._adopt_loaded: first status after startup with nothing saved as
// loaded: the selected lane with a spool in it, the head sensor seeing
// filament, recorded as a guess
#[optimize(size)]
fn adopt_loaded(h: &mut Host) -> Result<(), IfsError> {
    let s = ifs(h);
    s.adopt_pending = false;
    let chan = s.st("chan").unwrap_or(0) as i64;
    if s.channel != 0 || chan == 0 {
        return Ok(());
    }
    if s.find_open || s.tube_blocked {
        // The selection is the last lane IFS_FIND_HEAD_SLOT tried
        log::info("ifs: no lane adopted at startup: a find of the toolhead's slot did not finish");
        return Ok(());
    }
    if !s.present().contains(&chan) {
        return Ok(());
    }
    let head = match prim::head_has_filament(h) {
        Err(e) if !e.not_ported => {
            log::info(&format!("ifs: no lane adopted at startup: {}", e.msg));
            return Ok(());
        }
        r => r?,
    };
    if head == Some(true) {
        log::info(&format!("ifs: adopted channel {chan} (filament at the toolhead at startup)"));
        if let Err(e) = h.ifs_set_channel(chan, "adopted") {
            exit_in_callback("_adopt_loaded", &e.0);
        }
        h.respond_info(
            &format!(
                "IFS: slot {chan} recorded as loaded, a guess: filament at the toolhead at startup and the IFS points at slot {chan}. Its first unload checks it; IFS_FIND_HEAD_SLOT finds the slot for sure"
            ),
            true,
        );
    }
    Ok(())
}

// IFS._prefeed_inserted and IFS._check_refill: refill.rs (package I3a)
use self::refill::{check_refill, prefeed_inserted};

// IFS._handle_ready
#[optimize(size)]
fn handle_ready(h: &mut Host) {
    // Sensors settle before ready: what they saw until now doesn't count
    let s = ifs(h);
    s.mcu_present = None;
    s.mcu_inserted = 0;
    s.adopt_pending = true;
    // A zMod-compat print that did not end in a state we saw: its map
    // mode goes back (from a callback: SAVE_VARIABLE waits for its write)
    if ifs(h).zmod_prev.is_some() && !h.ifs_in_print() {
        h.reactor.register_callback("_ready_zmod_restore [ifs]", ready_zmod_restore, kiln_reactor::NOW);
    }
    ifs(h).is_ready = true;
    led_setup(h);
    let s = ifs(h);
    if s.cfg.prefeed && (s.is_mcu_mode || s.connected) {
        h.reactor.register_callback("_ready_prefeed [ifs]", ready_prefeed, kiln_reactor::NOW);
    }
    h.reactor.register_timer("_watch_print [ifs]", Rc::new(|h: &mut Host, e| h.ifs_watch_print(e)), kiln_reactor::NOW);
}

// IFS._ready_zmod_restore
#[optimize(size)]
fn ready_zmod_restore(h: &mut Host, _eventtime: f64) {
    if ifs(h).zmod_prev.is_some()
        && !h.ifs_in_print()
        && let Err(e) = h.ifs_zmod_restore()
    {
        exit_in_callback("_ready_zmod_restore", &e.0);
    }
}

// IFS._ready_prefeed
#[optimize(size)]
fn ready_prefeed(h: &mut Host, eventtime: f64) {
    let r = with_mutex(h, |h| backend(h).query_status(h));
    match r {
        Err(e) if e.not_ported => {
            skip_not_ported(h, &e.msg);
            return;
        }
        Err(e) => {
            log::info(&format!("ifs: status at start failed: {}", e.msg));
            return;
        }
        Ok(()) => {}
    }
    prefeed_inserted(h, eventtime);
}

// ---- the status light (MCU mode) ----

/// The request queue of an output_pin object by its name
#[optimize(size)]
fn pin_queue(h: &Host, name: &str) -> Option<usize> {
    h.pkg_o.rt.borrow().pins.iter().find(|p| p.name == name).map(|p| p.q)
}

// IFS._led_setup: at klippy:ready, the light's pins (MCU mode only)
#[optimize(size)]
fn led_setup(h: &mut Host) {
    ifs(h).led_pins = None;
    if !ifs(h).is_mcu_mode {
        return;
    }
    let (Some(red), Some(green)) = (pin_queue(h, LED_RED), pin_queue(h, LED_GREEN)) else {
        log::info(&format!("ifs: no status light pins ({LED_RED}, {LED_GREEN})"));
        return;
    };
    // Both start off; the timer's first update shows the state
    let s = ifs(h);
    s.led_pins = Some([red, green]);
    s.led_sent = [Some(0.), Some(0.)];
    if s.led_enabled {
        led_start(h);
    }
}

// IFS._led_start
#[optimize(size)]
fn led_start(h: &mut Host) {
    let s = ifs(h);
    if s.led_pins.is_some() && s.led_timer.is_none() {
        let w = h.monotonic() + LED_INTERVAL;
        let t = h.reactor.register_timer("_led_event [ifs]", Rc::new(|h: &mut Host, e| led_event(h, e)), w);
        ifs(h).led_timer = Some(t);
    }
}

// IFS._led_stop
#[optimize(size)]
fn led_stop(h: &mut Host) {
    if let Some(t) = ifs(h).led_timer.take() {
        h.reactor.unregister_timer(&t);
    }
}

// IFS._led_state: (red, green) now
#[optimize(size)]
fn led_state(h: &mut Host) -> (f64, f64) {
    let s = ifs(h);
    if !s.led_enabled || !s.is_ready {
        return (0., 0.);
    }
    if s.busy || s.refill_busy {
        return (0., if s.led_blink { 1. } else { 0. });
    }
    if s.error.as_ref().is_some_and(|e| !e.is_empty()) || s.tube_blocked {
        return (1., 0.);
    }
    if s.led_sleep && !h.ifs_print_holds_printer() {
        return (0., 0.);
    }
    (0., 1.)
}

// IFS._led_show: the state to the pins that differ from the last send
#[optimize(size)]
fn led_show(h: &mut Host) {
    let Some(pins) = ifs(h).led_pins else { return };
    if h.printer.in_shutdown_state {
        return;
    }
    let (r, g) = led_state(h);
    for (i, value) in [r, g].into_iter().enumerate() {
        if ifs(h).led_sent[i] == Some(value) {
            continue;
        }
        if crate::extras::output_pin::send_async_request(h, pins[i], value, None).is_err() {
            log::error("ifs: status light update failed");
            return;
        }
        ifs(h).led_sent[i] = Some(value);
    }
}

// IFS._led_event
#[optimize(size)]
fn led_event(h: &mut Host, eventtime: f64) -> f64 {
    if h.printer.in_shutdown_state {
        ifs(h).led_timer = None;
        return kiln_reactor::NEVER;
    }
    let s = ifs(h);
    s.led_blink = !s.led_blink;
    led_show(h);
    eventtime + LED_INTERVAL
}

// ---- G-code commands ----

/// The package's commands (pkg_i.rs's I0 block)
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    h.pkg_i.ifs.as_ref()?;
    Some(match name {
        "IFS_SEND" => cmd_send(h, gcmd),
        "IFS_STATUS" => cmd_status(h, gcmd),
        "IFS_SET_CURRENT" => cmd_set_current(h, gcmd),
        "IFS_SET_CHANNEL" => cmd_set_channel(h, gcmd),
        "IFS_SET_COLOR" => cmd_set_color(h, gcmd),
        "IFS_SET_MATERIAL" => cmd_set_material(h, gcmd),
        "IFS_MATERIALS" => cmd_materials(h),
        "IFS_AUTO_REFILL" => cmd_auto_refill(h, gcmd),
        "IFS_RUNOUT" => refill::cmd_runout(h, gcmd),
        "IFS_LED" => cmd_led(h, gcmd),
        "IFS_MAP_TOOL" => cmd_map_tool(h, gcmd),
        "IFS_MAP_MODE" => cmd_map_mode(h, gcmd),
        "IFS_SET_FLUSH" => cmd_set_flush(h, gcmd),
        "IFS_TUNE_RESET" => cmd_tune_reset(h),
        _ => match TOOL_CMDS.iter().position(|c| *c == name) {
            Some(i) => cmd_tool(h, gcmd, i + UNIT_CHANNELS as usize),
            None => return None,
        },
    })
}

/// The package's status objects (pkg_i.rs's I0 block)
#[optimize(size)]
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    h.pkg_i.ifs.as_ref()?;
    match name {
        "ifs" => Some(status::get_status(h, eventtime)),
        "ifs_materials" => Some(Ok(status::materials_status(h))),
        _ => None,
    }
}

// IFS._get_channel: 1..=count
#[optimize(size)]
pub(super) fn get_channel(h: &mut Host, gcmd: &GCodeCommand, name: &str) -> Result<i64, kiln_motion::CommandError> {
    let count = ifs(h).count;
    Ok(gcmd.get_int(name, None, int_check(1, count as i128))?.unwrap() as i64)
}

/// gcmd.get_int(name, default, minval=0, maxval=self.channels[-1])
#[optimize(size)]
pub(super) fn get_slot_or_0(h: &mut Host, gcmd: &GCodeCommand, name: &str, default: Option<i128>) -> Result<i64, kiln_motion::CommandError> {
    let count = ifs(h).count;
    let d = match default {
        Some(v) => Some(Some(v)),
        None => None,
    };
    Ok(gcmd.get_int(name, d, int_check(0, count as i128))?.unwrap() as i64)
}

// IFS.cmd_IFS_SEND
#[optimize(size)]
fn cmd_send(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    if ifs(h).is_mcu_mode {
        return Err(cerr("IFS_SEND: not supported in native Klipper MCU mode"));
    }
    let raw = gcmd.get("CMD", None)?.unwrap();
    let cmd = kiln_py::strip(&raw);
    // re.match(r"^F\d+\b", cmd)
    let c: Vec<char> = cmd.chars().collect();
    let digits = c.iter().skip(1).take_while(|ch| kiln_py::text::is_re_digit(**ch)).count();
    let boundary = c.get(1 + digits).is_none_or(|ch| !(ch.is_alphanumeric() || *ch == '_'));
    if c.first() != Some(&'F') || digits == 0 || !boundary {
        return Err(cerr("IFS_SEND: CMD must start with F<n>"));
    }
    serial::send(h, cmd)
}

// IFS.cmd_IFS_STATUS: a query (no waiting for moves, no reset on failure)
#[optimize(size)]
fn cmd_status(h: &mut Host, _gcmd: &mut GCodeCommand) -> CResult {
    let s = ifs(h);
    if s.busy || (s.mutex.test() && s.st("FFS_state").is_some()) {
        if s.st("FFS_state").is_none() {
            return Err(cerr("IFS: busy, no status yet"));
        }
    } else {
        with_mutex(h, |h| backend(h).query_status(h)).map_err(|e| ifs_cerr("IFS: ", e))?;
    }
    let s = ifs(h);
    let state = s.st("FFS_state").unwrap();
    let act = s.activity().0.unwrap_or_default();
    let version = s.version.clone().unwrap_or_else(|| "None".into());
    let present: Vec<String> = s.present().iter().map(|c| c.to_string()).collect();
    let msg = format!(
        "IFS {version}: state {state} ({act}), selected {}, loaded {}, filament in [{}], inserted mask {}, stall {}",
        s.st("chan").unwrap_or(0),
        s.channel,
        present.join(", "),
        s.st("ffs_channels_insert").unwrap_or(0),
        s.st("stall_state").unwrap_or(0)
    );
    h.respond_info(&msg, true);
    Ok(())
}

// IFS.cmd_IFS_SET_CURRENT
#[optimize(size)]
fn cmd_set_current(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    if ifs(h).is_mcu_mode {
        h.respond_info("IFS: motor currents are controlled via tmc2209 in generic-flashforge-ifs.cfg", true);
        return Ok(());
    }
    serial::set_current(h, gcmd)
}

// IFS.cmd_IFS_SET_CHANNEL: CHANNEL=0 also ends a blocked tube
#[optimize(size)]
fn cmd_set_channel(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let chan = get_slot_or_0(h, gcmd, "CHANNEL", None)?;
    if chan != 0 {
        h.ifs_refuse_blocked()?;
    }
    h.ifs_set_channel(chan, "user")
}

// IFS.cmd_IFS_SET_COLOR
#[optimize(size)]
fn cmd_set_color(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let chan = get_channel(h, gcmd, "CHANNEL")?;
    let color = gcmd.get("COLOR", Some(""))?.unwrap();
    if !color.is_empty() && model::parse_color(&color).is_none() {
        return Err(cerr("IFS_SET_COLOR: COLOR must be #RRGGBB"));
    }
    ifs(h).materials[(chan - 1) as usize].color = model::format_color(&color);
    h.ifs_save_materials()
}

const TEXT_RULE: &str = "must be at most 64 printable characters, without \" ' \\ ; or % (text with spaces or # goes in double quotes)";

// IFS.cmd_IFS_SET_MATERIAL: absent = keep, empty = clear, a new TYPE
// clears the spool's details
#[optimize(size)]
fn cmd_set_material(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let slot = get_channel(h, gcmd, "SLOT")?;
    let mtype = param(gcmd, "TYPE");
    let color = param(gcmd, "COLOR");
    let temp = param(gcmd, "TEMP");
    let spool: Vec<Option<String>> = model::SPOOL_FIELDS.iter().map(|f| param(gcmd, &f.to_uppercase())).collect();
    if mtype.is_none() && color.is_none() && temp.is_none() && spool.iter().all(Option::is_none) {
        return Err(cerr("IFS_SET_MATERIAL needs TYPE=, COLOR=, TEMP=, SPOOL_ID=, VENDOR=, NAME=, FILAMENT_ID= or BED_TEMP="));
    }
    let mut m = ifs(h).materials[(slot - 1) as usize].clone();
    if let Some(t) = &mtype {
        match model::parse_material(t) {
            Ok(p) => model::set_material_type(&mut m, p),
            Err(()) => return Err(cerr(format!("IFS_SET_MATERIAL: bad TYPE '{t}'"))),
        }
    }
    if let Some(c) = &color {
        if !kiln_py::strip(c).is_empty() && model::parse_color(c).is_none() {
            return Err(cerr("IFS_SET_MATERIAL: COLOR must be RRGGBB or RGB hex"));
        }
        m.color = model::format_color(c);
    }
    if let Some(t) = &temp {
        let v = if kiln_py::strip(t).is_empty() {
            0.
        } else {
            kiln_py::parse_float(t).map_err(|_| cerr(format!("IFS_SET_MATERIAL: bad TEMP '{t}'")))?
        };
        if v != 0. && !(150. <= v && v <= 350.) {
            return Err(cerr("IFS_SET_MATERIAL: TEMP must be 150-350"));
        }
        m.temp = if v != 0. { Some(v) } else { None };
    }
    // The spool's details (1.12): stored as sent, empty = clear; with a
    // new TYPE, set after the type change cleared them
    for (i, f) in model::SPOOL_FIELDS.iter().enumerate() {
        let Some(v) = &spool[i] else { continue };
        let pv = PyVal::str(v);
        let bad = |what: String| cerr(format!("IFS_SET_MATERIAL: {} {what}", f.to_uppercase()));
        match *f {
            "spool_id" => m.spool_id = model::parse_spool_id(&pv).map_err(|_| bad("must be a whole number from 1, no leading zeros".into()))?,
            "bed_temp" => {
                m.bed_temp = model::parse_bed_temp(&pv)
                    .map_err(|_| bad(format!("must be 0-{} (whole degrees or a plain decimal, 0 clears)", model::BED_TEMP_MAX)))?
            }
            _ => {
                let t = model::parse_slot_text(&pv).map_err(|_| bad(TEXT_RULE.into()))?;
                match *f {
                    "vendor" => m.vendor = t,
                    "name" => m.name = t,
                    _ => m.filament_id = t,
                }
            }
        }
    }
    ifs(h).materials[(slot - 1) as usize] = m;
    h.ifs_save_materials()?;
    let s = ifs(h);
    let m = &s.materials[(slot - 1) as usize];
    let (t, c) = (m.mtype.clone().unwrap_or_else(|| "(no type)".into()), m.color.clone().unwrap_or_else(|| "(no colour)".into()));
    let temp = status::temp_text(s.slot_temp(slot));
    let spool = status::slot_spool_text(h, slot);
    h.respond_info(&format!("IFS: slot {slot}: {t} {c}{temp}{spool}"), true);
    Ok(())
}

// IFS.cmd_IFS_MATERIALS
#[optimize(size)]
fn cmd_materials(h: &mut Host) -> CResult {
    let mut lines = Vec::new();
    for c in ifs(h).channels() {
        let s = ifs(h);
        let m = &s.materials[(c - 1) as usize];
        let (t, col) = (m.mtype.clone().unwrap_or_else(|| "-".into()), m.color.clone().unwrap_or_else(|| "-".into()));
        let temp = status::temp_text(s.slot_temp(c));
        let loaded = if c == s.channel { " (loaded)" } else { "" };
        let spool = status::slot_spool_text(h, c);
        lines.push(format!("slot {c}: {t} {col}{temp}{spool}{loaded}"));
    }
    h.respond_info(&lines.join("\n"), true);
    Ok(())
}

// IFS.cmd_IFS_AUTO_REFILL: [ENABLE=0|1] [MATCH=exact|similar|any]
#[optimize(size)]
fn cmd_auto_refill(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let enable = gcmd.get_int("ENABLE", Some(None), int_check(0, 1))?;
    if let Some(m) = param(gcmd, "MATCH") {
        let m = kiln_py::strip(&m).to_lowercase();
        if !REFILL_MATCHES.contains(&m.as_str()) {
            return Err(cerr(format!("IFS_AUTO_REFILL: MATCH is one of {}", REFILL_MATCHES.join(", "))));
        }
        ifs(h).refill_match = m.clone();
        h.ifs_save_variable("ifs_refill_match", &PyVal::Str(m))?;
    }
    if let Some(e) = enable {
        ifs(h).auto_refill = e != 0;
        h.ifs_save_variable("ifs_auto_refill", &PyVal::Bool(e != 0))?;
        if e == 0 {
            refill::refill_disarm(h, "auto-refill switched off");
        }
    }
    let s = ifs(h);
    let pairs: Vec<String> = s
        .refill_backups()
        .iter()
        .filter(|(_, b)| !b.is_empty())
        .map(|(c, b)| format!("{c}->{}", b.iter().map(|x| x.to_string()).collect::<Vec<_>>().join(",")))
        .collect();
    let tol = if s.refill_match == "similar" { format!(" (tolerance {})", kiln_py::fmt_f(s.cfg.refill_color_tolerance, 0)) } else { String::new() };
    let msg = format!(
        "IFS: auto-refill {}, colour match {}{tol}; backups: {}",
        if s.auto_refill { "on" } else { "off" },
        s.refill_match,
        if pairs.is_empty() { "none".to_string() } else { pairs.join(" ") }
    );
    h.respond_info(&msg, true);
    Ok(())
}

// IFS.cmd_IFS_LED: [ENABLE=0|1] [SLEEP=0|1]
#[optimize(size)]
fn cmd_led(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let enable = gcmd.get_int("ENABLE", Some(None), int_check(0, 1))?;
    let sleep = gcmd.get_int("SLEEP", Some(None), int_check(0, 1))?;
    if let Some(sl) = sleep {
        // The screen went to sleep or woke up: the next update follows
        ifs(h).led_sleep = sl != 0;
        led_show(h);
    }
    if let Some(e) = enable {
        ifs(h).led_enabled = e != 0;
        h.ifs_save_variable("ifs_led", &PyVal::Bool(e != 0))?;
        if e != 0 {
            led_start(h);
        } else {
            led_stop(h);
        }
        led_show(h);
    }
    let s = ifs(h);
    let note = if !s.is_mcu_mode {
        " (it works with the IFS on Klipper firmware only)"
    } else if s.led_pins.is_none() {
        " (no status light pins in the config)"
    } else {
        ""
    };
    let msg = format!("IFS: status light {}, screen {}{note}", if s.led_enabled { "on" } else { "off" }, if s.led_sleep { "asleep" } else { "awake" });
    h.respond_info(&msg, true);
    Ok(())
}

// IFS.cmd_IFS_MAP_TOOL: TOOL= SLOT=, or RESET=1
#[optimize(size)]
fn cmd_map_tool(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    if gcmd.get_int("RESET", Some(Some(0)), Check::NONE)?.unwrap() != 0 {
        let s = ifs(h);
        s.tool_map = s.channels().collect();
        let n = s.count;
        h.respond_info(&format!("IFS: tool map reset (T0-T{} -> slots 1-{n})", n - 1), true);
        return Ok(());
    }
    let count = ifs(h).count;
    let tool = gcmd.get_int("TOOL", None, int_check(0, count as i128 - 1))?.unwrap() as usize;
    let slot = get_channel(h, gcmd, "SLOT")?;
    if slot == tool as i64 + 1 {
        // a tool's own slot is the reset map: no filament check (Kiln
        // 06adefcb)
        ifs(h).tool_map[tool] = slot;
        h.respond_info(&format!("IFS: T{tool} -> slot {slot}"), true);
        return Ok(());
    }
    let s = ifs(h);
    if s.st("silk_state").is_none() {
        return Err(cerr(format!("IFS_MAP_TOOL: no IFS reading yet, can't check slot {slot} for filament")));
    }
    if !s.present().contains(&slot) {
        return Err(cerr(format!("IFS_MAP_TOOL: slot {slot} has no filament")));
    }
    s.tool_map[tool] = slot;
    h.respond_info(&format!("IFS: T{tool} -> slot {slot}"), true);
    Ok(())
}

// IFS.cmd_IFS_MAP_MODE: fixed or loaded; ZMOD=1 (zMod-compat
// START_PRINT): put back at the print's end
#[optimize(size)]
fn cmd_map_mode(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    if let Some(mode) = param(gcmd, "MODE") {
        let mode = kiln_py::strip(&mode).to_lowercase();
        if !MAP_MODES.contains(&mode.as_str()) {
            return Err(cerr(format!("IFS_MAP_MODE: MODE is one of {}", MAP_MODES.join(", "))));
        }
        if gcmd.get_int("ZMOD", Some(Some(0)), int_check(0, 1))?.unwrap() != 0 {
            // The first zMod start of a print keeps the mode before it
            if ifs(h).zmod_prev.is_none() {
                if h.ifs_in_print() {
                    h.ifs_note_print_state(Some("printing"))?;
                }
                let prev = ifs(h).map_mode.clone();
                ifs(h).zmod_prev = Some(prev.clone());
                h.ifs_save_variable("ifs_zmod_prev", &PyVal::Str(prev))?;
            }
        } else if ifs(h).zmod_prev.is_some() {
            // A manual choice stands: the print's end does not undo it
            ifs(h).zmod_prev = None;
            h.ifs_save_variable("ifs_zmod_prev", &PyVal::None)?;
        }
        ifs(h).map_mode = mode.clone();
        h.ifs_save_variable("ifs_map_mode", &PyVal::Str(mode.clone()))?;
        if mode == "fixed" {
            let s = ifs(h);
            s.tool_map = s.channels().collect();
        } else if h.ifs_map_loaded().is_empty() {
            h.respond_info("IFS: no slot has filament; the map is applied at the next print", true);
        }
    }
    let s = ifs(h);
    let map: Vec<String> = s.tool_map.iter().map(|c| c.to_string()).collect();
    let msg = format!("IFS: map mode {}; T0-T{} -> slots {}", s.map_mode, s.count - 1, map.join(","));
    h.respond_info(&msg, true);
    Ok(())
}

// IFS._save_tuned
#[optimize(size)]
pub(super) fn save_tuned(h: &mut Host, key: &str, var: &str, value: Option<f64>) -> CResult {
    let t = &mut ifs(h).tuned;
    match key {
        "speed" => t.speed = value,
        "unload_dist" => t.unload_dist = value,
        "tube_unload" => t.tube_unload = value,
        "flush" => t.flush = value,
        _ => {
            // int(var.rsplit('_', 1)[1]): the channel after the last _
            let c: usize = var.rsplit('_').next().and_then(|n| n.parse().ok()).unwrap_or(1);
            t.load_dist[c - 1] = value;
        }
    }
    h.ifs_save_variable(var, &value.map_or(PyVal::None, PyVal::Float))
}

// IFS.cmd_IFS_SET_FLUSH: LENGTH=mm, or RESET=1
#[optimize(size)]
fn cmd_set_flush(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    if gcmd.get_int("RESET", Some(Some(0)), Check::NONE)?.unwrap() != 0 {
        save_tuned(h, "flush", "ifs_flush", None)?;
        let msg = format!("IFS: flush back to {} mm (flush_length), rounds from the colours", kiln_py::fmt_f(ifs(h).cfg.flush_length, 0));
        h.respond_info(&msg, true);
        return Ok(());
    }
    let check = Check { minval: Some(Num::F(1.)), maxval: Some(Num::F(400.)), ..Check::NONE };
    let length = gcmd.get_float("LENGTH", None, check)?.unwrap();
    save_tuned(h, "flush", "ifs_flush", Some(kiln_py::round_ndigits(length, 1)))?;
    let c = &ifs(h).cfg;
    let msg = format!(
        "IFS: swaps purge one round: push {} mm, then flush {} mm at {} mm/min",
        kiln_py::fmt_f(c.push_length, 0),
        kiln_py::fmt_f(length, 1),
        kiln_py::fmt_f(c.flush_speed, 0)
    );
    h.respond_info(&msg, true);
    Ok(())
}

// IFS.cmd_IFS_TUNE_RESET
#[optimize(size)]
fn cmd_tune_reset(h: &mut Host) -> CResult {
    // Load distances of the channels in use and of any other saved one
    let count = ifs(h).count;
    let dists: Vec<String> = (1..=MAX_CHANNELS).map(model::load_dist_var).enumerate().filter(|(i, v)| (*i as i64) < count || state::saved(h, v).is_some()).map(|(_, v)| v).collect();
    ifs(h).tuned = state::Tuned::default();
    for var in TUNE_VARS.iter().copied().chain(dists.iter().map(String::as_str)) {
        h.ifs_save_variable(var, &PyVal::None)?;
    }
    h.respond_info("IFS: tuning reset, swaps use the [ifs] values", true);
    Ok(())
}
