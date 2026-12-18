//! klipper/extras/ifs.py's serial link to Flashforge's IFS firmware (Kiln
//! v1.0.1-next c783e3df), stage 7 package I2: the text F-codes on
//! /dev/ttyS4 (`_open`, `_close`'s link part, `_handle_read`, `_write`,
//! `_request`, `_command`, `_connect_now`, `_drop_link`), the stock
//! status (F13, F21) and the commands that only talk over the link
//! (IFS_SEND, IFS_SET_CURRENT, IFS_STOP, IFS_RESET, IFS_RESET_DRIVER).
//! Kiln's bugs are kept as they are (D7).
//!
//! The port is dev::tty's `Tty` (a real fd, or the live replay's script)
//! registered with the reactor as `_handle_read`; a request waits on a
//! reactor completion and then on 50 ms pauses until the line goes quiet,
//! as the Python does. The reconnect timer, the status poll and `_close`'s
//! timers are mod.rs's (I0).

use std::rc::Rc;

use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_reactor::{Completion, FdHandle};
use kiln_serial::log;

use super::model::{self, IfsError};
use super::prim::OpError;
use super::run::{run, Fail, Opts};
use super::stock;
use super::state::ifs;
use super::Backend;
use crate::dev::tty::{Flush, OpenError, Tty};
use crate::gcode::{cerr, CResult};
use crate::printer::Host;

/// The commands I2 adds to I0's (IFS_SEND and IFS_SET_CURRENT are I0's
/// names: their link part is here)
pub const PORTED: [&str; 3] = ["IFS_STOP", "IFS_RESET", "IFS_RESET_DRIVER"];

/// ifs.REFUSALS: reply phrases that mean the command was refused
pub const REFUSALS: [&str; 5] = ["not ready", "not exist", "no channel selected", "no chan", "error"];

/// The F-codes ifs.py sends (docs/ifs-protocol.md); the operations
/// (package I3a) build theirs with these
pub mod fcode {
    /// IFS._fmt: "%g" % v
    #[optimize(size)]
    pub fn fmt(v: f64) -> String {
        kiln_template::pyfmt::fmt_g(v, 6, false, false)
    }
    /// "F10 C%d L%s S%s": feed a lane (mm, mm/min)
    #[optimize(size)]
    pub fn feed(chan: i64, length: f64, speed: f64) -> String {
        format!("F10 C{chan} L{} S{}", fmt(length), fmt(speed))
    }
    /// "F11 C%d L%s S%s": pull a lane back
    #[optimize(size)]
    pub fn retract(chan: i64, length: f64, speed: f64) -> String {
        format!("F11 C{chan} L{} S{}", fmt(length), fmt(speed))
    }
    /// F13: the status (FFS_state, silk_state, chan, ffs_channels_insert,
    /// stall_state, the drivers' GCONF)
    pub const STATUS: &str = "F13";
    /// F15: back to idle, clears a fault (0x7f)
    pub const RESET: &str = "F15";
    /// F19: the firmware version
    pub const VERSION: &str = "F19";
    /// F21: the silk and stall sensor counts
    pub const COUNTS: &str = "F21";
    /// "F23 C%d": acknowledge a newly inserted spool
    #[optimize(size)]
    pub fn ack_inserted(chan: i64) -> String {
        format!("F23 C{chan}")
    }
    /// "F24 C%d": select (home and point the switch at) a lane
    #[optimize(size)]
    pub fn select(chan: i64) -> String {
        format!("F24 C{chan}")
    }
    /// "F39 C%d": release a lane
    #[optimize(size)]
    pub fn release(chan: i64) -> String {
        format!("F39 C{chan}")
    }
    /// "F42 T%d I%d": a motor's run current (T1 feed, T2 switch)
    #[optimize(size)]
    pub fn current(motor: i64, cur: i64) -> String {
        format!("F42 T{motor} I{cur}")
    }
    /// F112: stop the feed. 3.0.7 answers "F112 ok. yes.", 3.0.6 "F112
    /// ok." (issue #72), with a fault latched "F112 ok. error."
    pub const STOP: &str = "F112";
}

/// The link's runtime fields (IFS.__init__'s fd, fd_handle, rx_buf,
/// rx_lines, rx_event); Host.pkg_i.link
#[derive(Default)]
pub struct Link {
    fd: Option<Tty>,
    fd_handle: Option<FdHandle<Host>>,
    rx_buf: Vec<u8>,
    rx_lines: Vec<String>,
    rx_event: Option<Completion<bool>>,
}

#[optimize(size)]
fn link(h: &mut Host) -> &mut Link {
    &mut h.pkg_i.link
}

/// The serial link to Flashforge's IFS firmware
pub struct SerialBackend;

impl Backend for SerialBackend {
    // IFS._connect_now: open the link, read the version (F19), then F13
    // for the channel count only (a splitter's channel_count before
    // anything uses it): the status is first read by the poll, and a bad
    // reply here is no failed connect
    #[optimize(size)]
    fn connect_now(&self, h: &mut Host) -> Result<String, IfsError> {
        open(h)?;
        super::with_mutex(h, |h| {
            let reply = request(h, fcode::VERSION)?;
            let v = reply.rsplit("version:").next().unwrap_or("");
            ifs(h).version = Some(kiln_py::text::strip_chars(v, " .").to_string());
            match request(h, fcode::STATUS) {
                Ok(r) => {
                    let st = model::parse_fields(&r);
                    h.ifs_update_channel_count(st.iter().find(|(k, _)| k == "channel_count").map(|(_, v)| *v));
                }
                Err(e) => kiln_serial::log::info(&format!("ifs: channel count at connect: {}", e.msg)),
            }
            Ok(reply)
        })
    }
    // IFS._close's link part: the fd unregistered and closed
    #[optimize(size)]
    fn close(&self, h: &mut Host) {
        if let Some(fh) = link(h).fd_handle.take() {
            h.reactor.unregister_fd(&fh);
        }
        // os.close: the Tty's drop
        link(h).fd = None;
        ifs(h).connected = false;
    }
    // IFS._query_status (serial): F13's fields
    #[optimize(size)]
    fn query_status(&self, h: &mut Host) -> Result<(), IfsError> {
        let st = model::parse_fields(&request(h, fcode::STATUS)?);
        if !st.iter().any(|(k, _)| k == "FFS_state") {
            return Err(IfsError::new("bad F13 reply", false));
        }
        let cc = st.iter().find(|(k, _)| k == "channel_count").map(|(_, v)| *v);
        ifs(h).last_status = st;
        // IFS._update_channel_count (self.last_reply is for Python
        // plugins only: not kept here)
        h.ifs_update_channel_count(cc);
        Ok(())
    }
    #[optimize(size)]
    fn request(&self, h: &mut Host, cmd: &str) -> Result<String, IfsError> {
        request(h, cmd)
    }
    // IFS._read_counts: F21's silk and stall counters, four numbers of
    // the active unit on a splitter, stored at that unit's slots (a reply
    // without them keeps the old ones)
    #[optimize(size)]
    fn poll_counts(&self, h: &mut Host) -> Result<(), IfsError> {
        let reply = request(h, fcode::COUNTS)?;
        let s = ifs(h);
        let first = (active_unit(s) * model::UNIT_CHANNELS) as usize;
        let n = model::UNIT_CHANNELS as usize;
        if let Some(v) = model::parse_counts(&reply, "silk", None) {
            s.silk[first..first + n].copy_from_slice(&v);
        }
        if let Some(v) = model::parse_counts(&reply, "stall", None) {
            s.stall[first..first + n].copy_from_slice(&v);
        }
        Ok(())
    }

    // Package I3a: the primitives' serial branches (stock.rs)
    #[optimize(size)]
    fn select(&self, h: &mut Host, chan: i64) -> Result<(), OpError> {
        stock::select(h, chan)
    }
    #[optimize(size)]
    fn release(&self, h: &mut Host, chan: i64, _phase: &str) -> Result<(), OpError> {
        stock::release(h, chan)
    }
    #[optimize(size)]
    fn clear_inserted(&self, h: &mut Host, chan: i64) -> Result<(), OpError> {
        stock::clear_inserted(h, chan)
    }
    #[optimize(size)]
    fn wait_ready(&self, h: &mut Host, timeout: f64, what: &str) -> Result<(), OpError> {
        stock::wait_ready(h, timeout, what)
    }
    #[optimize(size)]
    fn unload_start(&self, h: &mut Host, chan: i64, length: f64, speed: f64, _timeout: Option<f64>, _extrude: bool) -> Result<(), OpError> {
        stock::unload_start(h, chan, length, speed)
    }
    #[optimize(size)]
    fn feed_until_head(&self, h: &mut Host, chan: i64, length: f64, speed: f64, what: &str, start: f64) -> Result<bool, OpError> {
        stock::feed_until_head(h, chan, length, speed, what, start)
    }
    #[optimize(size)]
    fn retract_until_clear(&self, h: &mut Host, chan: i64, length: f64, speed: f64, what: &str, _extrude: bool, must_clear: bool, start: f64) -> Result<Option<f64>, OpError> {
        stock::retract_until_clear(h, chan, length, speed, what, must_clear, start)
    }
    #[optimize(size)]
    fn load(&self, h: &mut Host, chan: i64, length: f64, speed: f64) -> Result<(), OpError> {
        stock::load(h, chan, length, speed)
    }
    #[optimize(size)]
    fn push(&self, h: &mut Host, chan: i64, length: f64) -> Result<(), OpError> {
        stock::push(h, chan, length)
    }
}

// IFS._active_unit: the 0-based unit of the selected channel (F13 chan;
// a splitter sends commands without C, as F21, to that unit)
#[optimize(size)]
fn active_unit(s: &super::state::Ifs) -> i64 {
    let chan = s.st("chan").unwrap_or(0);
    if (1..=model::MAX_CHANNELS as i128).contains(&chan) { (chan as i64 - 1) / model::UNIT_CHANNELS } else { 0 }
}

// IFS._open: os.open, raw 8N1, TCIOFLUSH (dev::tty), register_fd
#[optimize(size)]
fn open(h: &mut Host) -> Result<(), IfsError> {
    let (port, baud) = {
        let c = &ifs(h).cfg;
        (c.serial_port.clone(), c.baud)
    };
    let tty = match Tty::open(&port, baud as u32, Some(Flush::Both)) {
        Ok(t) => t,
        Err(OpenError::Os(e)) => return Err(IfsError::new(kiln_serial::sys::py_oserror(&e, &port), false)),
        // kiln-host's own refusal of a real device (--allow-device)
        Err(e) => return Err(IfsError { msg: e.py_str(&port), fault: false, not_ported: true }),
    };
    let pfd = tty.poll_fd();
    link(h).fd = Some(tty);
    ifs(h).connected = true;
    if let Some(fd) = pfd {
        let fh = h.reactor.register_fd("_handle_read", fd, Rc::new(handle_read), None);
        link(h).fd_handle = Some(fh);
    }
    Ok(())
}

// IFS._drop_link: the link failed (a read or write error, end of file)
#[optimize(size)]
fn drop_link(h: &mut Host, e: &str) {
    let port = ifs(h).cfg.serial_port.clone();
    log::warning(&format!("ifs: link lost on {port}: {e}"));
    ifs(h).error = Some(format!("IFS link lost on {port}: {e}"));
    super::close(h);
    super::schedule_reconnect(h);
}

// IFS._handle_read: complete lines to rx_lines, the rest stays in rx_buf;
// any data wakes the request
#[optimize(size)]
fn handle_read(h: &mut Host, _eventtime: f64) {
    let mut buf = [0u8; 4096];
    let r = loop {
        let Some(tty) = link(h).fd.as_mut() else { return };
        match tty.read(&mut buf) {
            // os.read retries EINTR (PEP 475)
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
            r => break r,
        }
    };
    let n = match r {
        // BlockingIOError: EAGAIN, EWOULDBLOCK, EALREADY, EINPROGRESS
        Err(e) if e.kind() == std::io::ErrorKind::WouldBlock || matches!(e.raw_os_error(), Some(libc::EALREADY | libc::EINPROGRESS)) => return,
        Err(e) => return drop_link(h, &crate::extras::ad5x_weight::os_error_str(&e)),
        // Hang-up: a closed link reads as end-of-file, forever
        Ok(0) => return drop_link(h, "end of file"),
        Ok(n) => n,
    };
    let l = link(h);
    l.rx_buf.extend_from_slice(&buf[..n]);
    split_lines(&mut l.rx_buf, &mut l.rx_lines);
    if let Some(ev) = l.rx_event.take() {
        ev.complete(true);
    }
}

/// _handle_read's `*lines, self.rx_buf = self.rx_buf.split(b"\n")`:
/// each complete line decoded ("ascii", "replace") and stripped (Python's
/// str.strip), the empty ones dropped; the rest stays in rx_buf
#[optimize(size)]
fn split_lines(rx_buf: &mut Vec<u8>, rx_lines: &mut Vec<String>) {
    while let Some(i) = rx_buf.iter().position(|&b| b == b'\n') {
        let line = kiln_py::decode_ascii_replace(&rx_buf[..i]);
        let line = kiln_py::strip(&line);
        if !line.is_empty() {
            rx_lines.push(line.to_string());
        }
        rx_buf.drain(..=i);
    }
}

// IFS._write
#[optimize(size)]
fn write(h: &mut Host, cmd: &str) -> Result<(), IfsError> {
    if link(h).fd.is_none() {
        return Err(IfsError::new("IFS not connected", false));
    }
    if log::enabled(log::DEBUG) {
        log::debug(&format!("ifs: -> {cmd}"));
    }
    // (cmd + "\r\n").encode("ascii"): IFS_SEND's CMD may be anything;
    // UnicodeEncodeError is no IfsError (gcode's "Internal error")
    if let Some((pos, c)) = cmd.chars().enumerate().find(|(_, c)| !c.is_ascii()) {
        return Err(IfsError::new(
            format!(
                "{}UnicodeEncodeError: 'ascii' codec can't encode character '{}' in position {pos}: ordinal not in range(128)",
                crate::gcode::INTERNAL,
                crate::extras::ad5x_weight::escape(c)
            ),
            false,
        ));
    }
    let data = format!("{cmd}\r\n");
    // os.write's count is not checked (as the Python)
    let wr = link(h).fd.as_mut().unwrap().write(data.as_bytes());
    if let Err(e) = wr {
        let e = crate::extras::ad5x_weight::os_error_str(&e);
        drop_link(h, &e);
        return Err(IfsError::new(format!("write failed: {e}"), false));
    }
    Ok(())
}

/// rx_lines plus the line in rx_buf not ended yet (stripped, if any)
#[optimize(size)]
fn lines_now(l: &Link) -> Vec<String> {
    let pending = kiln_py::decode_ascii_replace(&l.rx_buf);
    let pending = kiln_py::strip(&pending);
    let mut lines = l.rx_lines.clone();
    if !pending.is_empty() {
        lines.push(pending.to_string());
    }
    lines
}

// IFS._request: send one command and return its reply (the caller holds
// the mutex). The reply starts with "F<n> ok"; it is complete when no
// byte came for 50 ms (the IFS ends a reply without a line ending; F21
// has \r\n only between its lines)
#[optimize(size)]
pub fn request(h: &mut Host, cmd: &str) -> Result<String, IfsError> {
    let prefix = format!("{} ok", kiln_py::split(cmd).first().copied().unwrap_or(""));
    {
        let l = link(h);
        l.rx_lines.clear();
        l.rx_buf.clear();
    }
    write(h, cmd)?;
    let end = h.monotonic() + ifs(h).cfg.reply_timeout;
    loop {
        let lines = lines_now(link(h));
        if let Some(i) = lines.iter().position(|line| line.starts_with(&prefix)) {
            loop {
                let count = |h: &mut Host| {
                    let l = link(h);
                    l.rx_buf.len() + l.rx_lines.len()
                };
                let n = count(h);
                let t = h.monotonic() + 0.05;
                h.pause(t);
                if count(h) == n {
                    break;
                }
            }
            let lines = lines_now(link(h));
            let reply = lines.get(i..).unwrap_or(&[]).join(" ");
            let l = link(h);
            l.rx_lines.clear();
            l.rx_buf.clear();
            if log::enabled(log::DEBUG) {
                log::debug(&format!("ifs: <- {reply}"));
            }
            return Ok(reply);
        }
        if h.monotonic() >= end {
            return Err(IfsError::new(format!("no reply to {cmd}"), false));
        }
        let ev = h.reactor.completion::<bool>();
        link(h).rx_event = Some(ev.clone());
        if let Err(e) = ev.wait(h, end) {
            crate::printer::not_ported_pause_pub(&e);
        }
        link(h).rx_event = None;
    }
}

/// any(r in reply.lower() for r in REFUSALS)
#[optimize(size)]
pub fn refused(reply: &str) -> bool {
    let low = reply.to_lowercase();
    REFUSALS.iter().any(|r| low.contains(r))
}

// IFS._command: a request whose refusal is an error (a fault)
#[optimize(size)]
pub fn command(h: &mut Host, cmd: &str) -> Result<String, IfsError> {
    let reply = request(h, cmd)?;
    if refused(&reply) {
        return Err(IfsError::new(format!("{cmd} refused: {reply}"), true));
    }
    Ok(reply)
}

// ---- G-code commands ----

/// The commands of I2 (pkg_i.rs's I2 block); None: not one of them
#[optimize(size)]
pub fn dispatch(h: &mut Host, name: &str, _gcmd: &mut GCodeCommand) -> Option<CResult> {
    h.pkg_i.ifs.as_ref()?;
    Some(match name {
        "IFS_STOP" => cmd_stop(h),
        "IFS_RESET" => cmd_reset(h),
        "IFS_RESET_DRIVER" => cmd_reset_driver(h),
        _ => return None,
    })
}

/// cmd_IFS_SEND after its checks: `self._run(self._request, cmd)`
#[optimize(size)]
pub fn send(h: &mut Host, cmd: &str) -> CResult {
    let reply = run(h, Opts::default(), |h| request(h, cmd).map_err(Fail::Ifs))?;
    h.respond_info(&reply, true);
    Ok(())
}

// IFS.cmd_IFS_SET_CURRENT (serial): MOTOR=feed|switch CURRENT=0-31
#[optimize(size)]
pub fn set_current(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let motor = gcmd.get("MOTOR", None)?.unwrap().to_lowercase();
    let t = match motor.as_str() {
        "feed" => 1,
        "switch" => 2,
        _ => return Err(cerr("IFS_SET_CURRENT: MOTOR must be feed or switch")),
    };
    let check = Check { minval: Some(Num::I(0)), maxval: Some(Num::I(31)), ..Check::NONE };
    let cur = gcmd.get_int("CURRENT", None, check)?.unwrap() as i64;
    let reply = run(h, Opts::default(), |h| command(h, &fcode::current(t, cur)).map_err(Fail::Ifs))?;
    h.respond_info(&reply, true);
    Ok(())
}

/// MANUAL_STEPPER STEPPER=name ENABLE=0
#[optimize(size)]
fn motor_off(h: &mut Host, name: &str) -> CResult {
    h.run_script_from_command(&format!("MANUAL_STEPPER STEPPER={name} ENABLE=0"))
}

// IFS.cmd_IFS_STOP: also ends a background pre-feed (its wait loop sees
// the flag)
#[optimize(size)]
fn cmd_stop(h: &mut Host) -> CResult {
    let s = ifs(h);
    s.stop_requested = true;
    if s.busy {
        h.respond_info("IFS: stop requested", true);
        return Ok(());
    }
    if s.is_mcu_mode {
        let feeder = s.cfg.feeder_name.clone();
        motor_off(h, &feeder)?;
        h.respond_info("IFS: stopped", true);
        return Ok(());
    }
    let reply = run(h, Opts { wait: false, ..Opts::default() }, |h| request(h, fcode::STOP).map_err(Fail::Ifs))?;
    h.respond_info(&format!("IFS: stopped ({reply})"), true);
    Ok(())
}

// IFS._reset: MCU mode both motors off (the selector homes again before
// its next move), else F15 and a fresh F13. Clears the error and
// driver_error.
#[optimize(size)]
fn reset(h: &mut Host) -> CResult {
    if ifs(h).is_mcu_mode {
        let (feeder, selector) = {
            let c = &ifs(h).cfg;
            (c.feeder_name.clone(), c.selector_name.clone())
        };
        motor_off(h, &feeder)?;
        motor_off(h, &selector)?;
        let s = ifs(h);
        s.selector_homed = false;
        s.mcu_selected = 0;
        super::run::clear_error(h);
        return Ok(());
    }
    run(h, Opts { wait: false, ..Opts::default() }, |h| {
        request(h, fcode::RESET).map_err(Fail::Ifs)?;
        // printer.ifs shows the board as it is now, not the fault the
        // last poll saw
        SerialBackend.query_status(h).map_err(Fail::Ifs)
    })
}

// IFS.cmd_IFS_RESET
#[optimize(size)]
fn cmd_reset(h: &mut Host) -> CResult {
    reset(h)?;
    if ifs(h).is_mcu_mode {
        h.respond_info("IFS: reset (motors disabled)", true);
    }
    Ok(())
}

// IFS.cmd_IFS_RESET_DRIVER
#[optimize(size)]
fn cmd_reset_driver(h: &mut Host) -> CResult {
    reset(h)?;
    h.respond_info("IFS: driver reset", true);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    // F112's replies of the two firmwares (issue #72) are no refusal; a
    // latched fault's is; the other refusals of fake_ifs.py's replies
    #[test]
    #[optimize(size)]
    fn refusals() {
        assert!(!refused("F112 ok. yes."));
        assert!(!refused("F112 ok."));
        assert!(refused("F112 ok. error."));
        assert!(refused("F10 ok. FFS not ready. "));
        assert!(refused("F10 ok. FFS channel not exist. "));
        assert!(refused("F24 ok. No channel selected. "));
        assert!(refused("F23 ok. no chan. "));
        assert!(!refused("F23 ok. chan 3. "));
        assert!(!refused("F10 ok. FFS channel 1 feeding. "));
        assert!(!refused("F42 ok.stepper_motor: 1 stepper_motor_irun: 9 "));
        // case-blind, as reply.lower()
        assert!(refused("F112 OK. ERROR."));
        assert!(refused("F13 ok. ERRor"));
    }

    // _handle_read's lines and _request's view of them (values from
    // CPython: b"...".split(b"\n"), decode("ascii", "replace").strip())
    #[test]
    #[optimize(size)]
    fn framing() {
        let mut buf = b"F21 ok. \r\n silk: 1 1 1 1 \r\n stall: 0".to_vec();
        let mut lines = Vec::new();
        split_lines(&mut buf, &mut lines);
        assert_eq!(lines, ["F21 ok.", "silk: 1 1 1 1"]);
        assert_eq!(buf, b" stall: 0");
        let l = Link { rx_buf: buf, rx_lines: lines, ..Link::default() };
        assert_eq!(lines_now(&l).join(" "), "F21 ok. silk: 1 1 1 1 stall: 0");
        // empty and blank lines dropped; \x1c-\x1f stripped as str.strip;
        // one U+FFFD per byte above 0x7f
        let mut buf = b"\n \r\n\x1f\x1cF13 ok. \xc3\xa9\x1d\nF1".to_vec();
        let mut lines = Vec::new();
        split_lines(&mut buf, &mut lines);
        assert_eq!(lines, ["F13 ok. \u{fffd}\u{fffd}"]);
        assert_eq!(buf, b"F1");
        // a pending part that strips to nothing is not a line
        let l = Link { rx_buf: b" \r".to_vec(), rx_lines: vec!["F19 ok.".into()], ..Link::default() };
        assert_eq!(lines_now(&l), ["F19 ok."]);
    }

    // the F-codes' text: "%g" of the lengths and speeds (values printed
    // by CPython's "%g" % v)
    #[test]
    #[optimize(size)]
    fn fcodes() {
        assert_eq!(fcode::feed(1, 1000., 1200.), "F10 C1 L1000 S1200");
        assert_eq!(fcode::retract(3, 60., 600.), "F11 C3 L60 S600");
        assert_eq!(fcode::feed(2, 0.5, 1e6), "F10 C2 L0.5 S1e+06");
        assert_eq!(fcode::retract(4, 1234567., 0.1 + 0.2), "F11 C4 L1.23457e+06 S0.3");
        assert_eq!(fcode::feed(1, 12.3456789, 1e-5), "F10 C1 L12.3457 S1e-05");
        assert_eq!(fcode::select(2), "F24 C2");
        assert_eq!(fcode::release(4), "F39 C4");
        assert_eq!(fcode::ack_inserted(1), "F23 C1");
        assert_eq!(fcode::current(2, 31), "F42 T2 I31");
    }
}
