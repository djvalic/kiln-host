//! klipper/extras/ifs.py (Kiln v1.0.1-next c783e3df), stage 7 package
//! I3a: the stock-firmware branches of the primitives (F24 select, F39
//! release, F23 acknowledge, F10 feed, F11 pull back, F112 stop, F15
//! reset) with their waits on F13 (`_wait_ready`, `_wait_loaded`,
//! `_timeout_error`). SerialBackend (serial.rs) hands each primitive's
//! serial part here; prim.rs runs the common part first, as the Python's
//! primitives do before `if self.is_mcu_mode:`. Kiln's bugs kept (D7).

use kiln_motion::py::min2;
use kiln_serial::log;

use super::model::{IfsError, STATE_FAULT, STATE_HOMING, STATE_READY};
use super::prim::{self, fmt, OpError};
use super::serial::{self, fcode, SerialBackend};
use super::state::ifs;
use super::Backend;
use crate::printer::Host;

/// st['FFS_state'] and st.get('stall_state', 0) of the last F13
#[optimize(size)]
pub(super) fn state_stall(h: &mut Host) -> (i128, i128) {
    let s = ifs(h);
    (s.st("FFS_state").unwrap_or(0), s.st("stall_state").unwrap_or(0))
}

/// self._query_status() (F13): st['FFS_state']
#[optimize(size)]
pub(super) fn query(h: &mut Host) -> Result<i128, OpError> {
    SerialBackend.query_status(h)?;
    Ok(state_stall(h).0)
}

// IFS._timeout_error
#[optimize(size)]
pub fn timeout_error(h: &mut Host, what: &str) -> IfsError {
    let (state, stall) = state_stall(h);
    if state == STATE_HOMING as i128 {
        return IfsError::new(format!("{what}: IFS homing error (E0114)"), true);
    }
    IfsError::new(format!("{what} timed out (state {state}, stall {stall})"), true)
}

/// "%s faulted (stall %d)"
#[optimize(size)]
fn faulted(h: &mut Host, what: &str) -> OpError {
    let stall = state_stall(h).1;
    IfsError::new(format!("{what} faulted (stall {stall})"), true).into()
}

/// self._command(cmd)
#[optimize(size)]
pub(super) fn command(h: &mut Host, cmd: &str) -> Result<(), OpError> {
    serial::command(h, cmd)?;
    Ok(())
}

/// self._request(cmd)
#[optimize(size)]
pub(super) fn request(h: &mut Host, cmd: &str) -> Result<(), OpError> {
    serial::request(h, cmd)?;
    Ok(())
}

/// IFS._fault_error's text: "%s: IFS fault%s (stall %d)", the slot
/// step_channel or st['chan'] (none: no " on slot")
#[optimize(size)]
pub(super) fn fault_text(what: &str, step_channel: i64, chan: i128, stall: i128) -> String {
    // self.step_channel or st.get('chan') or 0
    let slot = if step_channel != 0 { step_channel as i128 } else { chan };
    let at = if slot != 0 { format!(" on slot {slot}") } else { String::new() };
    format!("{what}: IFS fault{at} (stall {stall})")
}

/// IFS._note_load_retry's console text (Kiln 58d469d7): "IFS: loading
/// slot %d failed (%s); backing off and trying again (%d of %d)"
#[optimize(size)]
pub(super) fn load_retry_text(chan: i64, why: &str, attempt: i64, retries: i64) -> String {
    format!("IFS: loading slot {chan} failed ({why}); backing off and trying again ({} of {retries})", attempt + 1)
}

/// IFS._note_load_retry: a load attempt failed and another follows: the
/// log line, then the same on the console (Kiln 58d469d7)
#[optimize(size)]
pub(super) fn note_load_retry(h: &mut Host, chan: i64, why: &str, attempt: i64) {
    log::info(&format!("ifs: load retry after: {why}"));
    let msg = load_retry_text(chan, why, attempt, ifs(h).cfg.load_retries);
    h.respond_info(&msg, true);
}

/// IFS._fault_error: the IFS reads its fault state (127) where it should
/// be ready (IfsFault, Kiln 4966a53e)
#[optimize(size)]
pub fn fault_error(h: &mut Host, what: &str) -> OpError {
    let (_, stall) = state_stall(h);
    let s = ifs(h);
    let msg = fault_text(what, s.step_channel, s.st("chan").unwrap_or(0), stall);
    OpError::Fault(IfsError::new(msg, true))
}

/// What _wait_ready does with one F13 state
#[derive(Debug, PartialEq)]
pub(super) enum Ready {
    Ready,
    /// IfsFault at once
    Fault,
    /// the timeout, else poll again
    Wait,
}

/// _wait_ready's test of one status: a fault fails at once except on the
/// wait right after an F15 (after_reset), where it is the one F15 clears
#[optimize(size)]
pub(super) fn ready_step(state: i128, after_reset: bool) -> Ready {
    if state == STATE_READY as i128 {
        Ready::Ready
    } else if state == STATE_FAULT as i128 && !after_reset {
        Ready::Fault
    } else {
        Ready::Wait
    }
}

// IFS._wait_ready (serial): F13 every poll_interval until the IFS is
// ready
#[optimize(size)]
pub fn wait_ready(h: &mut Host, timeout: f64, what: &str) -> Result<(), OpError> {
    wait_ready_ex(h, timeout, what, false)
}

// IFS._wait_ready(timeout, what, after_reset): a fault (state 127) fails
// at once, but not on the wait right after an F15 (after_reset), where
// only the timeout ends it (issue #133)
#[optimize(size)]
pub fn wait_ready_ex(h: &mut Host, timeout: f64, what: &str, after_reset: bool) -> Result<(), OpError> {
    let end = h.monotonic() + timeout;
    loop {
        prim::check_stop(h, what)?;
        match ready_step(query(h)?, after_reset) {
            Ready::Ready => return Ok(()),
            Ready::Fault => return Err(fault_error(h, what)),
            Ready::Wait => {}
        }
        let now = h.monotonic();
        if now >= end {
            return Err(timeout_error(h, what).into());
        }
        let p = ifs(h).cfg.poll_interval;
        h.pause(now + p);
    }
}

/// The select's steps on the link (Host; a recording stand-in in the
/// tests)
pub(super) trait SelectLink {
    /// self._track("selecting", "selecting", chan)
    fn track(&mut self, chan: i64);
    /// self._command(cmd)
    fn command(&mut self, cmd: &str) -> Result<(), OpError>;
    /// self._request(cmd)
    fn request(&mut self, cmd: &str) -> Result<(), OpError>;
    /// self._wait_ready(self.select_timeout, what, after_reset)
    fn wait(&mut self, what: &str, after_reset: bool) -> Result<(), OpError>;
    /// logging.info(msg)
    fn info(&mut self, msg: &str);
}

impl SelectLink for Host {
    #[optimize(size)]
    fn track(&mut self, chan: i64) {
        prim::track(self, Some("selecting"), Some("selecting"), Some(chan));
    }
    #[optimize(size)]
    fn command(&mut self, cmd: &str) -> Result<(), OpError> {
        command(self, cmd)
    }
    #[optimize(size)]
    fn request(&mut self, cmd: &str) -> Result<(), OpError> {
        request(self, cmd)
    }
    #[optimize(size)]
    fn wait(&mut self, what: &str, after_reset: bool) -> Result<(), OpError> {
        let t = ifs(self).cfg.select_timeout;
        wait_ready_ex(self, t, what, after_reset)
    }
    #[optimize(size)]
    fn info(&mut self, msg: &str) {
        log::info(msg);
    }
}

// IFS._select (serial): a select that faults gets F15 and one more try
// (the selector only moves, nothing is fed); a second fault is the error
#[optimize(size)]
pub(super) fn select_on<L: SelectLink>(l: &mut L, chan: i64) -> Result<(), OpError> {
    l.track(chan);
    let what = format!("select channel {chan}");
    l.command(&fcode::select(chan))?;
    match l.wait(&what, false) {
        Err(OpError::Fault(e)) => {
            l.info(&format!("ifs: {}, F15 and one more try", e.msg));
            l.request(fcode::RESET)?;
            l.wait(&what, true)?;
            l.track(chan);
            l.command(&fcode::select(chan))?;
            l.wait(&what, false)
        }
        r => r,
    }
}

// IFS._select (serial)
#[optimize(size)]
pub fn select(h: &mut Host, chan: i64) -> Result<(), OpError> {
    select_on(h, chan)
}

// IFS._release (serial), after its _track
#[optimize(size)]
pub fn release(h: &mut Host, chan: i64) -> Result<(), OpError> {
    command(h, &fcode::release(chan))?;
    let t = ifs(h).cfg.release_timeout;
    wait_ready(h, t, &format!("release channel {chan}"))
}

// IFS._clear_inserted (serial): stock sends this after every purge
#[optimize(size)]
pub fn clear_inserted(h: &mut Host, chan: i64) -> Result<(), OpError> {
    command(h, &fcode::ack_inserted(chan))
}

// IFS._unload_start (serial), after its _track: F11
#[optimize(size)]
pub fn unload_start(h: &mut Host, chan: i64, length: f64, speed: f64) -> Result<(), OpError> {
    let cmd = ifs(h).retract_cmd(chan, length, speed);
    command(h, &cmd)
}

// IFS._feed_until_head (serial): F10, the head sensor watched every
// sensor_poll, F13 every poll_interval; F112 as soon as the sensor sees
// filament
#[optimize(size)]
pub fn feed_until_head(h: &mut Host, chan: i64, length: f64, speed: f64, what: &str, start: f64) -> Result<bool, OpError> {
    let cmd = ifs(h).feed_cmd(chan, length, speed);
    command(h, &cmd)?;
    ifs(h).load_fed = true;
    let (lt, pi, sp, st) = {
        let c = &ifs(h).cfg;
        (c.load_timeout, c.poll_interval, c.sensor_poll, c.select_timeout)
    };
    let end = start + lt;
    let mut next_query = start;
    loop {
        prim::check_stop(h, what)?;
        let now = h.monotonic();
        ifs(h).last_feed = min2(length, (now - start) * speed / 60.);
        if prim::head_has_filament(h)? == Some(true) {
            command(h, fcode::STOP)?;
            wait_ready(h, st, what)?;
            return Ok(true);
        }
        if now >= next_query {
            let state = query(h)?;
            if state == STATE_FAULT as i128 {
                return Err(faulted(h, what));
            }
            if state == STATE_READY as i128 && now > start {
                ifs(h).last_feed = length;
                return Ok(false);
            }
            if now >= end {
                return Err(timeout_error(h, what).into());
            }
            next_query = now + pi;
        }
        h.pause(now + sp);
    }
}

// IFS._retract_until_clear (serial): F11 until the head sensor clears
// (then F112); the mm retracted (time x speed)
#[allow(clippy::too_many_arguments)]
#[optimize(size)]
pub fn retract_until_clear(h: &mut Host, chan: i64, length: f64, speed: f64, what: &str, must_clear: bool, start: f64) -> Result<Option<f64>, OpError> {
    prim::unload_start(h, chan, length, speed, None, false)?;
    let (ut, pi, sp) = {
        let c = &ifs(h).cfg;
        (c.unload_timeout, c.poll_interval, c.sensor_poll)
    };
    let end = start + ut;
    let mut next_query = start;
    loop {
        prim::check_stop(h, what)?;
        let now = h.monotonic();
        if prim::head_has_filament(h)? == Some(false) {
            request(h, fcode::STOP)?;
            wait_ready(h, ut, what)?;
            return Ok(Some(min2(length, (now - start) * speed / 60.)));
        }
        if now >= next_query {
            let state = query(h)?;
            if state == STATE_FAULT as i128 {
                return Err(faulted(h, what));
            }
            if state == STATE_READY as i128 && now > start {
                if prim::head_has_filament(h)? == Some(true) {
                    if !must_clear {
                        return Ok(None);
                    }
                    return Err(OpError::HeadNotClear(IfsError::new(format!("{what}: filament still in the toolhead"), true)));
                }
                return Ok(Some(length));
            }
            if now >= end {
                return Err(timeout_error(h, what).into());
            }
            next_query = now + pi;
        }
        h.pause(now + sp);
    }
}

// IFS._wait_loaded: the load reaching the toolhead, then F112 and ready
#[optimize(size)]
fn wait_loaded(h: &mut Host, chan: i64) -> Result<(), OpError> {
    let what = format!("load channel {chan}");
    let (lt, pi, st) = {
        let c = &ifs(h).cfg;
        (c.load_timeout, c.poll_interval, c.select_timeout)
    };
    let end = h.monotonic() + lt;
    loop {
        prim::check_stop(h, &what)?;
        let state = query(h)?;
        let head = prim::head_has_filament(h)?;
        if head == Some(true) {
            break;
        }
        if state == STATE_FAULT as i128 {
            return Err(faulted(h, &what));
        }
        if state == STATE_READY as i128 {
            if head.is_none() {
                break;
            }
            return Err(IfsError::new(format!("{what}: filament did not reach the toolhead"), true).into());
        }
        let now = h.monotonic();
        if now >= end {
            return Err(timeout_error(h, &what).into());
        }
        h.pause(now + pi);
    }
    // Stop the feed: only a refusal ("F112 ok. error.") counts as one
    command(h, fcode::STOP)?;
    wait_ready(h, st, &what)
}

// IFS._load (serial) after the toolhead check: F10, _wait_loaded; a
// failed attempt resets (F15) and backs the strand off (F11)
#[optimize(size)]
pub fn load(h: &mut Host, chan: i64, length: f64, speed: f64) -> Result<(), OpError> {
    let retries = ifs(h).cfg.load_retries;
    let mut attempt = 0;
    while attempt <= retries {
        prim::track(h, Some("feeding"), Some("loading"), Some(chan));
        let r = (|| -> Result<(), OpError> {
            if prim::fast_load(h, chan)? {
                return Ok(());
            }
            let cmd = ifs(h).feed_cmd(chan, length, speed);
            command(h, &cmd)?;
            ifs(h).load_fed = true;
            wait_loaded(h, chan)
        })();
        match r {
            Ok(()) => return Ok(()),
            Err(e) if e.ifs().is_some() && !e.not_ported() => {
                if attempt >= retries {
                    return Err(e);
                }
                // Stock recovery: reset, back the strand off, try again
                note_load_retry(h, chan, &e.ifs().unwrap().msg, attempt);
                prim::track(h, Some("unloading"), Some("unloading"), Some(chan));
                request(h, fcode::RESET)?;
                let (b, u, ut) = {
                    let c = &ifs(h).cfg;
                    (c.backoff_length, c.unload_speed, c.unload_timeout)
                };
                let cmd = ifs(h).retract_cmd(chan, b, u);
                command(h, &cmd)?;
                wait_ready(h, ut, &format!("back off channel {chan}"))?;
            }
            Err(e) => return Err(e),
        }
        attempt += 1;
    }
    Ok(())
}

// IFS._push (serial), after its _track: the extruder move queued first,
// then F10 with it; F112 after (stock stops the feed after the push)
#[optimize(size)]
pub fn push(h: &mut Host, chan: i64, length: f64) -> Result<(), OpError> {
    let (ps, lt) = {
        let c = &ifs(h).cfg;
        (c.push_speed, c.load_timeout)
    };
    prim::run(h, &format!("M83\nG1 E{} F{}", fmt(length), fmt(ps)))?;
    let cmd = ifs(h).feed_cmd(chan, length, ps);
    command(h, &cmd)?;
    kiln_motion::toolhead::wait_moves(h);
    wait_ready(h, lt, &format!("purge push channel {chan}"))?;
    request(h, fcode::STOP)
}

#[cfg(test)]
mod tests {
    use super::*;

    // test_ifs.py "#133: select fault twice: 'IFS fault on slot 2' at
    // once": IFS._fault_error's text, the slot step_channel or the status's
    // chan, none without either
    #[test]
    #[optimize(size)]
    fn fault_text_as_python() {
        assert_eq!(fault_text("select channel 2", 2, 4, 2), "select channel 2: IFS fault on slot 2 (stall 2)");
        assert_eq!(fault_text("release channel 3", 0, 3, 0), "release channel 3: IFS fault on slot 3 (stall 0)");
        assert_eq!(fault_text("eject channel 1", 0, 0, 8), "eject channel 1: IFS fault (stall 8)");
    }

    // _note_load_retry's console line: attempt counted from 1, of
    // load_retries (Kiln 58d469d7)
    #[test]
    #[optimize(size)]
    fn load_retry_text_as_python() {
        assert_eq!(load_retry_text(2, "load channel 2: timed out", 0, 3),
                   "IFS: loading slot 2 failed (load channel 2: timed out); backing off and trying again (1 of 3)");
        assert_eq!(load_retry_text(4, "x", 2, 3), "IFS: loading slot 4 failed (x); backing off and trying again (3 of 3)");
    }

    // _wait_ready: ready ends it, a fault fails at once, except right after
    // F15 (after_reset); any other state waits
    #[test]
    #[optimize(size)]
    fn ready_step_as_python() {
        assert_eq!(ready_step(STATE_READY as i128, false), Ready::Ready);
        assert_eq!(ready_step(STATE_READY as i128, true), Ready::Ready);
        assert_eq!(ready_step(STATE_FAULT as i128, false), Ready::Fault);
        assert_eq!(ready_step(STATE_FAULT as i128, true), Ready::Wait);
        assert_eq!(ready_step(STATE_HOMING as i128, false), Ready::Wait);
        assert_eq!(ready_step(10, false), Ready::Wait);
    }

    /// A select's link: each wait's answer in turn, what was sent
    struct Link {
        waits: Vec<Result<(), OpError>>,
        log: Vec<String>,
    }

    impl SelectLink for Link {
        #[optimize(size)]
        fn track(&mut self, chan: i64) {
            self.log.push(format!("track {chan}"));
        }
        #[optimize(size)]
        fn command(&mut self, cmd: &str) -> Result<(), OpError> {
            self.log.push(format!("command {cmd}"));
            Ok(())
        }
        #[optimize(size)]
        fn request(&mut self, cmd: &str) -> Result<(), OpError> {
            self.log.push(format!("request {cmd}"));
            Ok(())
        }
        #[optimize(size)]
        fn wait(&mut self, what: &str, after_reset: bool) -> Result<(), OpError> {
            self.log.push(format!("wait {what} {after_reset}"));
            self.waits.remove(0)
        }
        #[optimize(size)]
        fn info(&mut self, msg: &str) {
            self.log.push(format!("info {msg}"));
        }
    }

    #[optimize(size)]
    fn fault(slot: i64) -> Result<(), OpError> {
        Err(OpError::Fault(IfsError::new(fault_text(&format!("select channel {slot}"), slot, 0, 2), true)))
    }

    #[optimize(size)]
    fn select_with(waits: Vec<Result<(), OpError>>) -> (Result<(), OpError>, Vec<String>) {
        let mut l = Link { waits, log: Vec::new() };
        let r = select_on(&mut l, 2);
        assert!(l.waits.is_empty(), "waits left: {:?}", l.log);
        (r, l.log)
    }

    // test_ifs.py "#133: select fault once: F15, F24 again, selected" and
    // "select fault twice": F24, a fault, F15 and its wait (after_reset),
    // F24 again; a second fault is the error; a timeout or a plain IfsError
    // is not retried
    #[test]
    #[optimize(size)]
    fn select_retry_as_python() {
        let (r, log) = select_with(vec![Ok(())]);
        assert!(r.is_ok());
        assert_eq!(log, ["track 2", "command F24 C2", "wait select channel 2 false"]);
        let (r, log) = select_with(vec![fault(2), Ok(()), Ok(())]);
        assert!(r.is_ok());
        assert_eq!(
            log,
            [
                "track 2",
                "command F24 C2",
                "wait select channel 2 false",
                "info ifs: select channel 2: IFS fault on slot 2 (stall 2), F15 and one more try",
                "request F15",
                "wait select channel 2 true",
                "track 2",
                "command F24 C2",
                "wait select channel 2 false",
            ]
        );
        let (r, log) = select_with(vec![fault(2), Ok(()), fault(2)]);
        match r {
            Err(OpError::Fault(e)) => assert_eq!(e.msg, "select channel 2: IFS fault on slot 2 (stall 2)"),
            other => panic!("{other:?}"),
        }
        assert_eq!(log.iter().filter(|l| *l == "command F24 C2").count(), 2);
        let timeout = || Err(OpError::Ifs(IfsError::new("select channel 2 timed out (state 1, stall 0)", true)));
        let (r, log) = select_with(vec![timeout()]);
        assert!(matches!(r, Err(OpError::Ifs(_))));
        assert_eq!(log.len(), 3);
        // the wait after F15 failing ends it (no third F24)
        let (r, log) = select_with(vec![fault(2), timeout()]);
        assert!(matches!(r, Err(OpError::Ifs(_))));
        assert_eq!(log.last().map(String::as_str), Some("wait select channel 2 true"));
    }
}
