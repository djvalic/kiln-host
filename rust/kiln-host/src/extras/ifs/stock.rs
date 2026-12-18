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

// IFS._wait_ready (serial): F13 every poll_interval until the IFS is
// ready
#[optimize(size)]
pub fn wait_ready(h: &mut Host, timeout: f64, what: &str) -> Result<(), OpError> {
    let end = h.monotonic() + timeout;
    loop {
        prim::check_stop(h, what)?;
        if query(h)? == STATE_READY as i128 {
            return Ok(());
        }
        let now = h.monotonic();
        if now >= end {
            return Err(timeout_error(h, what).into());
        }
        let p = ifs(h).cfg.poll_interval;
        h.pause(now + p);
    }
}

// IFS._select (serial)
#[optimize(size)]
pub fn select(h: &mut Host, chan: i64) -> Result<(), OpError> {
    prim::track(h, Some("selecting"), Some("selecting"), Some(chan));
    command(h, &fcode::select(chan))?;
    let t = ifs(h).cfg.select_timeout;
    wait_ready(h, t, &format!("select channel {chan}"))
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
            wait_loaded(h, chan)
        })();
        match r {
            Ok(()) => return Ok(()),
            Err(e) if e.ifs().is_some() && !e.not_ported() => {
                if attempt >= retries {
                    return Err(e);
                }
                // Stock recovery: reset, back the strand off, try again
                log::info(&format!("ifs: load retry after: {}", e.ifs().unwrap().msg));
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
