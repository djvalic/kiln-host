//! klipper/extras/ifs.py (Kiln v1.0.1-next c783e3df), stage 7 package
//! I1: the primitives' common parts (each calls the [`Backend`] of the
//! mode for the part that differs: mcu.rs is MCU mode's, the serial link's
//! is package I2's), the toolhead sensor, and the commands that move the
//! IFS one step at a time (IFS_SELECT, IFS_FEED, IFS_RETRACT,
//! IFS_RELEASE) through I2's `_run` (run.rs; IFS_STOP, IFS_RESET and
//! IFS_RESET_DRIVER are I2's, serial.rs, both modes). The operations
//! (load, unload, swap, eject, pre-feed, refill, prime, purge) are package
//! I3a's.

use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::CommandError;

use super::backend;
use super::model::IfsError;
use super::state::ifs;
use super::run::{self, Fail, Opts};
use crate::gcode::CResult;
use crate::printer::Host;

/// The commands package I1 ports
pub const PORTED: [&str; 4] = ["IFS_SELECT", "IFS_FEED", "IFS_RETRACT", "IFS_RELEASE"];

/// What a primitive raises: ifs.IfsError, its subclasses HeadNotClear,
/// SlotEmpty and IfsFault (a caller catches them by type), or anything else (a
/// G-code error of a command it ran, or an internal error: `except
/// Exception`)
#[derive(Debug)]
pub enum OpError {
    Ifs(IfsError),
    HeadNotClear(IfsError),
    SlotEmpty(IfsError),
    /// ifs.IfsFault: the fault state (127) read where the IFS should be
    /// ready (Kiln 4966a53e)
    Fault(IfsError),
    Gcode(CommandError),
}

impl From<IfsError> for OpError {
    #[optimize(size)]
    fn from(e: IfsError) -> OpError {
        OpError::Ifs(e)
    }
}

impl From<CommandError> for OpError {
    #[optimize(size)]
    fn from(e: CommandError) -> OpError {
        OpError::Gcode(e)
    }
}

impl OpError {
    /// The IfsError (`except IfsError` catches it), None for the others
    #[optimize(size)]
    pub fn ifs(&self) -> Option<&IfsError> {
        match self {
            OpError::Ifs(e) | OpError::HeadNotClear(e) | OpError::SlotEmpty(e) | OpError::Fault(e) => Some(e),
            OpError::Gcode(_) => None,
        }
    }
    /// The IfsError to change (`e.args = ...`), None for the others
    #[optimize(size)]
    pub fn ifs_mut(&mut self) -> Option<&mut IfsError> {
        match self {
            OpError::Ifs(e) | OpError::HeadNotClear(e) | OpError::SlotEmpty(e) | OpError::Fault(e) => Some(e),
            OpError::Gcode(_) => None,
        }
    }
    /// A path kiln-host doesn't run yet (a later package's)
    #[optimize(size)]
    pub fn not_ported(&self) -> bool {
        self.ifs().is_some_and(|e| e.not_ported)
    }
}

/// The serial link's primitives (package I2)
pub const SERIAL_NP: &str = "kiln-host: the IFS serial link (package I2) is not ported yet";

#[optimize(size)]
pub fn serial_np() -> OpError {
    OpError::Ifs(IfsError::not_ported("the IFS serial link (package I2)"))
}

/// gcode.run_script_from_command(script)
#[optimize(size)]
pub fn run(h: &mut Host, script: &str) -> Result<(), OpError> {
    h.run_script_from_command(script).map_err(OpError::Gcode)
}

/// IFS._fmt: "%g" % v
pub use super::serial::fcode::fmt;

#[optimize(size)]
fn int_check(min: i128, max: i128) -> Check {
    Check { minval: Some(Num::I(min)), maxval: Some(Num::I(max)), ..Check::NONE }
}

// IFS._get_channel (mod.rs)
#[optimize(size)]
fn get_channel(h: &mut Host, gcmd: &GCodeCommand) -> Result<i64, CommandError> {
    super::get_channel(h, gcmd, "CHANNEL")
}

// IFS._check_stop
#[optimize(size)]
pub fn check_stop(h: &mut Host, what: &str) -> Result<(), OpError> {
    if ifs(h).stop_requested {
        return Err(IfsError::new(format!("{what} stopped by IFS_STOP"), false).into());
    }
    Ok(())
}

// IFS._track: the step starting now; None keeps that value
#[optimize(size)]
pub fn track(h: &mut Host, phase: Option<&str>, activity: Option<&str>, chan: Option<i64>) {
    let s = ifs(h);
    if let Some(p) = phase {
        s.phase = p.to_string();
    }
    if let Some(a) = activity {
        s.step_activity = Some(a.to_string());
    }
    if let Some(c) = chan {
        s.step_channel = c;
    }
}

/// The head_sensor's MCU_adc: qa.adc.get(self.head_sensor); None when
/// query_adc has no such name
#[optimize(size)]
fn head_adc(h: &mut Host, name: &str) -> Option<Result<std::rc::Rc<crate::mcu_pins::McuAdc>, IfsError>> {
    if !super::super::query_adc::adc_names(h).iter().any(|n| n == name) {
        return None;
    }
    Some(h.query_adc(name).ok_or_else(|| IfsError::not_ported(&format!("the IFS head_sensor '{name}' (an ADC kiln-host has no object for)"))))
}

// IFS._head_has_filament: the toolhead sensor (a query_adc object); None
// without head_sensor
#[optimize(size)]
pub fn head_has_filament(h: &mut Host) -> Result<Option<bool>, IfsError> {
    let Some(name) = ifs(h).cfg.head_sensor.clone() else {
        return Ok(None);
    };
    let Some(adc) = head_adc(h, &name) else {
        return Err(IfsError::new(format!("head_sensor '{name}' is not a query_adc object"), false));
    };
    let value = adc?.get_last_value().1;
    let c = &ifs(h).cfg;
    Ok(Some(value <= c.head_below || value >= c.head_above))
}

// IFS.head_state: for callers that must not guess; None without
// head_sensor or before its first report
#[optimize(size)]
pub fn head_state(h: &mut Host) -> Result<Option<bool>, IfsError> {
    let Some(name) = ifs(h).cfg.head_sensor.clone() else {
        return Ok(None);
    };
    let Some(adc) = head_adc(h, &name) else {
        return Ok(None);
    };
    let (t, value) = adc?.get_last_value();
    if t == 0. {
        return Ok(None);
    }
    let c = &ifs(h).cfg;
    Ok(Some(value <= c.head_below || value >= c.head_above))
}

// ---- the primitives (caller holds the mutex) ----

// IFS._select
#[optimize(size)]
pub fn select(h: &mut Host, chan: i64) -> Result<(), OpError> {
    backend(h).select(h, chan)
}

// IFS._release: the selector moves; the phase stays (a purge round's
// release is part of the purge)
#[optimize(size)]
pub fn release(h: &mut Host, chan: i64) -> Result<(), OpError> {
    let phase = {
        let p = &ifs(h).phase;
        if p.is_empty() { "selecting".to_string() } else { p.clone() }
    };
    track(h, Some(&phase), Some("selecting"), Some(chan));
    backend(h).release(h, chan, &phase)
}

// IFS._clear_inserted
#[optimize(size)]
pub fn clear_inserted(h: &mut Host, chan: i64) -> Result<(), OpError> {
    backend(h).clear_inserted(h, chan)
}

// IFS._wait_ready
#[optimize(size)]
pub fn wait_ready(h: &mut Host, timeout: f64, what: &str) -> Result<(), OpError> {
    backend(h).wait_ready(h, timeout, what)
}

// IFS._unload_start: timeout MCU mode's limit of the move (None:
// unload_timeout); extrude: MCU mode, the extruder retracts with it
#[optimize(size)]
pub fn unload_start(h: &mut Host, chan: i64, length: f64, speed: f64, timeout: Option<f64>, extrude: bool) -> Result<(), OpError> {
    track(h, Some("unloading"), Some("unloading"), Some(chan));
    backend(h).unload_start(h, chan, length, speed, timeout, extrude)
}

// IFS._feed_until_head: true when the head sensor saw the filament;
// self.last_feed the mm fed
#[optimize(size)]
pub fn feed_until_head(h: &mut Host, chan: i64, length: f64, speed: f64, what: &str) -> Result<bool, OpError> {
    track(h, Some("feeding"), Some("loading"), Some(chan));
    let start = h.monotonic();
    ifs(h).last_feed = 0.;
    backend(h).feed_until_head(h, chan, length, speed, what, start)
}

// IFS._retract_until_clear: the mm retracted until the head sensor
// cleared (must_clear False: None when it never did)
#[optimize(size)]
pub fn retract_until_clear(h: &mut Host, chan: i64, length: f64, speed: f64, what: &str, extrude: bool, must_clear: bool) -> Result<Option<f64>, OpError> {
    track(h, Some("unloading"), Some("unloading"), Some(chan));
    let start = h.monotonic();
    backend(h).retract_until_clear(h, chan, length, speed, what, extrude, must_clear, start)
}

// IFS._fast_load: the tuned load's fast part; true if the filament
// already reached the sensor
#[optimize(size)]
pub fn fast_load(h: &mut Host, chan: i64) -> Result<bool, OpError> {
    let s = ifs(h);
    let dist = s.tuned.load_dist[(chan - 1) as usize];
    // self.tuned['speed'] or self.load_speed
    let speed = s.tuned.speed.filter(|v| *v != 0.).unwrap_or(s.cfg.load_speed);
    let Some(dist) = dist.filter(|d| *d != 0.) else { return Ok(false) };
    if s.cfg.head_sensor.is_none() {
        return Ok(false);
    }
    let length = dist - kiln_motion::py::max2(s.cfg.tune_load_margin, 0.15 * dist);
    if length <= 0. || speed <= s.cfg.load_speed {
        return Ok(false);
    }
    feed_until_head(h, chan, length, speed, &format!("fast load channel {chan}"))
}

/// IFS.NO_HEAD_MCU
pub const NO_HEAD_MCU: &str =
    "on Klipper firmware the IFS can't load without the toolhead sensor (head_sensor in [ifs], set in ifs.cfg): nothing else stops the feeder at the toolhead";

// IFS._refuse_no_head_mcu: MCU mode without head_sensor refuses a load
// before anything moves (Kiln 3a9e7a1a)
#[optimize(size)]
pub fn refuse_no_head_mcu(h: &mut Host) -> CResult {
    let s = ifs(h);
    if s.is_mcu_mode && s.cfg.head_sensor.is_none() {
        return Err(crate::gcode::cerr(format!("IFS: {NO_HEAD_MCU}")));
    }
    Ok(())
}

// IFS._release_after_error: release a lane after a failed operation;
// stock firmware: F15 first, the fault latched until then refuses F39
// (Kiln d6b65371). The wait after F15 is after_reset: the fault it
// clears may still be read (Kiln 4966a53e)
#[optimize(size)]
pub fn release_after_error(h: &mut Host, chan: i64) -> Result<(), OpError> {
    if !ifs(h).is_mcu_mode {
        super::serial::request(h, super::serial::fcode::RESET)?;
        let t = ifs(h).cfg.select_timeout;
        super::stock::wait_ready_ex(h, t, &format!("release channel {chan}"), true)?;
    }
    release(h, chan)
}

// IFS._load
#[optimize(size)]
pub fn load(h: &mut Host, chan: i64, length: f64, speed: f64) -> Result<(), OpError> {
    if ifs(h).is_mcu_mode && ifs(h).cfg.head_sensor.is_none() {
        return Err(IfsError::new(format!("load channel {chan}: {NO_HEAD_MCU}"), false).into());
    }
    if head_has_filament(h)? == Some(true) {
        // Not stock: loading into a toolhead that still holds filament
        // would end at once or jam
        return Err(IfsError::new(
            format!(
                "load channel {chan}: the toolhead still has filament in it (IFS_UNLOAD SLOT=n, or IFS_SET_CHANNEL CHANNEL=n if slot n is in the nozzle)"
            ),
            false,
        )
        .into());
    }
    ifs(h).load_fed = false;
    let r = backend(h).load(h, chan, length, speed);
    // Not stock: stock (and Kiln before) raised with the lane still fed,
    // its tip in the 4-in-1 merge, where the next slot's load jammed on it
    // (Discord report #17, Kiln ifs-fixes-131). Pulled back first; the
    // error stays the load's (kind and fault), with a note
    let r = match r {
        Err(mut e) if e.ifs().is_some() && !e.not_ported() && ifs(h).load_fed && !ifs(h).stop_requested => {
            let note = pull_back_failed_load(h, chan);
            if !note.is_empty() {
                if let Some(ie) = e.ifs_mut() {
                    ie.msg = format!("{}; {note}", ie.msg);
                }
            }
            Err(e)
        }
        r => r,
    };
    // finally
    ifs(h).load_fed = false;
    r
}

/// _pull_back_failed_load's lane move after the toolhead check: (pull
/// until the sensor clears first, the lane move's mm): the sensor sees
/// filament: until it clears, then the tube length; else (or no sensor)
/// the unload and tube lengths in one move
#[optimize(size)]
pub(super) fn pull_back_plan(head: Option<bool>, unload_len: f64, tube_len: f64) -> (bool, f64) {
    if head == Some(true) {
        (true, tube_len)
    } else {
        (false, tube_len + unload_len)
    }
}

/// _pull_back_failed_load's note when the pull-back failed (WHY its
/// error), and whether it blocks the tube: the toolhead sensor reads
/// clear now (and the tube isn't blocked already)
#[optimize(size)]
pub(super) fn pull_back_failed_note(chan: i64, why: &str, head: Option<bool>, tube_blocked: bool) -> (String, bool) {
    if head != Some(false) || tube_blocked {
        return (format!("pulling slot {chan} back failed ({why})"), false);
    }
    (
        format!(
            "pulling slot {chan} back failed ({why}): its strand may still sit in the tube above the toolhead sensor. IFS_FIND_HEAD_SLOT SLOT={chan} pulls it back; pulled out by hand: IFS_SET_CHANNEL CHANNEL=0"
        ),
        true,
    )
}

// IFS._pull_back_failed_load: after the last load try failed with the
// lane fed, pull it back as an unload does, so its tip leaves the merge.
// Serial: F15 first (the fault latched until then refuses F11); a slot
// that reads empty is left. The extruder and the toolhead don't move.
// Never fails: the note for the load's error ("" none)
#[optimize(size)]
fn pull_back_failed_load(h: &mut Host, chan: i64) -> String {
    let what = format!("pull slot {chan} back");
    let r = (|| -> Result<Option<String>, OpError> {
        if !ifs(h).is_mcu_mode {
            super::serial::request(h, super::serial::fcode::RESET)?;
            let t = ifs(h).cfg.select_timeout;
            super::stock::wait_ready_ex(h, t, &what, true)?;
            let s = ifs(h);
            // self._mask(st.get('silk_state', 0))
            if !s.mask(Some(s.st("silk_state").unwrap_or(0) as i64)).contains(&chan) {
                kiln_serial::log::info(&format!("ifs: failed load: slot {chan} reads empty at the IFS, not pulled back"));
                return Ok(Some(format!("slot {chan} reads empty at the IFS, not pulled back")));
            }
        }
        track(h, Some("unloading"), Some("unloading"), Some(chan));
        let (unload_len, tube_len, speed) = {
            let s = ifs(h);
            (s.unload_len(), s.tube_len(), s.cfg.unload_speed)
        };
        let head = head_has_filament(h)?;
        let (until_clear, tube) = pull_back_plan(head, unload_len, tube_len);
        if until_clear {
            retract_until_clear(h, chan, unload_len, speed, &what, false, true)?;
        }
        if tube != 0. {
            super::find::lane_move(h, chan, -tube, speed, &what)?;
        }
        Ok(None)
    })();
    let e = match r {
        Ok(Some(note)) => return note,
        Ok(None) => {
            kiln_serial::log::info(&format!("ifs: slot {chan} pulled back after the failed load"));
            return format!("slot {chan} pulled back");
        }
        Err(e) => e,
    };
    let why = super::ops::op_text(&e);
    kiln_serial::log::info(&format!("ifs: {what} after the failed load: {why}"));
    let settle = ifs(h).cfg.find_settle;
    if settle != 0. {
        // A fresh reading, after the moves that ended
        let t = h.monotonic() + settle;
        h.pause(t);
    }
    let head = head_state(h).unwrap_or(None);
    let (note, block) = pull_back_failed_note(chan, &why, head, ifs(h).tube_blocked);
    if block {
        // The strand left the sensor (or never reached it) and may still
        // be in the merge: the next load would feed into it
        let s = ifs(h);
        s.tube_blocked = true;
        s.tube_slot = chan;
        if let Err(e) = h.ifs_save_variable("ifs_tube_blocked", &crate::pyval::PyVal::Bool(true)) {
            // except Exception in the Python: the note stays
            kiln_serial::log::info(&format!("ifs: {what} after the failed load: {}", e.0));
        }
        kiln_serial::log::info(&format!("ifs: pull-back of slot {chan} failed with the toolhead empty: tube blocked"));
    }
    note
}

// IFS._push: extruder and IFS feed together (length: push_length if
// None)
#[optimize(size)]
pub fn push(h: &mut Host, chan: i64, length: Option<f64>) -> Result<(), OpError> {
    let length = length.unwrap_or(ifs(h).cfg.push_length);
    track(h, None, Some("loading"), Some(chan));
    backend(h).push(h, chan, length)
}

/// An OpError as _run's Fail (HeadNotClear is an IfsError there)
impl From<OpError> for Fail {
    #[optimize(size)]
    fn from(e: OpError) -> Fail {
        match e {
            OpError::Ifs(e) | OpError::HeadNotClear(e) | OpError::SlotEmpty(e) | OpError::Fault(e) => Fail::Ifs(e),
            OpError::Gcode(e) => Fail::Other(e),
        }
    }
}

/// IFS._run(func, op=op, target=chan) (run.rs, package I2's)
#[optimize(size)]
fn run_op<T>(h: &mut Host, op: &'static str, target: i64, func: impl FnOnce(&mut Host) -> Result<T, OpError>) -> Result<T, CommandError> {
    run::run(h, Opts { op, target, ..Opts::default() }, |h| func(h).map_err(Fail::from))
}

// IFS._run_runout_off: _run with the toolhead runout off in MCU mode (the
// raw feeder moves are toolhead moves; Kiln 16775571)
#[optimize(size)]
pub fn run_runout_off<T>(h: &mut Host, op: &'static str, target: i64, func: impl FnOnce(&mut Host) -> Result<T, OpError>) -> Result<T, CommandError> {
    let restore = super::refill::runout_off(h, false);
    let r = run_op(h, op, target, func);
    if let Some(i) = restore {
        super::refill::runout_restore(h, i);
    }
    r
}

// ---- G-code commands ----

/// Package I1's commands (pkg_i.rs's I1 block)
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    h.pkg_i.ifs.as_ref()?;
    Some(match name {
        "IFS_SELECT" => cmd_select(h, gcmd),
        "IFS_FEED" => cmd_feed(h, gcmd),
        "IFS_RETRACT" => cmd_retract(h, gcmd),
        "IFS_RELEASE" => cmd_release(h, gcmd),
        _ => return None,
    })
}

// IFS.cmd_IFS_SELECT
#[optimize(size)]
fn cmd_select(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let chan = get_channel(h, gcmd)?;
    run_op(h, "select", chan, |h| select(h, chan))
}

// IFS.cmd_IFS_FEED: in MCU mode the feeder drives the slot the selector
// clamps, so it selects first
#[optimize(size)]
fn cmd_feed(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let chan = get_channel(h, gcmd)?;
    refuse_no_head_mcu(h)?;
    let (dl, ds) = {
        let c = &ifs(h).cfg;
        (c.load_length, c.load_speed)
    };
    let length = gcmd.get_float("LENGTH", Some(Some(dl)), Check::above(0.))?.unwrap();
    let speed = gcmd.get_float("SPEED", Some(Some(ds)), Check::above(0.))?.unwrap();
    run_runout_off(h, "feed", chan, |h| {
        if ifs(h).is_mcu_mode {
            select(h, chan)?;
        }
        load(h, chan, length, speed)
    })
}

// IFS.cmd_IFS_RETRACT
#[optimize(size)]
fn cmd_retract(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let chan = get_channel(h, gcmd)?;
    let (dl, ds) = {
        let c = &ifs(h).cfg;
        (c.unload_length, c.unload_speed)
    };
    let length = gcmd.get_float("LENGTH", Some(Some(dl)), Check::above(0.))?.unwrap();
    let speed = gcmd.get_float("SPEED", Some(Some(ds)), Check::above(0.))?.unwrap();
    run_runout_off(h, "retract", chan, |h| {
        if ifs(h).is_mcu_mode {
            select(h, chan)?;
        }
        unload_start(h, chan, length, speed, None, false)?;
        let t = ifs(h).cfg.unload_timeout;
        wait_ready(h, t, &format!("retract channel {chan}"))
    })
}

// IFS.cmd_IFS_RELEASE
#[optimize(size)]
fn cmd_release(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let chan = get_channel(h, gcmd)?;
    run_op(h, "select", chan, |h| release(h, chan))
}

#[cfg(test)]
mod tests {
    use super::*;

    // test_ifs.py discord_17 T1/T2: the toolhead sensor full: pull until it
    // clears, then retract_length; clear or no sensor: unload_length +
    // retract_length in one lane move (F11 C3 L70 with 30 + 40)
    #[test]
    #[optimize(size)]
    fn pull_back_plan_as_python() {
        assert_eq!(pull_back_plan(Some(true), 30., 40.), (true, 40.));
        assert_eq!(pull_back_plan(Some(false), 30., 40.), (false, 70.));
        assert_eq!(pull_back_plan(None, 60., 70.), (false, 130.));
        assert_eq!(pull_back_plan(Some(true), 30., 0.), (true, 0.));
    }

    // test_ifs.py discord_17 T4: a failed pull-back blocks the tube only
    // with the sensor reading clear (not full, not unknown) and the tube
    // not blocked already; the note names the slot either way
    #[test]
    #[optimize(size)]
    fn pull_back_failed_note_as_python() {
        let why = "pull slot 3 back faulted (stall 4): the strand did not move";
        let (n, b) = pull_back_failed_note(3, why, Some(false), false);
        assert!(b);
        assert_eq!(n, "pulling slot 3 back failed (pull slot 3 back faulted (stall 4): the strand did not move): its strand may still sit in the tube above the toolhead sensor. IFS_FIND_HEAD_SLOT SLOT=3 pulls it back; pulled out by hand: IFS_SET_CHANNEL CHANNEL=0");
        for (head, blocked) in [(Some(true), false), (None, false), (Some(false), true)] {
            let (n, b) = pull_back_failed_note(3, "x", head, blocked);
            assert!(!b);
            assert_eq!(n, "pulling slot 3 back failed (x)");
        }
    }
}
