//! Stage 6 package M: what the modules need from the boards in live mode
//! (mcu.py's query wrappers, serial response registration, stepper.py's
//! position query). Batch mode never gets here: every caller checks
//! `is_live` first, as klippy's modules check `is_fileoutput()`.

use std::sync::{Arc, Mutex};

use kiln_proto::message::Value;
use kiln_serial::mcu::Mcu;
use kiln_serial::serialhdl::{Params, PreHook, SerialRetryCommand};
use kiln_serial::serialqueue::CommandQueue;
use kiln_serial::wait::{Signal, Wait};

use crate::live::mcu::RespFn;
use crate::printer::Host;

/// Live mode (no debugoutput): the boards are real
pub fn is_live(h: &Host) -> bool {
    h.pkg_l.live.is_some()
}

/// The board of MCU index `i` (Host.w's order)
pub fn mcu_of(h: &Host, i: usize) -> Arc<Mcu> {
    h.w.borrow().mcus[i].mcu.clone().expect("MCU connected")
}

/// The index in pkg_l.live.mcus of Host.w's MCU `i` (by name)
fn live_index(h: &Host, i: usize) -> Option<usize> {
    let name = h.w.borrow().mcus[i].name.clone();
    h.pkg_l.live.as_ref()?.mcus.iter().position(|m| m.name == name)
}

/// A command of the board's dictionary encoded with its arguments
pub fn encode(m: &Mcu, msgformat: &str, args: &[i64]) -> Result<Vec<u8>, String> {
    let f = m.serial.get_msgparser().lookup_command(msgformat).map_err(|e| e.0)?;
    let v: Vec<Value> = args.iter().map(|&a| Value::Int(a)).collect();
    f.encode(&v).map_err(|e| e.0)
}

/// mcu.register_serial_response(cb, msg, oid) in live mode (an
/// AsyncResponseWrapper after the config is final): delivered to the
/// reactor, `pre` on the serial thread at receive time
pub fn register_response(h: &mut Host, mcu: usize, name: &str, oid: Option<i64>, pre: Option<PreHook>, handler: RespFn) {
    let m = mcu_of(h, mcu);
    m.serial.register_delivery(name, oid, pre);
    if let Some(li) = live_index(h, mcu) {
        h.pkg_l.live.as_mut().unwrap().mcus[li].handlers.insert((name.to_string(), oid), handler);
    }
}

/// AsyncResponseWrapper.unregister()
pub fn unregister_response(h: &mut Host, mcu: usize, name: &str, oid: Option<i64>) {
    let m = mcu_of(h, mcu);
    m.serial.register_response(None, name, oid);
    if let Some(li) = live_index(h, mcu) {
        h.pkg_l.live.as_mut().unwrap().mcus[li].handlers.remove(&(name.to_string(), oid));
    }
}

/// A pre hook that extends the message's 32-bit `field` to 64 bits at
/// receive time (Params::ext_clock), as klippy's handlers do on the
/// serial thread
pub fn clock_hook(m: &Mcu, field: &'static str) -> PreHook {
    let cs = Arc::downgrade(&m.clocksync);
    Arc::new(move |p: &mut Params| {
        if let Some(cs) = cs.upgrade() {
            p.ext_clock = p.int(field).map(|c| cs.clock32_to_clock64(c as u32));
        }
    })
}

/// mcu.py `CommandQueryWrapper.send` (SerialRetryCommand: the answer
/// with the ack, 5 retries 10 ms doubling): Err is the command error's
/// text
#[allow(clippy::too_many_arguments)]
pub fn query(
    h: &mut Host,
    mcu: usize,
    cmds: Vec<Vec<u8>>,
    response: &str,
    oid: Option<i64>,
    cq: Option<&CommandQueue>,
    minclock: u64,
    reqclock: u64,
) -> Result<Params, String> {
    query_r(h, mcu, cmds, response, oid, cq, minclock, reqclock, true)
}

/// `query` with send's `retry` (False: no retries, batch hw's I2C reads)
#[allow(clippy::too_many_arguments)]
pub fn query_r(
    h: &mut Host,
    mcu: usize,
    cmds: Vec<Vec<u8>>,
    response: &str,
    oid: Option<i64>,
    cq: Option<&CommandQueue>,
    minclock: u64,
    reqclock: u64,
    retry: bool,
) -> Result<Params, String> {
    let m = mcu_of(h, mcu);
    let reqclock = minclock.max(reqclock);
    let src = SerialRetryCommand::new(&m.serial, response, oid);
    let cq = cq.cloned().unwrap_or_else(|| m.serial.get_default_command_queue().clone());
    src.get_response_w(h, &cmds, &cq, minclock, reqclock, retry).map_err(|e| e.0)
}

/// mcu.py `RetryAsyncCommand` (CommandQueryWrapper with is_async: the
/// answer comes later than the ack, retried every 0.5 s for 5 s)
pub fn query_async(
    h: &mut Host,
    mcu: usize,
    cmd: Vec<u8>,
    response: &str,
    oid: Option<i64>,
    cq: &CommandQueue,
    minclock: u64,
) -> Result<Params, String> {
    const TIMEOUT_TIME: f64 = 5.0;
    const RETRY_TIME: f64 = 0.500;
    let m = mcu_of(h, mcu);
    let serial = m.serial.clone();
    let sig: Arc<Signal<Params>> = Signal::new();
    // (min_query_time, need_response)
    let st = Arc::new(Mutex::new((Wait::monotonic(h), true)));
    {
        let (sig, st) = (sig.clone(), st.clone());
        serial.register_response(
            Some(Arc::new(move |p: &Params| {
                let mut g = st.lock().unwrap();
                if g.1 && p.sent_time >= g.0 {
                    g.1 = false;
                    sig.complete(p.clone());
                }
            })),
            response,
            oid,
        );
    }
    let unregister = |s: &kiln_serial::serialhdl::SerialReader| s.register_response(None, response, oid);
    if let Err(e) = serial.raw_send_wait_ack_w(h, &cmd, minclock, minclock, cq) {
        unregister(&serial);
        return Err(e.0);
    }
    st.lock().unwrap().0 = 0.;
    let mut query_time = Wait::monotonic(h);
    let timeout_time = query_time + TIMEOUT_TIME;
    loop {
        if let Some(p) = Wait::wait(h, &sig, query_time + RETRY_TIME) {
            unregister(&serial);
            return Ok(p);
        }
        query_time = Wait::monotonic(h);
        if query_time > timeout_time {
            unregister(&serial);
            return Err(format!("Timeout on wait for '{response}' response"));
        }
        serial.raw_send(&cmd, minclock, minclock, cq);
    }
}

// ---- stepper.py MCU_stepper (live parts) ----

impl Host {
    /// `MCU_stepper._query_mcu_position` (klippy:connect, and after a
    /// homing): the board's step count, stepcompress' last position, the
    /// mcu position offset, then stepper:sync_mcu_position
    pub fn stepper_query_mcu_position(&mut self, s: usize) -> Result<(), String> {
        if !is_live(self) {
            return Ok(());
        }
        let (mcu, oid, invert) = {
            let w = self.w.borrow();
            let st = &w.steppers[s];
            (st.mcu, st.oid.expect("stepper oid") as i64, st.invert_dir)
        };
        let m = mcu_of(self, mcu);
        let cmd = encode(&m, "stepper_get_position oid=%c", &[oid])?;
        let params = query(self, mcu, vec![cmd], "stepper_position", Some(oid), None, 0, 0)?;
        let mut last_pos = params.int("pos").unwrap_or(0);
        if invert {
            last_pos = -last_pos;
        }
        let print_time = m.estimated_print_time(params.receive_time);
        let clock = m.clocksync.print_time_to_clock(print_time);
        {
            let mut w = self.w.borrow_mut();
            let st = &mut w.steppers[s];
            st.sc.set_last_position(clock as u64, last_pos).map_err(|_| "Internal error in stepcompress".to_string())?;
            st.set_mcu_position(last_pos);
        }
        // send_event("stepper:sync_mcu_position", self): tmc.py's handler
        self.tmc_handle_sync_mcu_pos(s);
        Ok(())
    }

    /// `MCU_stepper.note_homing_end`: stepcompress reset, reset_step_clock
    /// through the syncemitter, then the position query
    pub fn stepper_note_homing_end(&mut self, s: usize) -> Result<(), String> {
        let (mcu, oid) = {
            let w = self.w.borrow();
            (w.steppers[s].mcu, w.steppers[s].oid.expect("stepper oid"))
        };
        let m = mcu_of(self, mcu);
        let tag = m.serial.get_msgparser().lookup_msgid("reset_step_clock oid=%c clock=%u").map_err(|e| e.0)?;
        {
            let w = self.w.borrow();
            let st = &w.steppers[s];
            st.sc.reset(0).map_err(|_| "Internal error in stepcompress".to_string())?;
            st.se.queue_msg(0, &[(tag & 0xffffffff) as u32, oid, 0]);
        }
        self.stepper_query_mcu_position(s)
    }
}
