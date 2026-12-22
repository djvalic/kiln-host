//! Wave 2 package O: its G-code commands, status objects and runtime
//! state (docs/bleeding-edge.md, "Stage 4 S0" and "Stage 4 O"). Only
//! package O edits this file; its modules go in their own files, declared
//! in mod.rs's "O" block: output_pin.rs (GCodeRequestQueue, the template
//! checks, PrinterOutputPin), fan.rs (Fan, FanTachometer, PrinterFan),
//! fan_generic.rs, heater_fan.rs, led.rs (LEDHelper, PrinterPWMLED).
//!
//! The runtime objects live in one `Rt` behind an `Rc<RefCell>`: the
//! commands reach it through the Host, and the planner's callbacks
//! (motion_queuing's flush callbacks, the toolhead's lookahead callbacks)
//! keep a clone of the Rc, as they are called from inside the planner
//! without a context. A borrow is never held across a call into the
//! toolhead.

use std::cell::RefCell;
use std::rc::Rc;
use std::sync::Arc;

use kiln_config::printer::Printer;
use kiln_motion::gcode::GCodeCommand;
use kiln_motion::motion_queuing::ActivityNotes;
use kiln_serial::log;

use super::{fan, fan_generic, heater_fan, led, output_pin};
use crate::gcode::{cerr, CResult};
use crate::load;
use crate::mcu_pins::McuIo;
use crate::printer::Host;
use crate::pyval::PyVal;

/// mcu.py MIN_SCHEDULE_TIME (MCU.min_schedule_time())
pub const MIN_SCHEDULE_TIME: f64 = 0.100;

/// The package's runtime state (Host.pkg_o; Modules.pkg_o while the
/// config loads)
#[derive(Default)]
pub struct State {
    pub rt: Rc<RefCell<Rt>>,
    /// the planner's hooks are installed (the first klippy:connect)
    pub connected: bool,
}

/// What a GCodeRequestQueue's callback is (`self._set_pin`,
/// `self._apply_speed`)
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Owner {
    Pin(usize),
    Fan(usize),
    /// batch hw: [servo NAME] (Rt.servos)
    Servo(usize),
}

/// The special cases a request callback returns (`return action,
/// next_min_time`); None: a normal request
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Action {
    Discard,
    Reschedule,
    Repeat,
}

/// A register_lookahead_callback callback of the package
#[derive(Clone, Debug)]
pub enum Lookahead {
    /// output_pin GCodeRequestQueue.queue_gcode_request's
    /// `lambda pt: self._queue_request(pt, value)`
    Request { q: usize, value: f64 },
    /// led LEDHelper.cmd_SET_LED's lookahead_bgfunc
    Led { led: usize, index: Option<usize>, color: [f64; 4], transmit: bool },
    /// stage 15: pwm_cycle_time cmd_SET_PIN's
    /// `lambda print_time: self._set_pin(print_time, value, cycle_time)`
    PwmCycle { i: usize, value: f64, cycle_time: f64 },
    /// stage 15: pwm_tool cmd_SET_PIN's
    /// `lambda print_time: self._set_pin(print_time, value)`
    PwmTool { i: usize, value: f64 },
}

/// A status object of the package, by its config name
#[derive(Clone, Copy, Debug)]
pub enum Obj {
    Pin(usize),
    /// [fan], [fan_generic NAME], [heater_fan NAME]: Fan.get_status
    Fan(usize),
    Led(usize),
    /// [temperature_fan NAME]: TemperatureFan.get_status (Rt.temp_fans)
    TempFan(usize),
    /// stage 15: [pwm_cycle_time NAME] (Rt.pwm_cycles)
    PwmCycle(usize),
    /// stage 15: [pwm_tool NAME] (Rt.pwm_tools)
    PwmTool(usize),
    /// batch hw: [servo NAME] (Rt.servos)
    Servo(usize),
}

/// The package's runtime objects
#[derive(Default)]
pub struct Rt {
    /// the boards by MCU index (klippy:connect)
    pub mcus: Vec<Arc<dyn McuIo>>,
    /// motion_queuing.note_mcu_movequeue_activity(.., is_step_gen=False)
    /// from inside the planner's callbacks
    pub notes: ActivityNotes,
    /// mcu.is_fileoutput() (batch mode: always)
    pub is_fileoutput: bool,
    pub queues: Vec<output_pin::GCodeRequestQueue>,
    pub pins: Vec<output_pin::OutputPin>,
    pub fans: Vec<fan::Fan>,
    pub generics: Vec<fan_generic::FanGeneric>,
    pub heater_fans: Vec<heater_fan::HeaterFan>,
    /// stage 12: [controller_fan NAME], [temperature_fan NAME]
    pub controller_fans: Vec<super::controller_fan::ControllerFan>,
    pub temp_fans: Vec<super::temperature_fan::TemperatureFan>,
    /// stage 15: [pwm_cycle_time NAME]
    pub pwm_cycles: Vec<super::pwm_cycle_time::PwmCycle>,
    /// stage 15: [pwm_tool NAME]
    pub pwm_tools: Vec<super::pwm_tool::PwmTool>,
    /// batch hw: [servo NAME]
    pub servos: Vec<super::hw_servo::Servo>,
    pub printer_fan: Option<usize>,
    pub leds: Vec<led::PwmLed>,
    /// the status objects by name (printer.lookup_object(name))
    pub objs: Vec<(String, Obj)>,
    /// display_template names and their params (template_evaluator)
    pub templates: Option<Vec<(String, Vec<String>)>>,
    /// the lookahead callbacks registered and not yet called
    pub lookahead: Vec<(u64, Lookahead)>,
    /// reactor.register_callback(reactor_cb) of LEDHelper._check_transmit:
    /// (led, led_state, print_time), in registration order, when there is
    /// no reactor (the unit tests); else they go to `reactor`
    pub reactor_cbs: Vec<(usize, Vec<[f64; 4]>, Option<f64>)>,
    /// the reactor (klippy:connect)
    pub reactor: Option<crate::world::HostReactor>,
    /// an exception inside a flush callback (klippy: "Exception in
    /// flush_handler_debug" and a shutdown)
    pub flush_error: Option<String>,
    // ---- M ----
    /// live mode: the boards by MCU index, for estimated_print_time at
    /// reactor.monotonic() (Kiln patch 0003's send-late clamp)
    pub live_mcus: Vec<Arc<kiln_serial::mcu::Mcu>>,
    // ---- M end ----
}

impl Rt {
    /// The board of MCU index `mcu` (connected)
    pub fn io(&self, mcu: usize) -> &dyn McuIo {
        &*self.mcus[mcu]
    }

    /// The callback of a request (GCodeRequestQueue's `self.callback`)
    pub fn request_callback(&mut self, owner: Owner, print_time: f64, value: f64) -> Result<Option<(Action, f64)>, String> {
        let mcus = &self.mcus;
        match owner {
            Owner::Pin(i) => {
                let pin = &mut self.pins[i];
                let io: &dyn McuIo = &*mcus[pin.mcu];
                pin.set_pin(io, print_time, value).map_err(|e| e.0)
            }
            Owner::Fan(i) => {
                let fan = &mut self.fans[i];
                let io: &dyn McuIo = &*mcus[fan.mcu];
                fan.apply_speed(io, print_time, value).map_err(|e| e.0)
            }
            Owner::Servo(i) => {
                let s = &mut self.servos[i];
                let io: &dyn McuIo = &*mcus[s.mcu];
                s.set_pwm(io, print_time, value).map_err(|e| e.0)
            }
        }
    }

    /// A register_lookahead_callback callback of the package (true), or
    /// another one's id (false)
    pub fn lookahead_callback(&mut self, id: u64, print_time: f64) -> bool {
        let Some(k) = self.lookahead.iter().position(|(i, _)| *i == id) else {
            return false;
        };
        let (_, cb) = self.lookahead.remove(k);
        match cb {
            Lookahead::Request { q, value } => self.queue_request(q, print_time, value),
            Lookahead::Led { led, index, color, transmit } => self.led_bgfunc(led, index, color, transmit, Some(print_time)),
            Lookahead::PwmCycle { i, value, cycle_time } => {
                let pc = &mut self.pwm_cycles[i];
                let io: &dyn McuIo = &*self.mcus[pc.mcu];
                if let Err(e) = pc.set_pin(io, print_time, value, cycle_time) {
                    // an exception in a lookahead callback (unreachable:
                    // CYCLE_TIME's maxval keeps the ticks below 2**31)
                    self.flush_error = Some(e.0);
                }
            }
            Lookahead::PwmTool { i, value } => {
                let t = &mut self.pwm_tools[i];
                let io: &dyn McuIo = &*self.mcus[t.mcu];
                if let Err(e) = t.set_pin(io, &self.notes, print_time, value) {
                    // an exception in a lookahead callback (a print time
                    // Python's int() rejects)
                    self.flush_error = Some(e.0);
                }
            }
        }
        true
    }

    /// The status object named `name`
    pub fn obj(&self, name: &str) -> Option<Obj> {
        self.objs.iter().find(|(n, _)| n == name).map(|(_, o)| *o)
    }
}

/// The package's runtime state while the config loads
pub fn rt(p: &Printer) -> Rc<RefCell<Rt>> {
    load::build(p).borrow().x.pkg_o.rt.clone()
}

/// A register_lookahead_callback id (shared with the extruder's, world.rs)
pub fn next_cb_id(h: &mut Host) -> u64 {
    let mut w = h.w.borrow_mut();
    let id = w.next_cb_id;
    w.next_cb_id += 1;
    id
}

/// toolhead.register_lookahead_callback(cb) for a package callback
pub fn register_lookahead_callback(h: &mut Host, cb: Lookahead) {
    let id = next_cb_id(h);
    h.pkg_o.rt.borrow_mut().lookahead.push((id, cb));
    h.mh.th.register_lookahead_callback(id);
}

/// reactor.monotonic() and mcu.estimated_print_time(eventtime) (batch
/// mode: 0)
pub fn estimated_print_time(h: &Host, eventtime: f64) -> f64 {
    h.mh.th.mcu.estimated_print_time(eventtime)
}

pub fn monotonic(h: &Host) -> f64 {
    h.monotonic()
}

/// The package's klippy:connect part, once (the first of its modules'
/// connect handlers): the boards, motion_queuing's flush callbacks of the
/// request queues (registered at their __init__ in klippy, before any
/// stepper's `_check_active`) and the lookahead hook.
pub fn connect(h: &mut Host) {
    if h.pkg_o.connected {
        return;
    }
    h.pkg_o.connected = true;
    let rt = h.pkg_o.rt.clone();
    {
        let w = h.w.borrow();
        let mut r = rt.borrow_mut();
        r.mcus = w.mcus.iter().map(|m| m.mcu.clone().expect("MCU connected") as Arc<dyn McuIo>).collect();
        r.notes = h.mh.th.mq.notes.clone();
        r.is_fileoutput = h.mh.th.mcu.is_fileoutput();
        r.reactor = Some(h.reactor.clone());
        if !r.is_fileoutput {
            r.live_mcus = w.mcus.iter().map(|m| m.mcu.clone().expect("MCU connected")).collect();
        }
    }
    let n = rt.borrow().queues.len();
    for q in 0..n {
        let (rt2, w2) = (rt.clone(), h.w.clone());
        h.mh.th.flush_callbacks.insert(
            q,
            Box::new(move |must_flush_time, max_step_gen_time| {
                let mut r = rt2.borrow_mut();
                if let Err(e) = r.flush_notification(q, must_flush_time, max_step_gen_time) {
                    log::error(&format!("Exception in flush_handler_debug: {e}"));
                    r.flush_error = Some(e);
                    w2.borrow_mut().shutdown_msg = Some("Exception in flush_handler_debug".into());
                }
            }),
        );
    }
    let rt2 = rt.clone();
    h.mh.th.lookahead_hooks.push(Box::new(move |id, print_time| rt2.borrow_mut().lookahead_callback(id, print_time)));
}


/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    Some(match name {
        "SET_PIN" => output_pin::cmd_set_pin(h, gcmd),
        "SET_FAN_SPEED" => fan_generic::cmd_set_fan_speed(h, gcmd),
        "M106" => fan::cmd_m106(h, gcmd),
        "M107" => fan::cmd_m107(h),
        "SET_LED" => led::cmd_set_led(h, gcmd),
        "SET_LED_TEMPLATE" => led::cmd_set_led_template(h, gcmd),
        "SET_TEMPERATURE_FAN_TARGET" => super::temperature_fan::cmd_set_temperature_fan_target(h, gcmd),
        "SET_PIN pwm_cycle_time" => super::pwm_cycle_time::cmd_set_pin(h, gcmd),
        "SET_PIN pwm_tool" => super::pwm_tool::cmd_set_pin(h, gcmd),
        _ => return None,
    })
}

/// The index of the mux command's object (`h.mux_value`, the value the
/// handler was registered for)
pub fn mux_index<T>(h: &Host, list: &[T], name: impl Fn(&T) -> &str) -> Result<usize, kiln_motion::CommandError> {
    let v = h.mux_value.as_deref().unwrap_or("");
    list.iter().position(|o| name(o) == v).ok_or_else(|| cerr(format!("kiln-host: no object for mux value '{v}'")))
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    let r = h.pkg_o.rt.borrow();
    Some(Ok(match r.obj(name)? {
        Obj::TempFan(j) => {
            drop(r);
            super::temperature_fan::get_status(h, j, eventtime)
        }
        Obj::Pin(i) => r.pins[i].get_status(),
        Obj::Fan(i) => r.fans[i].get_status(eventtime),
        Obj::Led(i) => r.leds[i].helper.get_status(),
        Obj::PwmCycle(i) => r.pwm_cycles[i].get_status(),
        Obj::PwmTool(i) => r.pwm_tools[i].get_status(),
        Obj::Servo(i) => r.servos[i].get_status(),
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mcu::{BuildCtx, McuObject};
    use crate::mcu_pins::{McuCommand, McuDigitalOut, McuPwm};
    use kiln_proto::dict::MessageParser;

    const EBOARD: &[u8] = include_bytes!("../../../../data/mcu-dicts/v0.13.0-803-g4cd711119/eboard.dict");

    /// A stub MCU at 144 MHz: clock = int(print_time * freq), sends kept
    /// as text
    struct Io {
        sent: RefCell<Vec<String>>,
    }

    impl McuIo for Io {
        fn print_time_to_clock(&self, print_time: f64) -> i64 {
            (print_time * 144e6) as i64
        }
        fn clock_to_print_time(&self, clock: f64) -> f64 {
            clock / 144e6
        }
        fn clock32_to_clock64(&self, clock32: u32) -> i64 {
            clock32 as i64
        }
        fn send(&self, cmd: &McuCommand, data: &[i64], _minclock: u64, _reqclock: u64) {
            self.sent.borrow_mut().push(cmd.text(data));
        }
    }

    fn rt_with(io: &Arc<Io>) -> Rt {
        Rt { mcus: vec![io.clone() as Arc<dyn McuIo>], is_fileoutput: true, ..Rt::default() }
    }

    fn sent(io: &Io) -> Vec<String> {
        std::mem::take(&mut *io.sent.borrow_mut())
    }

    /// heater_fan heat_fan / fan_generic fanM106's soft PWM pin (eboard
    /// PB5, cycle_time 0.010: pwm_max 1440000) at oid 8
    fn fan(rt: &mut Rt, kick_start_time: f64, max_power: f64, off_below: f64) -> usize {
        let mp = MessageParser::from_dict(EBOARD).unwrap();
        let pwm = McuPwm::new(0, "PB5", false);
        pwm.setup_max_duration(0.);
        pwm.setup_cycle_time(0.010, false);
        pwm.setup_start_value(0., 0.);
        pwm.build_config(&BuildCtx { mp: &mp, freq: 144e6, print_time: 0. }).unwrap();
        pwm.set_oid(8);
        let i = rt.fans.len();
        let q = output_pin::new_queue(rt, 0, Owner::Fan(i));
        rt.fans.push(fan::Fan {
            mcu: 0,
            last_fan_value: 0.,
            last_req_value: 0.,
            max_power,
            kick_start_time,
            off_below,
            mcu_fan: pwm,
            enable_pin: None,
            q,
            tachometer_ppr: None,
        });
        q
    }

    // h03's SET_FAN_SPEED FAN=fanM106 sequence at simple print times:
    // kick start (full power, the request repeated 0.1 s later), requests
    // at the same print time collapsed to the last, SPEED=1.7 capped at
    // max_power, a step of more than 0.5 kicks again
    #[test]
    fn fan_requests_collapse_and_kick() {
        let io = Arc::new(Io { sent: RefCell::new(Vec::new()) });
        let mut rt = rt_with(&io);
        let q = fan(&mut rt, 0.1, 1.0, 0.);
        for (t, v) in [(1., 0.3), (2., 1.), (2., 0.55), (3., 0.25), (3., 0.25), (3., 1.7), (4., 0.), (5., 0.6)] {
            rt.queue_request(q, t, v);
        }
        // a flush up to 2.5 sends what is due, the rest waits
        rt.flush_notification(q, 2.5, 2.5).unwrap();
        assert_eq!(
            sent(&io),
            [
                "queue_digital_out oid=8 clock=144000000 on_ticks=1440000",
                "queue_digital_out oid=8 clock=158400000 on_ticks=432000",
                "queue_digital_out oid=8 clock=288000000 on_ticks=792000",
            ]
        );
        assert_eq!(rt.queues[q].rqueue.len(), 5);
        rt.flush_notification(q, 100., 100.).unwrap();
        assert_eq!(
            sent(&io),
            [
                "queue_digital_out oid=8 clock=432000000 on_ticks=1440000",
                "queue_digital_out oid=8 clock=576000000 on_ticks=0",
                // 0 -> 0.6: a kick start
                "queue_digital_out oid=8 clock=720000000 on_ticks=1440000",
                "queue_digital_out oid=8 clock=734400000 on_ticks=864000",
            ]
        );
        assert!(rt.queues[q].rqueue.is_empty());
        assert_eq!(rt.fans[0].get_status(0.).py_eq(&PyVal::dict(vec![("speed", PyVal::Float(0.6)), ("rpm", PyVal::None)])), true);
        // the notes for motion_queuing: each request's next_min_flush_time
        let notes = rt.notes.clone();
        let mut mq = kiln_motion::motion_queuing::MotionQueuing::new(true);
        mq.notes = notes;
        mq.do_kick_flush_timer = false;
        mq.take_notes();
        assert_eq!(mq.need_flush_time, 5.1 + 0.1);
    }

    // send_async_request: the same value is discarded, off_below and
    // max_power apply, the restart handler's set_speed(0., print_time)
    #[test]
    fn fan_async_requests() {
        let io = Arc::new(Io { sent: RefCell::new(Vec::new()) });
        let mut rt = rt_with(&io);
        let q = fan(&mut rt, 0., 0.5, 0.2);
        let est = |_t: f64| 0.;
        rt.send_async_request(q, 0., Some(1.), &est, 0.).unwrap();
        assert!(sent(&io).is_empty());
        rt.send_async_request(q, 0.1, Some(1.), &est, 0.).unwrap();
        assert!(sent(&io).is_empty(), "below off_below: 0, discarded");
        rt.send_async_request(q, 1., Some(1.), &est, 0.).unwrap();
        // no kick start: 1. * max_power 0.5 = 0.5
        assert_eq!(sent(&io), ["queue_digital_out oid=8 clock=144000000 on_ticks=720000"]);
        // print_time None: estimated_print_time(systime + 0.1), but not
        // before next_min_flush_time (1.1)
        rt.send_async_request(q, 0.8, None, &est, 0.).unwrap();
        assert_eq!(sent(&io), ["queue_digital_out oid=8 clock=158400000 on_ticks=576000"]);
    }

    // send_async_request outside batch mode (Kiln patch 0003, Klipper PR
    // #7447): a time already past goes out at estimated_print_time(now) +
    // 0.1; one ahead of that, or any in batch mode, unchanged; a kick
    // start from a moved time keeps its length
    #[test]
    fn fan_async_send_late() {
        let io = Arc::new(Io { sent: RefCell::new(Vec::new()) });
        // print time = systime - 100 (systime 110: print time 10)
        let est = |t: f64| t - 100.;
        for (live, pt, want) in [(true, 5., 1454400000u64), (true, 12., 1728000000), (false, 5., 720000000)] {
            let mut rt = Rt { is_fileoutput: !live, ..rt_with(&io) };
            let q = fan(&mut rt, 0., 1., 0.);
            rt.send_async_request(q, 1., Some(pt), &est, 110.).unwrap();
            assert_eq!(sent(&io), [format!("queue_digital_out oid=8 clock={want} on_ticks=1440000")], "live {live} print_time {pt}");
        }
        // kick start 0.5 s from 5.: full power at 10.1, the speed at 10.6
        // (5.5 in batch mode)
        let mut rt = Rt { is_fileoutput: false, ..rt_with(&io) };
        let q = fan(&mut rt, 0.5, 1., 0.);
        rt.send_async_request(q, 0.6, Some(5.), &est, 110.).unwrap();
        assert_eq!(sent(&io), ["queue_digital_out oid=8 clock=1454400000 on_ticks=1440000", "queue_digital_out oid=8 clock=1526400000 on_ticks=864000"]);
    }

    // PrinterOutputPin._set_pin: a value equal to the last one is
    // discarded (SET_PIN twice), the digital pin inverted by '!'
    #[test]
    fn output_pin_digital() {
        let io = Arc::new(Io { sent: RefCell::new(Vec::new()) });
        let mut rt = rt_with(&io);
        let d = McuDigitalOut::new(0, "PB6", true);
        d.setup_max_duration(0.);
        d.setup_start_value(false, false);
        d.set_oid(7);
        let q = output_pin::new_queue(&mut rt, 0, Owner::Pin(0));
        rt.pins.push(output_pin::OutputPin {
            name: "output_pin _ifs_led_green".into(),
            pin_name: "_ifs_led_green".into(),
            mcu: 0,
            is_pwm: false,
            mcu_pin: output_pin::PinOut::Digital(d),
            scale: 1.,
            last_value: 0.,
            q,
        });
        rt.queue_request(q, 0.5, 1.);
        rt.queue_request(q, 0.5, 1.);
        rt.queue_request(q, 0.6, 1.);
        rt.queue_request(q, 0.7, 0.);
        rt.flush_notification(q, 10., 10.).unwrap();
        // inverted: on_ticks = value ^ invert
        assert_eq!(sent(&io), ["queue_digital_out oid=7 clock=72000000 on_ticks=0", "queue_digital_out oid=7 clock=100800000 on_ticks=1"]);
        assert_eq!(rt.pins[0].last_value, 0.);
    }

    // PrinterHeaterFan.callback's speed
    #[test]
    fn heater_fan_speed() {
        assert_eq!(heater_fan::wanted_speed(&[(0., 0.)], 50., 1.), 0.);
        assert_eq!(heater_fan::wanted_speed(&[(0., 200.)], 50., 0.8), 0.8);
        assert_eq!(heater_fan::wanted_speed(&[(50., 0.)], 50., 1.), 0.);
        assert_eq!(heater_fan::wanted_speed(&[(50.5, 0.), (0., 0.)], 50., 1.), 1.);
        assert_eq!(heater_fan::wanted_speed(&[(0., f64::NAN)], 50., 1.), 1.);
    }

    // LEDHelper._set_color / _check_transmit: no change, no transmit; a
    // change queues one reactor callback with the state at that time
    #[test]
    fn led_transmit() {
        let io = Arc::new(Io { sent: RefCell::new(Vec::new()) });
        let mut rt = rt_with(&io);
        let c = kiln_config::modules::heaters_fan::LedColor { red: 0., green: 0., blue: 0., white: 0., name: "chamber_led".into() };
        let pwm = McuPwm::new(0, "PA11", false);
        rt.leds.push(led::PwmLed { pins: vec![(3, pwm)], mcu: 0, last_print_time: 0., prev_color: [0.; 4], helper: led::LedHelper::new(&c, 1), chain: None });
        rt.led_bgfunc(0, None, [0., 0., 0., 0.], true, Some(1.));
        assert!(rt.reactor_cbs.is_empty());
        rt.led_bgfunc(0, None, [0., 0., 0., 0.25], false, Some(1.));
        assert!(rt.reactor_cbs.is_empty());
        rt.led_bgfunc(0, None, [0., 0., 0., 0.75], true, Some(2.));
        rt.led_bgfunc(0, Some(1), [0., 0., 0., 0.75], true, Some(2.5));
        rt.led_bgfunc(0, None, [1., 0., 0., 0.], true, None);
        assert_eq!(rt.reactor_cbs, vec![(0, vec![[0., 0., 0., 0.75]], Some(2.)), (0, vec![[1., 0., 0., 0.]], None)]);
    }
}
