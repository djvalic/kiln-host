//! extras/buttons.py and extras/gcode_button.py (stage 15): MCU_buttons
//! (the MCU's buttons protocol: config_buttons, buttons_add,
//! buttons_query, buttons_state and its buttons_ack), MCU_ADC_buttons (a
//! resistor ladder on an MCU_adc), DebounceButton, and GCodeButton
//! (press_gcode and release_gcode, QUERY_BUTTON, its status). The config
//! is kiln-config's shape (modules/optional.rs: PrinterButtons keeps the
//! MCU_buttons groups and ADC buttons, a button's callback is its
//! gcode_button index). Rotary encoders and the push helpers are the
//! display's (not on an AD5X).
//!
//! As klippy: buttons_state is handled where it arrives (the dispatch
//! thread computes the new presses and sends the ack, as
//! handle_buttons_state in serialhdl's thread); each change reaches the
//! reactor as a callback, then the debounce callback at receive time +
//! debounce_delay runs the template. In batch mode no report arrives.

use std::cell::{Cell, OnceCell};
use std::rc::Rc;
use std::sync::{Arc, Mutex};

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::optional::{self as sopt, PrinterButtons};
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::GCodeCommand;
use kiln_proto::message::Value;
use kiln_reactor::NOW;
use kiln_serial::mcu::Mcu;

use crate::gcode::CResult;
use crate::load;
use crate::mcu::{BuildCtx, GenCmd, McuObject};
use crate::mcu_pins::{McuAdc, McuCommand};
use crate::printer::Host;
use crate::pyval::PyVal;

/// buttons.QUERY_TIME, RETRANSMIT_COUNT
const QUERY_TIME: f64 = 0.002;
const RETRANSMIT_COUNT: i64 = 50;
/// buttons.ADC_DEBOUNCE_TIME
const ADC_DEBOUNCE_TIME: f64 = 0.025;

/// buttons.MCU_buttons (a config callback of its MCU)
pub struct McuButtonsObj {
    /// kiln-config's PrinterButtons and this group's index in it
    pub pb: Object,
    pub group: usize,
    pub oid: Cell<Option<u32>>,
    pub ack_cmd: OnceCell<McuCommand>,
    /// ack_count (the dispatch thread's)
    pub ack_count: Arc<Mutex<i64>>,
    pub last_button: Cell<i64>,
}

impl McuButtonsObj {
    #[optimize(size)]
    fn with<R>(&self, f: impl FnOnce(&sopt::McuButtons) -> R) -> R {
        let pb = self.pb.downcast_ref::<PrinterButtons>().expect("buttons object");
        f(&pb.all_mcu_buttons.borrow()[self.group])
    }
}

impl McuObject for McuButtonsObj {
    // MCU_buttons.build_config
    #[optimize(size)]
    fn gen_cmd(&self, mcu: &BuildCtx) -> kiln_config::Result<GenCmd> {
        let (pins, invert) = self.with(|g| (g.pin_list.clone(), g.invert));
        if pins.is_empty() {
            return Ok(GenCmd::none("buttons"));
        }
        let mut g = GenCmd::new("buttons", format!("config_buttons oid={{oid}} button_count={}", pins.len()), String::new(), true, 0);
        g.restart = Vec::new();
        for (i, (pin, pull_up)) in pins.iter().enumerate() {
            g.init.push(format!("buttons_add oid={{oid}} pos={i} pin={pin} pull_up={pull_up}"));
        }
        let _ = self.ack_cmd.set(McuCommand::new("buttons_ack oid=%c count=%c"));
        let rest_ticks = mcu.seconds_to_clock(QUERY_TIME)?;
        g.init.push(format!(
            "buttons_query oid={{oid}} clock={{query_slot}} rest_ticks={rest_ticks} retransmit_count={RETRANSMIT_COUNT} invert={invert}"
        ));
        g.query_slot = Some(mcu.query_slot()?);
        Ok(g)
    }
    #[optimize(size)]
    fn set_oid(&self, oid: u32) {
        self.oid.set(Some(oid));
    }
    #[optimize(size)]
    fn connect(&self, mcu: &Arc<Mcu>) -> Result<(), String> {
        if self.oid.get().is_none() {
            return Ok(());
        }
        self.ack_cmd.get().expect("buttons: built").lookup(mcu)?;
        mcu.serial.get_msgparser().lookup_command("buttons_state oid=%c ack_count=%c state=%*s").map(|_| ()).map_err(|e| e.0)
    }
    /// Live mode: buttons_state (oid): the new presses counted and acked
    /// on the dispatch thread (ext_clock carries their count to the
    /// reactor), the callbacks on the reactor
    #[optimize(size)]
    fn live_responses(self: Rc<Self>, mcu: &Arc<Mcu>) -> Vec<crate::live::mcu::LiveResponse> {
        let Some(oid) = self.oid.get() else { return Vec::new() };
        let serial = Arc::downgrade(&mcu.serial);
        let ack = self.ack_cmd.get().expect("buttons: built");
        let fmt = ack.format();
        let cq = ack.cq.clone();
        let ack_count = self.ack_count.clone();
        let pre: kiln_serial::serialhdl::PreHook = Arc::new(move |p: &mut kiln_serial::serialhdl::Params| {
            // MCU_buttons.handle_buttons_state: expand the message
            // ack_count from 8-bit
            let mut ac = ack_count.lock().unwrap();
            let mut ack_diff = (p.int("ack_count").unwrap_or(0) - *ac) & 0xff;
            ack_diff -= (ack_diff & 0x80) << 1;
            let msg_ack_count = *ac + ack_diff;
            let n = p.get("state").and_then(Value::as_bytes).map(|b| b.len()).unwrap_or(0) as i64;
            let new_count = msg_ack_count + n - *ac;
            p.ext_clock = None;
            if new_count <= 0 {
                return;
            }
            // Send ack to MCU
            if let (Some(s), Some(f)) = (serial.upgrade(), fmt.as_ref())
                && let Ok(b) = f.encode(&[Value::Int(oid as i64), Value::Int(new_count)])
            {
                s.raw_send(&b, 0, 0, &cq);
            }
            *ac += new_count;
            p.ext_clock = Some(new_count as u64);
        });
        let me = self.clone();
        let handler: crate::live::mcu::RespFn = Rc::new(move |h: &mut Host, p: &kiln_serial::serialhdl::Params| {
            let Some(new_count) = p.ext_clock else { return };
            let buttons = p.get("state").and_then(Value::as_bytes).unwrap_or(&[]).to_vec();
            let new_buttons = &buttons[buttons.len() - (new_count as usize).min(buttons.len())..];
            // Invoke callbacks with this event in main thread
            let btime = p.receive_time;
            let (invert, callbacks) = me.with(|g| (g.invert, g.callbacks.clone()));
            for &b in new_buttons {
                let button = b as i64 ^ invert;
                let changed = button ^ me.last_button.get();
                me.last_button.set(button);
                for &(mask, shift, cb) in &callbacks {
                    if changed & mask != 0 {
                        let state = (button & mask) >> shift;
                        h.reactor.register_callback("_buttons_state_lambda", move |h: &mut Host, _| h.debounce_button_handler(cb, btime, state != 0), NOW);
                    }
                }
            }
        });
        vec![crate::live::mcu::LiveResponse { name: "buttons_state".into(), oid: Some(oid as i64), pre: Some(pre), handler }]
    }
}

/// buttons.DebounceButton's state
pub struct Debounce {
    pub debounce_delay: f64,
    pub logical_state: Option<bool>,
    pub physical_state: Option<bool>,
    pub latest_eventtime: Option<f64>,
}

impl Debounce {
    // DebounceButton.__init__ (internal state)
    #[optimize(size)]
    pub fn new(debounce_delay: f64) -> Debounce {
        Debounce { debounce_delay, logical_state: None, physical_state: None, latest_eventtime: None }
    }
}

/// gcode_button.GCodeButton's runtime
pub struct GButton {
    pub c: sopt::GCodeButton,
    pub last_state: bool,
}

/// What a button callback runs: the module's handler, through a
/// DebounceButton (register_debounce_button) or directly (register_buttons)
pub struct Callback {
    pub debounce: Option<Debounce>,
    pub target: Target,
}

/// The module behind a button callback
#[derive(Clone, Copy)]
pub enum Target {
    /// GCodeButton.button_callback (gbuttons index)
    Gcode(usize),
    /// SwitchSensor._button_handler (hw_filament.rs, its sensor index)
    Switch(usize),
    /// EncoderSensor.encoder_event (hw_filament.rs, its sensor index)
    Encoder(usize),
}

/// buttons.MCU_ADC_buttons' runtime state
pub struct AdcButtonsRt {
    pub group: usize,
    pub last_button: Option<usize>,
    pub last_pressed: Option<usize>,
    pub last_debouncetime: f64,
}

/// The buttons and gcode_buttons (Host.opt.buttons)
#[derive(Default)]
pub struct Buttons {
    pub pb: Option<Object>,
    pub gbuttons: Vec<GButton>,
    /// the button callbacks by index (PrinterButtons' counter)
    pub callbacks: Vec<Option<Callback>>,
    pub adc: Vec<AdcButtonsRt>,
}

// buttons.load_config (PrinterButtons.__init__)
#[optimize(size)]
pub fn buttons_load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o: Object = Rc::new(sopt::buttons_config(p, config)?);
    super::modules(p).borrow_mut().x.opt.buttons.get_or_insert_with(Default::default).pb = Some(o.clone());
    Ok(o)
}

/// The MCU_buttons and MCU_ADC_buttons counts before a module's config
/// shape registers its buttons (`register_new_groups`)
#[optimize(size)]
pub fn groups_before(p: &Printer) -> (usize, usize) {
    // (the PrinterButtons buttons_load_config keeps: no traced lookup)
    let pbo = super::modules(p).borrow().x.opt.buttons.as_ref().and_then(|b| b.pb.clone());
    pbo.as_ref().and_then(|o| o.downcast_ref::<PrinterButtons>()).map(|pb| (pb.all_mcu_buttons.borrow().len(), pb.adc_buttons.borrow().len())).unwrap_or((0, 0))
}

/// The MCU objects of the MCU_buttons and MCU_ADC_buttons a config shape
/// made (after `before`), at the place of their config callback. false:
/// an ADC button on a pin that is not an MCU pin (a kiln-host limit, noted)
#[optimize(size)]
pub fn register_new_groups(p: &mut Printer, marks: &mut [usize], before: (usize, usize), section: &str) -> kiln_config::Result<bool> {
    let pbo = p.lookup_object("buttons")?;
    let pb = pbo.downcast_ref::<PrinterButtons>().expect("buttons object");
    let (nb, na) = before;
    let groups = pb.all_mcu_buttons.borrow().len();
    for group in nb..groups {
        let mcu_name = pb.all_mcu_buttons.borrow()[group].mcu.clone();
        let mcu = load::mcu_index(p, &mcu_name)?;
        let o = Rc::new(McuButtonsObj {
            pb: pbo.clone(),
            group,
            oid: Cell::new(None),
            ack_cmd: OnceCell::new(),
            ack_count: Arc::new(Mutex::new(0)),
            last_button: Cell::new(0),
        });
        load::register_gen_at(p, mcu, marks, o);
    }
    let adcs = pb.adc_buttons.borrow().len();
    for group in na..adcs {
        let mp = {
            let l = pb.adc_buttons.borrow();
            l[group].mcu_adc.clone()
        };
        let Some(pin) = mp.downcast_ref::<kiln_config::modules::core::McuPin>() else {
            load::build(p).borrow_mut().limits.push(format!("{section} on an ADC that is not an MCU pin"));
            return Ok(false);
        };
        let mcu = load::mcu_index(p, &pin.mcu)?;
        let adc = McuAdc::new(mcu, &pin.pin);
        adc.setup_adc_sample(sopt::ADC_REPORT_TIME, sopt::ADC_SAMPLE_TIME, sopt::ADC_SAMPLE_COUNT, sopt::ADC_BATCH_COUNT, 0., 1., 0);
        let i = {
            let b = super::modules(p);
            let mut b = b.borrow_mut();
            let st = b.x.opt.buttons.get_or_insert_with(Default::default);
            st.adc.push(AdcButtonsRt { group, last_button: None, last_pressed: None, last_debouncetime: 0. });
            st.adc.len() - 1
        };
        adc.setup_adc_callback(Rc::new(move |cx: &mut dyn std::any::Any, samples: &[(f64, f64)]| {
            load::host_of(cx).adc_buttons_callback(i, samples);
        }));
        load::register_gen_at(p, mcu, marks, adc);
    }
    Ok(true)
}

/// Sets what a button callback index calls (PrinterButtons' callbacks)
#[optimize(size)]
pub fn set_callback(p: &Printer, cb: usize, target: Callback) {
    let b = super::modules(p);
    let mut b = b.borrow_mut();
    let st = b.x.opt.buttons.get_or_insert_with(Default::default);
    if st.callbacks.len() <= cb {
        st.callbacks.resize_with(cb + 1, || None);
    }
    st.callbacks[cb] = Some(target);
}

// gcode_button.load_config_prefix (GCodeButton.__init__): the MCU objects
// a new MCU_buttons or MCU_ADC_buttons makes, at the place of their
// config callback
#[optimize(size)]
pub fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let mut marks = load::gen_marks(p);
    let before = groups_before(p);
    let c = sopt::gcode_button_config(p, config)?;
    if !register_new_groups(p, &mut marks, before, config.get_name())? {
        return Ok(Rc::new(c));
    }
    let gi = {
        let b = super::modules(p);
        let mut b = b.borrow_mut();
        let st = b.x.opt.buttons.get_or_insert_with(Default::default);
        st.gbuttons.push(GButton { c: c.clone(), last_state: false });
        st.gbuttons.len() - 1
    };
    set_callback(p, c.index, Callback { debounce: Some(Debounce::new(c.debounce_delay)), target: Target::Gcode(gi) });
    p.gcode.set_mux_handler("QUERY_BUTTON", &kiln_config::PyVal::Str(c.name.clone()), kiln_config::gcode_commands::Cmd::Ported("QUERY_BUTTON"))?;
    Ok(Rc::new(c))
}

impl Host {
    #[optimize(size)]
    fn btn(&mut self) -> &mut Buttons {
        self.opt.buttons.as_mut().expect("[gcode_button]")
    }

    /// A button callback `cb` (buttons_state or an ADC button): its
    /// DebounceButton.button_handler, or the module's callback directly
    #[optimize(size)]
    pub fn debounce_button_handler(&mut self, cb: usize, eventtime: f64, state: bool) {
        let c = self.btn().callbacks[cb].as_mut().expect("button callback");
        let Some(d) = c.debounce.as_mut() else {
            let t = c.target;
            return self.button_target(t, eventtime, state);
        };
        // DebounceButton.button_handler(eventtime, state)
        d.physical_state = Some(state);
        d.latest_eventtime = Some(eventtime);
        // if there would be no state transition, ignore the event:
        if d.logical_state == d.physical_state {
            return;
        }
        let trigger_time = eventtime + d.debounce_delay;
        self.reactor.register_callback("_debounce_event", move |h: &mut Host, et| h.debounce_event(cb, et), trigger_time);
    }

    // DebounceButton._debounce_event(eventtime)
    #[optimize(size)]
    fn debounce_event(&mut self, cb: usize, eventtime: f64) {
        let c = self.btn().callbacks[cb].as_mut().expect("button callback");
        let t = c.target;
        let d = c.debounce.as_mut().expect("debounced callback");
        // if there would be no state transition, ignore the event:
        if d.logical_state == d.physical_state {
            return;
        }
        // if there were more recent events, they supersede this one:
        if let Some(latest) = d.latest_eventtime
            && (eventtime - d.debounce_delay) < latest
        {
            return;
        }
        // enact state transition and trigger action
        d.logical_state = d.physical_state;
        let (latest, state) = (d.latest_eventtime.unwrap_or(0.), d.logical_state.unwrap_or(false));
        self.button_target(t, latest, state);
    }

    /// The button action of a callback's module
    #[optimize(size)]
    fn button_target(&mut self, t: Target, eventtime: f64, state: bool) {
        match t {
            Target::Gcode(i) => self.gcode_button_callback(i, eventtime, state),
            Target::Switch(i) => self.switch_sensor_button_handler(i, eventtime, state),
            Target::Encoder(i) => self.encoder_sensor_event(i, eventtime, state),
        }
    }

    // GCodeButton.button_callback(eventtime, state)
    #[optimize(size)]
    fn gcode_button_callback(&mut self, cb: usize, _eventtime: f64, state: bool) {
        let b = &mut self.btn().gbuttons[cb];
        b.last_state = state;
        let t = if state { b.c.press_template.clone() } else { b.c.release_template.clone() };
        match super::pkg_j::render(self, &t.name, &t.script, super::pkg_j::Ctx::Plain) {
            Ok(commands) => {
                if commands.trim().is_empty() {
                    return;
                }
                if let Err(e) = self.run_script(&commands) {
                    super::pkg_j::log_exception("Script running error", &e.0);
                }
            }
            Err(e) => super::pkg_j::log_exception("Script running error", &e.0),
        }
    }

    // MCU_ADC_buttons.adc_callback(samples)
    #[optimize(size)]
    fn adc_buttons_callback(&mut self, i: usize, samples: &[(f64, f64)]) {
        let (pb, group) = {
            let b = self.btn();
            (b.pb.clone().expect("buttons object"), b.adc[i].group)
        };
        let pbr = pb.downcast_ref::<PrinterButtons>().expect("buttons object");
        let (pullup, min_value, max_value, buttons) = {
            let l = pbr.adc_buttons.borrow();
            let a = &l[group];
            (a.pullup, a.min_value, a.max_value, a.buttons.clone())
        };
        for &(read_time, read_value) in samples {
            let adc = kiln_motion::py::max2(0.00001, kiln_motion::py::min2(0.99999, read_value));
            let value = pullup * adc / (1.0 - adc);
            // Determine button pressed
            let mut btn = None;
            if min_value <= value && value <= max_value {
                btn = buttons.iter().position(|&(lo, hi, _)| lo < value && value < hi);
            }
            let st = &mut self.btn().adc[i];
            // If the button changed, due to noise or pressing:
            if btn != st.last_button {
                // reset the debouncing timer
                st.last_debouncetime = read_time;
            }
            // button debounce check & new button pressed
            if (read_time - st.last_debouncetime) >= ADC_DEBOUNCE_TIME && st.last_button == btn && st.last_pressed != btn {
                // release last_pressed
                if let Some(lp) = st.last_pressed.take() {
                    self.adc_call_button(buttons[lp].2, false);
                }
                if let Some(b) = btn {
                    self.adc_call_button(buttons[b].2, true);
                    self.btn().adc[i].last_pressed = btn;
                }
            }
            self.btn().adc[i].last_button = btn;
        }
    }

    // MCU_ADC_buttons.call_button(button, state): the callback gets the
    // reactor's eventtime
    #[optimize(size)]
    fn adc_call_button(&mut self, cb: usize, state: bool) {
        self.reactor.register_callback("_adc_call_button_lambda", move |h: &mut Host, e| h.debounce_button_handler(cb, e, state), NOW);
    }

    /// GCodeButton.get_status; None: not a gcode_button
    #[optimize(size)]
    pub fn gcode_button_status(&self, name: &str) -> Option<PyVal> {
        let short = name.strip_prefix("gcode_button ")?;
        let b = self.opt.buttons.as_ref()?.gbuttons.iter().find(|b| b.c.name == short.split(' ').last().unwrap_or(""))?;
        Some(PyVal::dict(vec![("state", PyVal::str(if b.last_state { "PRESSED" } else { "RELEASED" }))]))
    }

    // GCodeButton.cmd_QUERY_BUTTON
    #[optimize(size)]
    pub fn cmd_query_button(&mut self, _gcmd: &GCodeCommand) -> CResult {
        let v = self.mux_value.clone().unwrap_or_default();
        let b = self.btn().gbuttons.iter().find(|b| b.c.name == v).ok_or_else(|| crate::gcode::cerr(format!("kiln-host: no gcode_button '{v}'")))?;
        let msg = format!("{}: {}", b.c.name, if b.last_state { "PRESSED" } else { "RELEASED" });
        self.respond_info(&msg, true);
        Ok(())
    }
}
