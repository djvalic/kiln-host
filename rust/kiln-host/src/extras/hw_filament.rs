//! extras/filament_switch_sensor.py's SwitchSensor and
//! extras/filament_motion_sensor.py's EncoderSensor (batch hw): a switch
//! or an encoder on an MCU's buttons, each with a RunoutHelper
//! (filament_switch_sensor.rs: the events, the commands, the status). The
//! config is kiln-config's shape (modules/hw.rs); the buttons are
//! buttons.rs's MCU_buttons (a switch through a DebounceButton, an encoder
//! directly).
//!
//! The encoder's runout check is a reactor timer started by
//! idle_timeout:printing and stopped by idle_timeout:ready and :idle
//! (idle_timeout.rs `event_timers`); it compares the extruder's past
//! position (stepcompress_find_past_position at the estimated print time)
//! with the position of the last encoder pulse plus detection_length.

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::hw;
use kiln_config::printer::{Object, Printer};
use kiln_config::{PyVal as CPyVal, Result};

use super::buttons::{self, Callback, Debounce, Target};
use super::filament_switch_sensor::{RunoutHelper, RunoutRef};
use crate::load;
use crate::printer::{EsKey, Host};

/// filament_motion_sensor.CHECK_RUNOUT_TIMEOUT
const CHECK_RUNOUT_TIMEOUT: f64 = 0.250;

/// A filament_switch_sensor or filament_motion_sensor
pub struct FilamentSensor {
    /// config.get_name()
    pub full_name: String,
    pub runout_helper: RunoutHelper,
    /// filament_motion_sensor's state (None: a switch sensor)
    pub encoder: Option<Encoder>,
}

/// filament_motion_sensor.EncoderSensor's state
pub struct Encoder {
    pub extruder_name: String,
    pub detection_length: f64,
    /// self.extruder (klippy:ready)
    pub extruder: Option<EsKey>,
    pub filament_runout_pos: Option<f64>,
    pub timer: Option<kiln_reactor::Timer<Host>>,
}

/// The sensor's commands and klippy:ready (RunoutHelper.__init__'s part)
#[optimize(size)]
fn add_sensor(p: &mut Printer, full_name: &str, rh: &kiln_config::modules::kiln::RunoutHelper, encoder: Option<Encoder>) -> Result<usize> {
    let i = {
        let b = super::modules(p);
        let mut b = b.borrow_mut();
        let st = &mut b.x.pkg_hw.sensors;
        st.push(FilamentSensor { full_name: full_name.to_string(), runout_helper: RunoutHelper::new(rh), encoder });
        st.len() - 1
    };
    for cmd in ["QUERY_FILAMENT_SENSOR", "SET_FILAMENT_SENSOR"] {
        p.gcode.set_mux_handler(cmd, &CPyVal::Str(rh.name.clone()), Cmd::Ported(cmd))?;
    }
    // RunoutHelper._handle_ready
    load::on_with(p, "klippy:ready", move |h, _| {
        let now = h.monotonic();
        h.pkg_hw.sensors[i].runout_helper.handle_ready(now);
        Ok(())
    });
    Ok(i)
}

// filament_switch_sensor.load_config_prefix (SwitchSensor.__init__)
#[optimize(size)]
pub fn switch_load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let mut marks = load::gen_marks(p);
    let before = buttons::groups_before(p);
    let c = hw::filament_switch_sensor_config(p, config)?;
    buttons::register_new_groups(p, &mut marks, before, config.get_name())?;
    let i = add_sensor(p, config.get_name(), &c.runout_helper, None)?;
    buttons::set_callback(p, c.callback, Callback { debounce: Some(Debounce::new(c.debounce_delay)), target: Target::Switch(i) });
    Ok(Rc::new(c))
}

// filament_motion_sensor.load_config_prefix (EncoderSensor.__init__)
#[optimize(size)]
pub fn motion_load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let mut marks = load::gen_marks(p);
    let before = buttons::groups_before(p);
    let c = hw::filament_motion_sensor_config(p, config)?;
    buttons::register_new_groups(p, &mut marks, before, config.get_name())?;
    let enc = Encoder { extruder_name: c.extruder.clone(), detection_length: c.detection_length, extruder: None, filament_runout_pos: None, timer: None };
    let i = add_sensor(p, config.get_name(), &c.runout_helper, Some(enc))?;
    buttons::set_callback(p, c.callback, Callback { debounce: None, target: Target::Encoder(i) });
    // EncoderSensor._handle_ready
    load::on_with(p, "klippy:ready", move |h, _| h.encoder_handle_ready(i));
    Ok(Rc::new(c))
}

impl Host {
    #[optimize(size)]
    fn encoder(&mut self, i: usize) -> &mut Encoder {
        self.pkg_hw.sensors[i].encoder.as_mut().expect("filament_motion_sensor")
    }

    // SwitchSensor._button_handler(eventtime, state)
    #[optimize(size)]
    pub fn switch_sensor_button_handler(&mut self, i: usize, eventtime: f64, state: bool) {
        self.runout_note_filament_present(RunoutRef::Hw(i), eventtime, state);
    }

    // EncoderSensor._handle_ready
    #[optimize(size)]
    fn encoder_handle_ready(&mut self, i: usize) -> Result<()> {
        let name = self.encoder(i).extruder_name.clone();
        // printer.lookup_object(self.extruder_name): an extruder or an
        // extruder_stepper (both have find_past_position)
        let key = match name.strip_prefix("extruder_stepper ") {
            Some(n) => self.es_key(n.split_whitespace().last().unwrap_or("")),
            None => self.es_key(&name),
        };
        let Some(key) = key else {
            return Err(load::not_ported(format!("filament_motion_sensor's extruder '{name}' (not an extruder or extruder_stepper)")));
        };
        self.encoder(i).extruder = Some(key);
        let now = self.monotonic();
        self.encoder_update_filament_runout_pos(i, now);
        let t = self.reactor.register_timer("_extruder_pos_update_event", Rc::new(move |h: &mut Host, et| h.encoder_pos_update_event(i, et)), kiln_reactor::NEVER);
        self.encoder(i).timer = Some(t.clone());
        // idle_timeout:printing / :ready / :idle (_handle_printing,
        // _handle_not_printing)
        if let Some(idle) = &self.idle {
            let mut l = idle.live.borrow_mut();
            l.event_timers.push(t);
            l.event_reactor = Some(self.reactor.clone());
        }
        Ok(())
    }

    // EncoderSensor._update_filament_runout_pos(eventtime)
    #[optimize(size)]
    fn encoder_update_filament_runout_pos(&mut self, i: usize, eventtime: f64) {
        let pos = self.encoder_get_extruder_pos(i, eventtime);
        let e = self.encoder(i);
        e.filament_runout_pos = Some(pos + e.detection_length);
    }

    // EncoderSensor._get_extruder_pos(eventtime)
    #[optimize(size)]
    fn encoder_get_extruder_pos(&mut self, i: usize, eventtime: f64) -> f64 {
        let print_time = super::pkg_o::estimated_print_time(self, eventtime);
        let key = self.encoder(i).extruder.expect("extruder looked up");
        self.extruder_find_past_position(key, print_time)
    }

    /// PrinterExtruder.find_past_position(print_time) (ExtruderStepper's:
    /// the stepper's get_past_mcu_position, mcu_to_commanded_position)
    #[optimize(size)]
    pub fn extruder_find_past_position(&self, key: EsKey, print_time: f64) -> f64 {
        let w = self.w.borrow();
        let st = &w.steppers[self.es(key).stepper];
        let mcu = w.mcus[st.mcu].mcu.as_ref().expect("MCU connected");
        let clock = mcu.clocksync.print_time_to_clock(print_time);
        let mcu_pos = st.sc.find_past_position(clock as u64);
        st.mcu_to_commanded_position(mcu_pos)
    }

    // EncoderSensor._extruder_pos_update_event(eventtime)
    #[optimize(size)]
    fn encoder_pos_update_event(&mut self, i: usize, eventtime: f64) -> f64 {
        let extruder_pos = self.encoder_get_extruder_pos(i, eventtime);
        // Check for filament runout
        let runout_pos = self.encoder(i).filament_runout_pos.unwrap_or(0.);
        self.runout_note_filament_present(RunoutRef::Hw(i), eventtime, extruder_pos < runout_pos);
        eventtime + CHECK_RUNOUT_TIMEOUT
    }

    // EncoderSensor.encoder_event(eventtime, state)
    #[optimize(size)]
    pub fn encoder_sensor_event(&mut self, i: usize, eventtime: f64, _state: bool) {
        if self.encoder(i).extruder.is_some() {
            self.encoder_update_filament_runout_pos(i, eventtime);
            // Check for filament insertion
            // Filament is always assumed to be present on an encoder event
            self.runout_note_filament_present(RunoutRef::Hw(i), eventtime, true);
        }
    }
}
