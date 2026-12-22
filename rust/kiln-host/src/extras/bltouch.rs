//! Batch hw: extras/bltouch.py, a BLTouch as the printer's probe
//! (BLTouchProbe with probe.py's helpers: the probe object is
//! pkg_m2.probe, its `blt` the BLTouch's own state). The control pin is a
//! soft PWM pin sending the BLTouch's pulse widths; the sensor pin is an
//! MCU endstop. Klippy refuses it next to Kiln's [probe] (QUERY_PROBE
//! registered twice; kiln-config's error); this runs on a config without
//! it.

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::hw_probe::BLTouch as Config;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::GCodeCommand;
use kiln_motion::py;
use kiln_motion::toolhead;
use kiln_serial::log;

use super::output_pin::{mcu_pins, new_pwm, register_gens};
use super::probe::Multi;
use crate::endstop::Completion;
use crate::gcode::{cerr, CResult};
use crate::load;
use crate::mcu_pins::McuPwm;
use crate::printer::Host;

/// bltouch.SIGNAL_PERIOD
const SIGNAL_PERIOD: f64 = 0.020;
/// bltouch.TEST_TIME (5 * 60.)
const TEST_TIME: f64 = 5. * 60.;
const RETRY_RESET_TIME: f64 = 1.;
const ENDSTOP_REST_TIME: f64 = 0.001;
const ENDSTOP_SAMPLE_TIME: f64 = 0.000015;
const ENDSTOP_SAMPLE_COUNT: i64 = 4;

/// bltouch.MIN_CMD_TIME (5 * SIGNAL_PERIOD, as Python computes it)
#[optimize(size)]
fn min_cmd_time() -> f64 {
    5. * SIGNAL_PERIOD
}

/// bltouch.Commands (name, pulse width)
const COMMANDS: &[(&str, f64)] = &[
    ("pin_down", 0.000650),
    ("touch_mode", 0.001165),
    ("pin_up", 0.001475),
    ("self_test", 0.001780),
    ("reset", 0.002190),
    ("set_5V_output_mode", 0.001988),
    ("set_OD_output_mode", 0.002091),
    ("output_mode_store", 0.001884),
];

#[optimize(size)]
fn command_width(cmd: &str) -> Option<f64> {
    COMMANDS.iter().find(|(n, _)| *n == cmd).map(|(_, w)| *w)
}

/// BLTouchProbe's own state
pub struct BlTouch {
    pub mcu_pwm: Rc<McuPwm>,
    pub mcu: usize,
    pub probe_touch_mode: bool,
    pub output_mode: Option<String>,
    pub pin_up_not_triggered: bool,
    pub pin_up_touch_triggered: bool,
    pub pin_move_time: f64,
    pub next_cmd_time: f64,
    pub action_end_time: f64,
    pub next_test_time: f64,
    /// wait_trigger_complete (the _wait_for_trigger callback's completion)
    pub wait_trigger_complete: Option<kiln_reactor::Completion<()>>,
}

// bltouch.load_config (PrinterBLTouch.__init__, add_object('probe'))
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("bltouch").load_config.unwrap())(p, config)?;
    let c = o.downcast_ref::<Config>().expect("bltouch's shape");
    // ppins.setup_pin('pwm', control_pin) before the sensor's endstop
    let Some((pins, multi)) = mcu_pins(p, &c.mcu_pwm, config.get_name())? else {
        return Err(load::not_ported("a bltouch control_pin that is not an MCU pin"));
    };
    let mcu = pins[0].0;
    let pwm = new_pwm(&pins, multi);
    pwm.setup_max_duration(0.);
    pwm.setup_cycle_time(SIGNAL_PERIOD, false);
    register_gens(p, pwm.gens());
    load::ported(p, &["QUERY_PROBE", "PROBE", "PROBE_ACCURACY", "Z_OFFSET_APPLY_PROBE", "PROBE_CALIBRATE", "BLTOUCH_DEBUG", "BLTOUCH_STORE"])?;
    let blt = BlTouch {
        mcu_pwm: pwm,
        mcu,
        probe_touch_mode: c.probe_touch_mode,
        output_mode: c.output_mode.clone(),
        pin_up_not_triggered: c.pin_up_not_triggered,
        pin_up_touch_triggered: c.pin_up_touch_triggered,
        pin_move_time: c.pin_move_time,
        next_cmd_time: 0.,
        action_end_time: 0.,
        next_test_time: 0.,
        wait_trigger_complete: None,
    };
    super::probe::load_probe(p, config, &c.mcu_endstop, &c.offsets, &c.params, c.stow_on_each_sample, c.z_min_position, Some(blt))?;
    load::on(p, "klippy:connect", |h, _| h.blt_handle_connect().map_err(load::cmd_err));
    Ok(o)
}

impl Host {
    #[optimize(size)]
    fn blt(&mut self) -> &mut BlTouch {
        self.pkg_m2.probe.as_mut().and_then(|p| p.blt.as_mut()).expect("bltouch")
    }

    /// the BLTouch's sensor endstop, if the probe is a BLTouch
    #[optimize(size)]
    pub fn blt_endstop(&self) -> Option<usize> {
        self.pkg_m2.probe.as_ref().filter(|p| p.blt.is_some()).map(|p| p.endstop)
    }

    // BLTouchProbe._handle_connect
    #[optimize(size)]
    fn blt_handle_connect(&mut self) -> CResult {
        self.blt_sync_mcu_print_time();
        self.blt().next_cmd_time += 0.200;
        let mode = self.blt().output_mode.clone();
        self.blt_set_output_mode(mode.as_deref())?;
        let r = self.blt_raise_probe().and_then(|_| self.blt_verify_raise_probe());
        match r {
            Err(e) if !crate::gcode::is_internal(&e) => {
                log::warning(&format!("BLTouch raise probe error: {}", e.0));
                Ok(())
            }
            r => r,
        }
    }

    // BLTouchProbe._sync_mcu_print_time
    #[optimize(size)]
    fn blt_sync_mcu_print_time(&mut self) {
        let curtime = self.monotonic();
        let m = self.blt().mcu;
        let mcu = self.mcu_arc(m);
        let est_time = mcu.estimated_print_time(curtime);
        let b = self.blt();
        b.next_cmd_time = py::max2(b.next_cmd_time, est_time + min_cmd_time());
    }

    // BLTouchProbe._sync_print_time
    #[optimize(size)]
    fn blt_sync_print_time(&mut self) -> CResult {
        let print_time = self.mh.th.get_last_move_time();
        let next = self.blt().next_cmd_time;
        if next > print_time {
            toolhead::dwell(self, next - print_time);
        } else {
            self.blt().next_cmd_time = print_time;
        }
        Ok(())
    }

    // BLTouchProbe._send_cmd
    #[optimize(size)]
    fn blt_send_cmd(&mut self, cmd: &str, duration: f64) -> CResult {
        let (m, pwm, next) = {
            let b = self.blt();
            (b.mcu, b.mcu_pwm.clone(), b.next_cmd_time)
        };
        let mcu = self.mcu_arc(m);
        let mut cmd_clock = mcu.clocksync.print_time_to_clock(next);
        let pulse = ((duration - min_cmd_time()) / SIGNAL_PERIOD).trunc() * SIGNAL_PERIOD;
        cmd_clock += mcu.seconds_to_clock(py::max2(min_cmd_time(), pulse));
        let end_time = mcu.clocksync.clock_to_print_time(cmd_clock as f64);
        let width = command_width(cmd).expect("bltouch command");
        pwm.set_pwm(&*mcu, next, width / SIGNAL_PERIOD)?;
        pwm.set_pwm(&*mcu, end_time, 0.)?;
        let b = self.blt();
        b.action_end_time = next + duration;
        b.next_cmd_time = py::max2(b.action_end_time, end_time + min_cmd_time());
        Ok(())
    }

    // BLTouchProbe._verify_state
    #[optimize(size)]
    fn blt_verify_state(&mut self, triggered: bool) -> Result<bool, kiln_motion::CommandError> {
        let e = self.blt_endstop().expect("bltouch");
        let at = self.blt().action_end_time;
        self.home_start(e, at, ENDSTOP_SAMPLE_TIME, ENDSTOP_SAMPLE_COUNT, ENDSTOP_REST_TIME, triggered).map_err(cerr)?;
        match self.home_wait(e, at + 0.100) {
            Ok(trigger_time) => Ok(trigger_time > 0.),
            Err(_) => Ok(false),
        }
    }

    // BLTouchProbe._raise_probe
    #[optimize(size)]
    fn blt_raise_probe(&mut self) -> CResult {
        self.blt_sync_mcu_print_time();
        if !self.blt().pin_up_not_triggered {
            self.blt_send_cmd("reset", min_cmd_time())?;
        }
        let t = self.blt().pin_move_time;
        self.blt_send_cmd("pin_up", t)
    }

    // BLTouchProbe._verify_raise_probe
    #[optimize(size)]
    fn blt_verify_raise_probe(&mut self) -> CResult {
        if !self.blt().pin_up_not_triggered {
            // No way to verify - just assume it is raised
            return Ok(());
        }
        for retry in 0..3 {
            let success = self.blt_verify_state(false)?;
            if success {
                // The "probe raised" test completed successfully
                break;
            }
            if retry >= 2 {
                return Err(cerr("BLTouch failed to raise probe"));
            }
            let msg = "Failed to verify BLTouch probe is raised; retrying.";
            self.respond_info(msg, true);
            self.blt_sync_mcu_print_time();
            self.blt_send_cmd("reset", RETRY_RESET_TIME)?;
            let t = self.blt().pin_move_time;
            self.blt_send_cmd("pin_up", t)?;
        }
        Ok(())
    }

    // BLTouchProbe._lower_probe
    #[optimize(size)]
    fn blt_lower_probe(&mut self) -> CResult {
        self.blt_test_sensor()?;
        self.blt_sync_print_time()?;
        let t = self.blt().pin_move_time;
        self.blt_send_cmd("pin_down", t)?;
        if self.blt().probe_touch_mode {
            self.blt_send_cmd("touch_mode", min_cmd_time())?;
        }
        Ok(())
    }

    // BLTouchProbe._test_sensor
    #[optimize(size)]
    fn blt_test_sensor(&mut self) -> CResult {
        if !self.blt().pin_up_touch_triggered {
            return Ok(());
        }
        let print_time = self.mh.th.get_last_move_time();
        if print_time < self.blt().next_test_time {
            self.blt().next_test_time = print_time + TEST_TIME;
            return Ok(());
        }
        // Raise the bltouch probe and test if probe is raised
        self.blt_sync_print_time()?;
        for retry in 0..3 {
            let t = self.blt().pin_move_time;
            self.blt_send_cmd("pin_up", t)?;
            self.blt_send_cmd("touch_mode", min_cmd_time())?;
            let success = self.blt_verify_state(true)?;
            self.blt_sync_print_time()?;
            if success {
                // The "bltouch connection" test completed successfully
                self.blt().next_test_time = print_time + TEST_TIME;
                return Ok(());
            }
            let msg = "BLTouch failed to verify sensor state";
            if retry >= 2 {
                return Err(cerr(msg));
            }
            self.respond_info(&format!("{msg}; retrying."), true);
            self.blt_send_cmd("reset", RETRY_RESET_TIME)?;
        }
        Ok(())
    }

    // BLTouchProbe._probe_prepare
    #[optimize(size)]
    fn blt_probe_prepare(&mut self) -> CResult {
        let m = self.probe_multi();
        if m == Multi::Off || m == Multi::First {
            self.blt_lower_probe()?;
            if m == Multi::First {
                self.set_probe_multi(Multi::On);
            }
        }
        self.blt_sync_print_time()
    }

    /// BLTouchProbe.home_start: a shorter rest time, and the
    /// _wait_for_trigger callback
    #[optimize(size)]
    pub fn blt_home_start(
        &mut self,
        e: usize,
        print_time: f64,
        sample_time: f64,
        sample_count: i64,
        rest_time: f64,
        triggered: bool,
    ) -> Result<Completion, String> {
        let rest_time = py::min2(rest_time, ENDSTOP_REST_TIME);
        let finish_home_complete = self.home_start(e, print_time, sample_time, sample_count, rest_time, triggered)?;
        let rc = self.trigger_rcomp(e);
        let tc = finish_home_complete.clone();
        let w = self.reactor.register_callback(
            "_wait_for_trigger",
            move |h: &mut Host, _| {
                // BLTouchProbe._wait_for_trigger
                if let Some(rc) = &rc {
                    while tc.get().is_none() {
                        if rc.wait(h, kiln_reactor::NEVER).is_err() {
                            break;
                        }
                    }
                }
                if h.probe_multi() == Multi::Off
                    && let Err(e) = h.blt_raise_probe()
                {
                    log::exception("Reactor callback error", "CommandError", &e.0);
                }
            },
            kiln_reactor::NOW,
        );
        self.blt().wait_trigger_complete = Some(w);
        Ok(finish_home_complete)
    }

    // BLTouchProbe._probe_finish
    #[optimize(size)]
    fn blt_probe_finish(&mut self) -> CResult {
        if let Some(w) = self.blt().wait_trigger_complete.clone() {
            let _ = w.wait(self, kiln_reactor::NEVER);
        }
        if self.probe_multi() == Multi::Off {
            self.blt_verify_raise_probe()?;
        }
        self.blt_sync_print_time()
    }

    /// BLTouchProbe.run_probe
    #[optimize(size)]
    pub fn blt_run_probe(&mut self, gcmd: &GCodeCommand) -> CResult {
        self.blt_probe_prepare()?;
        if let Err(e) = self.probe_descend_pub(gcmd) {
            if !crate::gcode::is_internal(&e) {
                self.blt_probe_finish()?;
            }
            return Err(e);
        }
        self.blt_probe_finish()
    }

    /// BLTouchProbe.end_probe_session's raise (stow_on_each_sample off)
    #[optimize(size)]
    pub fn blt_end_session(&mut self) -> CResult {
        self.blt_sync_print_time()?;
        self.blt_raise_probe()?;
        self.blt_verify_raise_probe()?;
        self.blt_sync_print_time()?;
        self.set_probe_multi(Multi::Off);
        Ok(())
    }

    // BLTouchProbe._set_output_mode
    #[optimize(size)]
    fn blt_set_output_mode(&mut self, mode: Option<&str>) -> CResult {
        // If this is inadvertently/purposely issued for a
        // BLTOUCH pre V3.0 and clones:
        //   No reaction at all.
        let Some(mode) = mode else { return Ok(()) };
        log::info(&format!("BLTouch set output mode: {mode}"));
        self.blt_sync_mcu_print_time();
        if mode == "5V" {
            self.blt_send_cmd("set_5V_output_mode", min_cmd_time())?;
        }
        if mode == "OD" {
            self.blt_send_cmd("set_OD_output_mode", min_cmd_time())?;
        }
        Ok(())
    }

    // BLTouchProbe._store_output_mode
    #[optimize(size)]
    fn blt_store_output_mode(&mut self, mode: &str) -> CResult {
        log::info(&format!("BLTouch store output mode: {mode}"));
        self.blt_sync_print_time()?;
        let m = min_cmd_time();
        self.blt_send_cmd("pin_down", m)?;
        self.blt_send_cmd(if mode == "5V" { "set_5V_output_mode" } else { "set_OD_output_mode" }, m)?;
        self.blt_send_cmd("output_mode_store", m)?;
        self.blt_send_cmd(if mode == "5V" { "set_5V_output_mode" } else { "set_OD_output_mode" }, m)?;
        self.blt_send_cmd("pin_up", m)
    }

    // BLTouchProbe.cmd_BLTOUCH_DEBUG
    #[optimize(size)]
    fn cmd_bltouch_debug(&mut self, gcmd: &GCodeCommand) -> CResult {
        let cmd = gcmd.get_command_parameters().get("COMMAND").cloned();
        let Some(cmd) = cmd.filter(|c| command_width(c).is_some()) else {
            let mut names: Vec<&str> = COMMANDS.iter().map(|(n, _)| *n).collect();
            kiln_py::sort(&mut names);
            self.respond_info(&format!("BLTouch commands: {}", names.join(", ")), true);
            return Ok(());
        };
        self.respond_info(&format!("Sending BLTOUCH_DEBUG COMMAND={cmd}"), true);
        self.blt_sync_print_time()?;
        let t = self.blt().pin_move_time;
        self.blt_send_cmd(&cmd, t)?;
        self.blt_sync_print_time()
    }

    // BLTouchProbe.cmd_BLTOUCH_STORE
    #[optimize(size)]
    fn cmd_bltouch_store(&mut self, gcmd: &GCodeCommand) -> CResult {
        let cmd = gcmd.get_command_parameters().get("MODE").cloned();
        let Some(cmd) = cmd.filter(|c| c == "5V" || c == "OD") else {
            self.respond_info("BLTouch output modes: 5V, OD", true);
            return Ok(());
        };
        self.respond_info(&format!("Storing BLTouch output mode: {cmd}"), true);
        self.blt_sync_print_time()?;
        self.blt_store_output_mode(&cmd)?;
        self.blt_sync_print_time()
    }
}

/// The BLTouch's own commands (probe::command)
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    h.blt_endstop()?;
    Some(match name {
        "BLTOUCH_DEBUG" => h.cmd_bltouch_debug(gcmd),
        "BLTOUCH_STORE" => h.cmd_bltouch_store(gcmd),
        _ => return None,
    })
}
