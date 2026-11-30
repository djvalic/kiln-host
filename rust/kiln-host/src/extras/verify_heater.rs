//! verify_heater.py: HeaterCheck, the check_event state machine (thermal
//! runaway / heater not heating). handle_connect returns in batch mode
//! (debugoutput), as klippy's: no check runs then. Elsewhere its timer is
//! package H's (pkg_h::State.timers; the heater replay runs them).

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::heaters::HeaterCheck as CheckConfig;
use kiln_config::printer::{Object, Printer};
use kiln_config::Result;
use kiln_motion::py;

use super::heaters::Heater;
use super::pkg_h::{self, State, NEVER};
use crate::load;

pub const HINT_THERMAL: &str = "\nSee the 'verify_heater' section in docs/Config_Reference.md\nfor the parameters that control this check.\n";

/// verify_heater.HeaterCheck
pub struct HeaterCheck {
    pub heater_name: String,
    /// the heater (pheaters.lookup_heater at connect)
    pub heater: Option<usize>,
    pub hysteresis: f64,
    pub max_error: f64,
    pub heating_gain: f64,
    pub check_gain_time: f64,
    pub approaching_target: bool,
    pub starting_approach: bool,
    pub last_target: f64,
    pub goal_temp: f64,
    pub error: f64,
    pub goal_systime: f64,
    /// check_timer: an index into State.timers
    pub check_timer: Option<usize>,
}

/// What check_event asks of its caller
pub enum Check {
    /// the timer's next waketime
    Next(f64),
    /// heater_fault: printer.invoke_shutdown(msg), then NEVER
    Fault(String),
}

impl HeaterCheck {
    // HeaterCheck.__init__ (the config reads are the shape's)
    fn new(c: &CheckConfig) -> HeaterCheck {
        HeaterCheck {
            heater_name: c.heater_name.clone(),
            heater: None,
            hysteresis: c.hysteresis,
            max_error: c.max_error,
            heating_gain: c.heating_gain,
            check_gain_time: c.check_gain_time,
            approaching_target: false,
            starting_approach: false,
            last_target: 0.,
            goal_temp: 0.,
            error: 0.,
            goal_systime: NEVER,
            check_timer: None,
        }
    }

    // HeaterCheck.check_event (est_print_time: the heater MCU's
    // estimated_print_time(eventtime))
    pub fn check_event(&mut self, heater: &Heater, st_log: &dyn Fn(&str, &str), eventtime: f64, est_print_time: f64) -> Check {
        let (temp, target) = heater.get_temp(est_print_time);
        if temp >= target - self.hysteresis || target <= 0. {
            // Temperature near target - reset checks
            if self.approaching_target && py::truthy(target) {
                st_log("INFO", &format!("Heater {} within range of {}", self.heater_name, py::fmt_f(target, 3)));
            }
            self.approaching_target = false;
            self.starting_approach = false;
            if temp <= target + self.hysteresis {
                self.error = 0.;
            }
            self.last_target = target;
            return Check::Next(eventtime + 1.);
        }
        self.error += (target - self.hysteresis) - temp;
        if !self.approaching_target {
            if target != self.last_target {
                // Target changed - reset checks
                st_log("INFO", &format!("Heater {} approaching new target of {}", self.heater_name, py::fmt_f(target, 3)));
                self.approaching_target = true;
                self.starting_approach = true;
                self.goal_temp = temp + self.heating_gain;
                self.goal_systime = eventtime + self.check_gain_time;
            } else if self.error >= self.max_error {
                // Failure due to inability to maintain target temperature
                return self.heater_fault(st_log);
            }
        } else if temp >= self.goal_temp {
            // Temperature approaching target - reset checks
            self.starting_approach = false;
            self.error = 0.;
            self.goal_temp = temp + self.heating_gain;
            self.goal_systime = eventtime + self.check_gain_time;
        } else if eventtime >= self.goal_systime {
            // Temperature is no longer approaching target
            self.approaching_target = false;
            st_log("INFO", &format!("Heater {} no longer approaching target {}", self.heater_name, py::fmt_f(target, 3)));
        } else if self.starting_approach {
            self.goal_temp = py::min2(self.goal_temp, temp + self.heating_gain);
        }
        self.last_target = target;
        Check::Next(eventtime + 1.)
    }

    // HeaterCheck.heater_fault
    fn heater_fault(&self, st_log: &dyn Fn(&str, &str)) -> Check {
        let msg = format!("Heater {} not heating at expected rate", self.heater_name);
        st_log("ERROR", &msg);
        Check::Fault(format!("{msg}{HINT_THERMAL}"))
    }
}

impl State {
    /// A HeaterCheck's timer callback: check_event of check `c`
    pub fn check_event(&mut self, c: usize, eventtime: f64) -> Check {
        let hi = self.checks[c].heater.expect("verify_heater: no heater (not connected)");
        // heater.get_temp(eventtime): the heater's MCU's clock
        let est = self.estimated_print_time_of(self.heaters[hi].out.mcu_pwm.mcu, eventtime);
        let trace = self.trace.clone();
        let log = |level: &str, msg: &str| pkg_h::log_to(trace.as_deref(), level, msg);
        self.checks[c].check_event(&self.heaters[hi], &log, eventtime, est)
    }
}

// verify_heater.load_config_prefix (HeaterCheck.__init__)
pub fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let o = (p.registry.shape("verify_heater").load_config_prefix.unwrap())(p, config)?;
    let c = o.clone().downcast::<CheckConfig>().map_err(|_| load::not_ported("verify_heater object"))?;
    let i = {
        let b = load::build(p);
        let mut b = b.borrow_mut();
        b.x.pkg_h.checks.push(HeaterCheck::new(&c));
        b.x.pkg_h.checks.len() - 1
    };
    // HeaterCheck.handle_connect (the shape's handler looked the heater
    // up, or returned in batch mode)
    pkg_h::on_state(p, "klippy:connect", move |_, st, _| {
        if st.fileoutput {
            // Disable verify_heater if outputting to a debug file
            return Ok(());
        }
        let name = st.checks[i].heater_name.clone();
        let hi = st.heater_index(&name).ok_or_else(|| load::not_ported(format!("heater {name} without a runtime")))?;
        st.checks[i].heater = Some(hi);
        st.log("INFO", &format!("Starting heater checks for {name}"));
        let t = st.register_timer(pkg_h::Timer::Check(i), pkg_h::NOW);
        st.checks[i].check_timer = Some(t);
        Ok(())
    });
    // HeaterCheck.handle_shutdown
    pkg_h::on_state(p, "klippy:shutdown", move |_, st, _| {
        if let Some(t) = st.checks[i].check_timer {
            st.update_timer(t, NEVER);
        }
        Ok(())
    });
    Ok(o)
}
