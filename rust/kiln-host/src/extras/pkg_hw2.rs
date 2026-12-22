//! Batch hw2 (docs/bleeding-edge.md, "Batch hw2"): adc_scaled, ads1x1x,
//! sx1509, z_thermal_adjust, temperature_probe, angle. Their G-code
//! commands, status objects and runtime state; the modules are
//! extras/hw2_*.rs.

use std::rc::Rc;

use kiln_config::printer::Registry;
use kiln_motion::gcode::GCodeCommand;

use crate::gcode::CResult;
use crate::mcu_pins::McuAdc;
use crate::printer::Host;
use crate::pyval::PyVal;

/// The package's runtime state (Host.pkg_hw2; Modules.pkg_hw2 while the
/// config loads)
#[derive(Default)]
pub struct State {
    /// adc_scaled's query_adc names ("CHIP:vref", "CHIP:vssa",
    /// "CHIP:PIN") and the MCU_adc behind each (its raw value)
    pub raw_adcs: Vec<(String, Rc<McuAdc>)>,
    /// ads1x1x chips in creation order (hw2_adc.rs)
    pub ads: Vec<Rc<super::hw2_adc::AdsRt>>,
    /// z_thermal_adjust's state (hw2_temp.rs)
    pub zta: Option<Rc<std::cell::RefCell<super::hw2_temp::Smooth>>>,
    /// temperature_probe's (mux name, section name) in load order
    pub probes: Vec<(String, String)>,
    /// each temperature_probe's Smooth (its calibration state), as probes
    pub tps: Vec<Rc<std::cell::RefCell<super::hw2_temp::Smooth>>>,
    /// the temperature_probe whose EddyDriftCompensation the eddy probe
    /// has (register_drift_compensation)
    pub drift: Option<usize>,
    /// the temperature_probe whose TEMPERATURE_PROBE_NEXT / _COMPLETE and
    /// ABORT are registered
    pub aux: Option<usize>,
    pub abort: Option<usize>,
}

/// The package's modules over their config shapes
pub fn register(r: &mut Registry) {
    use kiln_config::modules::lcp;
    r.override_module("adc_scaled", lcp(super::hw2_adc::adc_scaled_load));
    r.override_module("ads1x1x", lcp(super::hw2_adc::ads1x1x_load));
    r.override_module("sx1509", lcp(super::hw2_sx::sx1509_load));
    r.override_module("z_thermal_adjust", kiln_config::modules::lc(super::hw2_temp::z_thermal_adjust_load));
    r.override_module("temperature_probe", lcp(super::hw2_temp::temperature_probe_load));
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    match name {
        "SET_Z_THERMAL_ADJUST" => Some(h.cmd_set_z_thermal_adjust(gcmd)),
        "TEMPERATURE_PROBE_CALIBRATE" => Some(h.cmd_temperature_probe_calibrate(gcmd)),
        "TEMPERATURE_PROBE_ENABLE" => Some(h.cmd_temperature_probe_enable(gcmd)),
        _ => super::hw2_tprobe::command(h, name, gcmd),
    }
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    let _ = (h, name, eventtime);
    None
}

/// QUERY_ADC's value of an adc_scaled name (its MCU_adc's raw
/// _last_state); None: not one of them
pub fn query_adc(h: &Host, name: &str) -> Option<(f64, f64)> {
    h.pkg_hw2.raw_adcs.iter().find(|(n, _)| n == name).map(|(_, a)| a.last_state.get())
}
