//! Batch hw (docs/bleeding-edge.md, "Batch hw"): the add-on hardware an
//! AD5X owner can fit without a new mainboard. Its G-code commands, status
//! objects and runtime state; the modules are extras/hw_*.rs.

use kiln_motion::gcode::GCodeCommand;

use super::hw_filament::FilamentSensor;
use super::hw_led::Chain;
use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;

/// The package's runtime state (Host.pkg_hw; Modules.pkg_hw while the
/// config loads)
#[derive(Default)]
pub struct State {
    /// filament_switch_sensor and filament_motion_sensor objects in
    /// creation order
    pub sensors: Vec<FilamentSensor>,
    /// neopixel and dotstar chains (their LEDHelpers: pkg_o's leds)
    pub chains: Vec<Chain>,
    /// output_pin.PrinterTemplateEvaluator (hw_template.rs)
    pub tpl: super::hw_template::TemplateEval,
    /// the I2C and 1-wire temperature sensors (hw_sensors.rs)
    pub bus_sensors: Vec<std::rc::Rc<super::hw_sensors::BusRt>>,
    /// tsl1401cl_filament_width_sensor or hall_filament_width_sensor
    /// (hw_fwidth.rs)
    pub width: Option<super::hw_fwidth::WidthRt>,
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    match name {
        "SET_SERVO" => Some(super::hw_servo::cmd_set_servo(h, gcmd)),
        "QUERY_FILAMENT_WIDTH" | "RESET_FILAMENT_WIDTH_SENSOR" | "DISABLE_FILAMENT_WIDTH_SENSOR" | "ENABLE_FILAMENT_WIDTH_SENSOR"
        | "QUERY_RAW_FILAMENT_WIDTH" | "ENABLE_FILAMENT_WIDTH_LOG" | "DISABLE_FILAMENT_WIDTH_LOG" => Some(h.fwidth_command(name, gcmd)),
        _ => None,
    }
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
#[optimize(size)]
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    let _ = eventtime;
    // htu21d, sht3x, aht10, lm75, bme280 objects: the sensor's get_status
    if let Some(s) = h.pkg_hw.bus_sensors.iter().find(|s| s.object.as_deref() == Some(name)) {
        return Some(Ok(s.get_status()));
    }
    // HallFilamentWidthSensor.get_status
    if name == "hall_filament_width_sensor" {
        if let Some(st) = h.hall_status() {
            return Some(Ok(st));
        }
    }
    // SwitchSensor / EncoderSensor: the RunoutHelper's get_status
    if let Some(s) = h.pkg_hw.sensors.iter().find(|s| s.full_name == name) {
        return Some(Ok(s.runout_helper.get_status()));
    }
    None
}
