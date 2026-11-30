//! Wave 3 package E: the eboard's accelerometer and the toolhead filament
//! sensor (docs/bleeding-edge.md, "Stage 4 E"): its G-code commands,
//! status objects and runtime state. The modules are extras/bus.rs
//! (MCU_SPI), extras/lis2dw.rs, extras/resonance_tester.rs,
//! extras/adc_filament_sensor.rs and extras/filament_switch_sensor.rs
//! (RunoutHelper); the lis2dw's live measurements (stage 7 accelerometer)
//! add extras/adxl345.rs (AccelQueryHelper) and extras/bulk_sensor.rs.

use kiln_motion::gcode::GCodeCommand;

use super::adc_filament_sensor::AdcFilamentSensor;
use super::lis2dw::Lis2dw;
use super::resonance_tester::ResonanceTester;
use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;

/// The package's runtime state (Host.pkg_e; Modules.pkg_e while the
/// config loads)
#[derive(Default)]
pub struct State {
    /// lis2dw chips in creation order
    pub accels: Vec<Lis2dw>,
    pub resonance: Option<ResonanceTester>,
    /// adc_filament_sensor objects in creation order
    pub filament_sensors: Vec<AdcFilamentSensor>,
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    Some(match name {
        "ACCELEROMETER_MEASURE" | "ACCELEROMETER_QUERY" | "ACCELEROMETER_DEBUG_READ" | "ACCELEROMETER_DEBUG_WRITE" => {
            h.accel_command(name, gcmd)
        }
        "MEASURE_AXES_NOISE" => h.cmd_measure_axes_noise(gcmd),
        "QUERY_FILAMENT_SENSOR" | "SET_FILAMENT_SENSOR" => filament_sensor_command(h, name, gcmd),
        _ => return None,
    })
}

// RunoutHelper.cmd_QUERY_FILAMENT_SENSOR / cmd_SET_FILAMENT_SENSOR
fn filament_sensor_command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> CResult {
    let i = sensor_index(h)?;
    if name == "SET_FILAMENT_SENSOR" {
        return h.pkg_e.filament_sensors[i].runout_helper.cmd_set_filament_sensor(gcmd);
    }
    let msg = h.pkg_e.filament_sensors[i].runout_helper.query_msg();
    h.respond_info(&msg, true);
    Ok(())
}

/// The sensor a SENSOR= mux command matched
fn sensor_index(h: &Host) -> Result<usize, kiln_motion::CommandError> {
    let v = h.mux_value.as_deref().unwrap_or("");
    h.pkg_e
        .filament_sensors
        .iter()
        .position(|s| s.runout_helper.name == v)
        .ok_or_else(|| crate::gcode::cerr(format!("kiln-host: no filament sensor for SENSOR={v}")))
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    let _ = eventtime;
    // adc_filament_sensor NAME and its "filament_switch_sensor NAME"
    // alias: the RunoutHelper's get_status
    let s = h.pkg_e.filament_sensors.iter().find(|s| s.full_name == name || s.alias == name)?;
    Some(Ok(s.runout_helper.get_status()))
}

