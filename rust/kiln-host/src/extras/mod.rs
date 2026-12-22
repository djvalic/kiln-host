//! kiln-host's runtime modules and what joins them to the host: the
//! registry (one line per module, registered over the config shape of the
//! same name), the dispatch of ported commands by name, and the status
//! objects (get_status, as klippy reports them).
//!
//! Each module file has its `load_config` (or `load_config_prefix`): it
//! calls the module's config shape in kiln-config (the typed reader the
//! unused-option check and kiln-config-check use too), builds its runtime
//! state into `load::Build`, names the commands it implements and
//! registers its event handlers. The command functions are `Host` methods
//! because, as in klippy, they reach the toolhead, gcode_move and each
//! other.
//!
//! Wave 2 packages (H, O, T, M1, M2), wave 3's (E), stage 5's (J) and
//! stage 6's (W, L, M) each own an `extras/pkg_NAME.rs` (commands, status,
//! runtime state) and a block in each list here (`// ---- NAME ----` to
//! `// ---- NAME end ----`): mod lines, Modules fields, registry lines,
//! the command and status anchors. They add lines inside their own blocks
//! only. Stage 7's packages (K0, U1, U2, I, W1, W2, KM1, KM2, P, R, S, V)
//! also have the stage 7 hooks: `shutdown_first` (invoke_shutdown's
//! wrappers), `endpoint` (webhooks endpoints) and `wrapped` (runtime
//! command wrappers), one anchored arm each; their Host fields are in
//! printer.rs's "Stage 7" block already. Stage 8's (N1; H1, R1 and D1
//! from S0's anchors) the same, their Host fields after V's.

pub mod delayed_gcode;
pub mod display_status;
pub mod exclude_object;
pub mod tuning_tower;
pub mod optional;
pub mod sensors;
pub mod controller_fan;
pub mod temperature_fan;
pub mod bed_screws;
pub mod pwm_cycle_time;
pub mod axis_twist_compensation;
pub mod extruder_stepper;
pub mod endstop_phase;
pub mod buttons;
pub mod pwm_tool;
pub mod firmware_retraction;
pub mod gcode_arcs;
pub mod gcode_macro;
pub mod idle_timeout;
pub mod pause_resume;
pub mod respond;
pub mod aio_executor;
pub mod save_variables;
pub mod virtual_sdcard;

// Wave 2 (docs/bleeding-edge.md, "Stage 4 S0"): one block per package,
// each package adds lines only inside its own block.
// ---- H ----
pub mod adc_temperature;
pub mod heater_bed;
pub mod heaters;
pub mod pkg_h;
pub mod temperature_sensor;
pub mod thermistor;
pub mod verify_heater;
pub mod spi_temperature;
// ---- H end ----

// ---- O ----
pub mod fan;
pub mod fan_generic;
pub mod heater_fan;
pub mod led;
pub mod output_pin;
pub mod pkg_o;
// ---- O end ----

// ---- T ----
pub mod pkg_t;
pub mod tmc;
pub mod tmc2209;
pub mod tmc_uart;
// ---- T end ----

// ---- M1 ----
pub mod homing;
pub mod homing_override;
pub mod safe_z_home;
pub mod bltouch;
pub mod z_tilt;
pub mod eddy;
pub mod trigger_analog;
pub mod pkg_m1;
pub mod query_endstops;
// ---- M1 end ----

// ---- M2 ----
pub mod bed_mesh;
pub mod pkg_m2;
pub mod probe;
pub mod screws_tilt_adjust;
// ---- M2 end ----

// ---- E ----
pub mod adc_filament_sensor;
// stage 7 accelerometer: the lis2dw's live measurements
pub mod adxl345;
pub mod bulk_sensor;
pub mod bus;
pub mod filament_switch_sensor;
pub mod lis2dw;
pub mod pkg_e;
pub mod resonance_tester;
// ---- E end ----

// ---- J ----
pub mod pkg_j;
// ---- J end ----

// Stage 6 (docs/bleeding-edge.md, "Stage 6 R0"): W, L, M
// ---- W ----
#[cfg_attr(not(feature = "test-harness"), path = "harness_off.rs")]
pub mod edge_api;
pub mod pkg_w;
pub mod webhooks_ep;
pub mod webhooks_server;
// ---- W end ----

// ---- L ----
pub mod pkg_l;
pub mod statistics;
// ---- L end ----

// ---- M ----
pub mod pkg_m;
pub mod live_m;
pub mod motion_report;
// ---- M end ----

// Stage 7 (docs/bleeding-edge.md, "Stage 7 K0"): K0, U1, U2, I, W1, W2,
// KM1, KM2, P, R, S, V (KM1/KM2: stage 7's M1 and M2)
// ---- K0 ----
#[cfg_attr(not(feature = "test-harness"), path = "harness_off.rs")]
pub mod edge_hooks;
#[cfg_attr(not(feature = "test-harness"), path = "harness_off.rs")]
pub mod pkg_k0;
// ---- K0 end ----

// ---- U1 ----
// manual_stepper.py (K0 moved it out of printer.rs and load.rs)
pub mod manual_stepper;
pub mod pkg_u1;
// query_adc.py
pub mod query_adc;
// the oracle's test module (tools/edge-oracle/kiln/edge_u1.py)
#[cfg_attr(not(feature = "test-harness"), path = "harness_off.rs")]
pub mod edge_u1;
// ---- U1 end ----

// ---- U2 ----
// manual_probe.py (with probe.py's PROBE_CALIBRATE and manual probe points)
pub mod manual_probe;
// pid_calibrate.py
pub mod pid_calibrate;
pub mod pkg_u2;
// ---- U2 end ----

// ---- I ----
// ---- I0 ----
// ifs.py (ifs/: model, state, status, file_scan)
pub mod ifs;
// Kiln's kiln_materials.py helpers (PR #125: ifs.py imports them; the
// [kiln_materials] section is not ported)
pub mod kiln_materials;
// ---- I0 end ----
pub mod pkg_i;
// ---- I end ----

// ---- W1 ----
// Kiln's ad5x_weight.py
pub mod ad5x_weight;
pub mod pkg_w1;
// ---- W1 end ----

// ---- W2 ----
// Kiln's ad5x_zestimate.py
pub mod ad5x_zestimate;
// the nozzle-guard plugin's ad5x_nozzle_guard.py (native, D5)
pub mod ad5x_nozzle_guard;
// Kiln's ad5x_envelope.py (v1.2.2: the manual-move safe area)
pub mod ad5x_envelope;
pub mod pkg_w2;
// ---- W2 end ----

// ---- KM1 ----
pub mod ad5x_log;
pub mod ad5x_mlock;
pub mod pkg_km1;
// ---- KM1 end ----

// ---- KM2 ----
pub mod ad5x_config;
pub mod ad5x_nozzle;
pub mod ad5x_sound;
pub mod pcb_fan_watch;
pub mod pkg_km2;
// ---- KM2 end ----

// ---- P ----
// ad5x_plugins.py's in-klippy half
pub mod ad5x_plugins;
// the oracle's test module (tools/edge-oracle/kiln/edge_p.py)
#[cfg_attr(not(feature = "test-harness"), path = "harness_off.rs")]
pub mod edge_p;
pub mod pkg_p;
// ---- P end ----

// ---- R ----
// Kiln's ad5x_resume.py and ad5x_soak.py
pub mod ad5x_resume;
pub mod ad5x_soak;
pub mod pkg_r;
// ---- R end ----

// ---- S ----
// Kiln's ad5x_setup.py (the setup wizard)
pub mod ad5x_setup;
pub mod pkg_s;
// ---- S end ----

// ---- V ----
#[cfg_attr(not(feature = "test-harness"), path = "harness_off.rs")]
pub mod edge_v;
pub mod pkg_v;
pub mod shaper_calibrate;
// ---- V end ----

// ---- N1 ----
// the spoolman plugin's spoolman_slots.py (native, stage 8 tier N)
pub mod pkg_n1;
pub mod spoolman_slots;
// ---- N1 end ----

// ---- H1 ----
// stage 8 H1 (docs/bleeding-edge.md, "Stage 8 S0": its anchors)
pub mod pkg_h1;
// ---- H1 end ----

// ---- R1 ----
// stage 8 R1 (docs/bleeding-edge.md, "Stage 8 S0": its anchors)
pub mod pkg_r1;
// ---- R1 end ----

// ---- D1 ----
// stage 8 D1 (docs/bleeding-edge.md, "Stage 8 S0": its anchors)
pub mod pkg_d1;
// ---- D1 end ----

// ---- HW ----
// batch hw: add-on hardware (docs/bleeding-edge.md, "Batch hw")
pub mod hw_adxl345;
pub mod hw_accel;
pub mod hw_fwidth;
pub mod tmc_sg;
pub mod tmc_vpin;
pub mod hw_filament;
pub mod hw_led;
pub mod hw_sensors;
pub mod hw_servo;
pub mod hw_tmc2208;
pub mod hw_tmc_spi;
pub mod hw_template;
pub mod pkg_hw;
// ---- HW end ----
// ---- HW2 ----
// batch hw2 (docs/bleeding-edge.md, "Batch hw2")
pub mod hw2_adc;
pub mod hw2_sx;
pub mod hw2_temp;
pub mod pkg_hw2;
pub mod hw2_tprobe;
// ---- HW2 end ----

use std::cell::RefCell;
use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Entry;
use kiln_config::modules::{lc, lcp};
use kiln_config::printer::{Object, Registry};
use kiln_motion::gcode::GCodeCommand;

use crate::gcode::{cerr, CResult};
use crate::load;
use crate::printer::Host;
use crate::pyval::{self, PyVal};
use crate::webhooks::request::WebRequest;
use crate::webhooks::WebErr;
use pkg_w::ReqState;

/// The G-code modules' runtime state while the config loads (Host takes
/// it over)
#[derive(Default)]
pub struct Modules {
    pub arcs: Option<gcode_arcs::ArcSupport>,
    pub fwr: Option<firmware_retraction::FirmwareRetraction>,
    pub excl: Option<Rc<RefCell<exclude_object::ExcludeObject>>>,
    pub tower: Option<Rc<RefCell<tuning_tower::TuningTower>>>,
    pub opt: optional::State,
    pub vsd: Option<virtual_sdcard::VirtualSD>,
    pub pstats: Option<virtual_sdcard::PrintStats>,
    pub pause: Option<pause_resume::PauseResume>,
    pub idle: Option<idle_timeout::IdleTimeout>,
    pub delayed: Vec<delayed_gcode::DelayedGcode>,
    pub responder: Option<respond::HostResponder>,
    pub display: Option<display_status::DisplayStatus>,
    pub savevars: Option<save_variables::SaveVariables>,
    pub edge_trace: bool,
    // wave 2: each package's fields only inside its block
    // ---- H ----
    pub pkg_h: pkg_h::State,
    // ---- H end ----

    // ---- O ----
    pub pkg_o: pkg_o::State,
    // ---- O end ----

    // ---- T ----
    pub pkg_t: pkg_t::State,
    // ---- T end ----

    // ---- M1 ----
    pub pkg_m1: pkg_m1::State,
    // ---- M1 end ----

    // ---- M2 ----
    pub pkg_m2: pkg_m2::State,
    // ---- M2 end ----

    // ---- E ----
    pub pkg_e: pkg_e::State,
    // ---- E end ----

    // ---- J ----
    pub pkg_j: pkg_j::State,
    // ---- J end ----

    // ---- W ----
    pub pkg_w: pkg_w::State,
    // ---- W end ----

    // ---- L ----
    pub pkg_l: pkg_l::State,
    // ---- L end ----

    // ---- M ----
    pub pkg_m: pkg_m::State,
    // ---- M end ----

    // ---- Stage 7 ----
    // ---- K0 ----
    pub pkg_k0: pkg_k0::State,
    // ---- K0 end ----

    // ---- U1 ----
    pub pkg_u1: pkg_u1::State,
    // ---- U1 end ----

    // ---- U2 ----
    pub pkg_u2: pkg_u2::State,
    // ---- U2 end ----

    // ---- I ----
    pub pkg_i: pkg_i::State,
    // ---- I end ----

    // ---- W1 ----
    pub pkg_w1: pkg_w1::State,
    // ---- W1 end ----

    // ---- W2 ----
    pub pkg_w2: pkg_w2::State,
    // ---- W2 end ----

    // ---- KM1 ----
    pub pkg_km1: pkg_km1::State,
    // ---- KM1 end ----

    // ---- KM2 ----
    pub pkg_km2: pkg_km2::State,
    // ---- KM2 end ----

    // ---- P ----
    pub pkg_p: pkg_p::State,
    // ---- P end ----

    // ---- R ----
    pub pkg_r: pkg_r::State,
    // ---- R end ----

    // ---- S ----
    pub pkg_s: pkg_s::State,
    // ---- S end ----

    // ---- V ----
    pub pkg_v: pkg_v::State,
    // ---- V end ----

    // ---- N1 ----
    pub pkg_n1: pkg_n1::State,
    // ---- N1 end ----

    // ---- H1 ----
    pub pkg_h1: pkg_h1::State,
    // ---- H1 end ----

    // ---- R1 ----
    pub pkg_r1: pkg_r1::State,
    // ---- R1 end ----

    // ---- D1 ----
    pub pkg_d1: pkg_d1::State,
    // ---- D1 end ----

    // ---- HW ----
    pub pkg_hw: pkg_hw::State,
    // ---- HW end ----

    // ---- HW2 ----
    pub pkg_hw2: pkg_hw2::State,
    // ---- HW2 end ----
}

/// kiln-config's modules with kiln-host's runtime modules over their
/// config shapes
pub fn registry() -> Registry {
    let mut r = kiln_config::modules::registry();
    // the live replay's plugins (scenario "plugins"): their modules as
    // klippy/extras ones
    for name in crate::live::replay::plugin_modules() {
        if let Some(md) = kiln_config::modules::kiln_plugins::plugin_module(&name) {
            r.register(&name, md);
        }
    }
    // motion (load.rs)
    r.override_add("mcu", load::mcu_add_printer_objects);
    r.override_module("error_mcu", lc(load::error_mcu_load_config));
    r.override_module("stepper_enable", lc(load::stepper_enable_load_config));
    r.override_module("force_move", lc(load::force_move_load_config));
    r.override_module("manual_stepper", lcp(manual_stepper::load_config_prefix));
    r.override_module("input_shaper", lc(load::input_shaper_load_config));
    r.override_module("gcode_move", lc(load::gcode_move_load_config));
    r.override_add("toolhead", load::toolhead_add_printer_objects);
    // stage 12: where klippy registers motion_queuing's flush timer (the
    // live replay's timer numbers)
    r.override_module("motion_queuing", lc(load::motion_queuing_load_config));
    r.override_module("garbage_collection", lc(load::garbage_collection_load_config));
    // the G-code modules (extras/)
    r.override_module("gcode_macro", gcode_macro::MODULE);
    r.override_module("gcode_arcs", lc(gcode_arcs::load_config));
    r.override_module("firmware_retraction", lc(firmware_retraction::load_config));
    r.override_module("exclude_object", lc(exclude_object::load_config));
    r.override_module("tuning_tower", lc(tuning_tower::load_config));
    r.override_module("sdcard_loop", lc(optional::sdcard_loop_load_config));
    r.override_module("homing_heaters", lc(optional::homing_heaters_load_config));
    r.override_module("skew_correction", lc(optional::skew_correction_load_config));
    // stage 12
    r.override_module("controller_fan", lcp(controller_fan::load_config_prefix));
    r.override_module("temperature_fan", lcp(temperature_fan::load_config_prefix));
    r.override_module("bed_screws", lc(bed_screws::load_config));
    r.override_module("bed_tilt", lc(bed_screws::bed_tilt_load_config));
    // stage 15
    r.override_module("pwm_cycle_time", lcp(pwm_cycle_time::load_config_prefix));
    r.override_module("axis_twist_compensation", lc(axis_twist_compensation::load_config));
    r.override_module("extruder_stepper", lcp(extruder_stepper::load_config_prefix));
    r.override_module("buttons", lc(buttons::buttons_load_config));
    r.override_module("gcode_button", lcp(buttons::load_config_prefix));
    r.override_module("pwm_tool", lcp(pwm_tool::load_config_prefix));
    r.override_module(
        "endstop_phase",
        kiln_config::printer::Module {
            load_config: Some(endstop_phase::load_config),
            load_config_prefix: Some(endstop_phase::load_config_prefix),
        },
    );
    r.override_module("print_stats", lc(virtual_sdcard::print_stats_load_config));
    r.override_module("virtual_sdcard", lc(virtual_sdcard::load_config));
    r.override_module("pause_resume", lc(pause_resume::load_config));
    r.override_module("idle_timeout", lc(idle_timeout::load_config));
    r.override_module("delayed_gcode", lcp(delayed_gcode::load_config_prefix));
    r.override_module("respond", lc(respond::load_config));
    r.override_module("display_status", lc(display_status::load_config));
    r.override_module("save_variables", lc(save_variables::load_config));
    // wave 2: each package's registrations only inside its block
    // ---- H ----
    r.override_module("heaters", lc(heaters::load_config));
    r.override_module("heater_bed", lc(heater_bed::load_config));
    r.override_module("temperature_sensor", lcp(temperature_sensor::load_config_prefix));
    r.override_module("verify_heater", lcp(verify_heater::load_config_prefix));
    // ---- H end ----

    // ---- O ----
    r.override_module("output_pin", lcp(output_pin::load_config_prefix));
    r.override_module("fan", lc(fan::load_config));
    r.override_module("fan_generic", lcp(fan_generic::load_config_prefix));
    r.override_module("heater_fan", lcp(heater_fan::load_config_prefix));
    r.override_module("led", lcp(led::load_config_prefix));
    // ---- O end ----

    // ---- T ----
    // the motion block's tmc2209 line (load.rs's hook) is gone: this
    // replaces the config shape, which stays callable
    r.override_module("tmc2209", lcp(tmc2209::load_config_prefix));
    // ---- T end ----

    // ---- M1 ----
    r.override_module("homing", lc(homing::load_config));
    r.override_module("homing_override", lc(homing_override::load_config));
    r.override_module("safe_z_home", lc(safe_z_home::load_config));
    r.override_module("bltouch", lc(bltouch::load_config));
    r.override_module("z_tilt", lc(z_tilt::load_config));
    r.override_module("probe_eddy_current", lcp(eddy::load_config));
    r.override_module("query_endstops", lc(query_endstops::load_config));
    // ---- M1 end ----

    // ---- M2 ----
    r.override_module("bed_mesh", lc(bed_mesh::load_config));
    r.override_module("probe", lc(probe::load_config));
    r.override_module("probe_accuracy", lc(probe::probe_accuracy_load_config));
    r.override_module("screws_tilt_adjust", lc(screws_tilt_adjust::load_config));
    // ---- M2 end ----

    // ---- E ----
    r.override_module("lis2dw", kiln_config::printer::Module { load_config: Some(lis2dw::load_config), load_config_prefix: Some(lis2dw::load_config) });
    r.override_module("lis3dh", kiln_config::printer::Module { load_config: Some(lis2dw::load_config_lis3dh), load_config_prefix: Some(lis2dw::load_config_lis3dh) });
    r.override_module("mpu9250", kiln_config::printer::Module { load_config: Some(hw_accel::load_mpu9250), load_config_prefix: Some(hw_accel::load_mpu9250) });
    r.override_module("icm20948", kiln_config::printer::Module { load_config: Some(hw_accel::load_icm20948), load_config_prefix: Some(hw_accel::load_icm20948) });
    r.override_module("bmi160", kiln_config::printer::Module { load_config: Some(hw_accel::load_bmi160), load_config_prefix: Some(hw_accel::load_bmi160) });
    r.override_module("resonance_tester", lc(resonance_tester::load_config));
    r.override_module("adc_filament_sensor", lcp(adc_filament_sensor::load_config_prefix));
    // ---- E end ----

    // ---- W ----
    // the oracle's test module (tools/edge-oracle/api/edge_api.py)
    r.register("edge_api", lc(edge_api::load_config));
    // ---- W end ----

    // ---- L ----
    r.override_module("statistics", lc(statistics::load_config));
    // ---- L end ----

    // ---- M ----
    // ---- M end ----

    // Stage 7
    // ---- K0 ----
    // the oracle's test module (tools/edge-oracle/kiln/edge_hooks.py)
    r.register("edge_hooks", lc(edge_hooks::load_config));
    // ---- K0 end ----

    // ---- U1 ----
    r.override_module("query_adc", lc(query_adc::load_config));
    // the oracle's test module (tools/edge-oracle/kiln/edge_u1.py)
    r.register("edge_u1", lc(edge_u1::load_config));
    // ---- U1 end ----

    // ---- U2 ----
    r.override_module("manual_probe", lc(manual_probe::load_config));
    r.override_module("pid_calibrate", lc(pid_calibrate::load_config));
    // ---- U2 end ----

    // ---- I ----
    // ---- I0 ----
    r.override_module("ifs", lc(ifs::load_config));
    // ---- I0 end ----
    // ---- I end ----

    // ---- W1 ----
    r.override_module("ad5x_weight", lc(ad5x_weight::load_config));
    // ---- W1 end ----

    // ---- W2 ----
    r.override_module("ad5x_zestimate", lc(ad5x_zestimate::load_config));
    r.override_plugin("ad5x_nozzle_guard", lc(ad5x_nozzle_guard::load_config));
    r.override_module("ad5x_envelope", lc(ad5x_envelope::load_config));
    // ---- W2 end ----

    // ---- KM1 ----
    r.override_module("ad5x_mlock", lc(ad5x_mlock::load_config));
    r.override_module("ad5x_log", lc(ad5x_log::load_config));
    // ---- KM1 end ----

    // ---- KM2 ----
    r.override_module("ad5x_sound", lc(ad5x_sound::load_config));
    r.override_module("ad5x_config", lc(ad5x_config::load_config));
    r.override_module("ad5x_nozzle", lc(ad5x_nozzle::load_config));
    r.override_module("pcb_fan_watch", lc(pcb_fan_watch::load_config));
    // ---- KM2 end ----

    // ---- P ----
    r.override_module("ad5x_plugins", lc(ad5x_plugins::load_config));
    // the oracle's test module (tools/edge-oracle/kiln/edge_p.py)
    r.register("edge_p", lc(edge_p::load_config));
    // ---- P end ----

    // ---- R ----
    r.override_module("ad5x_soak", lc(ad5x_soak::load_config));
    r.override_module("ad5x_resume", lc(ad5x_resume::load_config));
    // ---- R end ----

    // ---- S ----
    r.override_module("ad5x_setup", lc(ad5x_setup::load_config));
    // ---- S end ----

    // ---- V ----
    // the oracle's test accelerometer (tools/edge-oracle/kiln/edge_v.py)
    r.register("edge_v", lc(edge_v::load_config));
    // ---- V end ----

    // ---- N1 ----
    // the spoolman plugin's module (its file's sha256: kiln_plugins::NATIVE_SHA256)
    r.override_plugin("spoolman_slots", lc(spoolman_slots::load_config));
    // ---- N1 end ----

    // ---- H1 ----
    // ---- H1 end ----

    // ---- R1 ----
    // ---- R1 end ----

    // ---- D1 ----
    // ---- D1 end ----

    // ---- HW ----
    r.override_module("filament_switch_sensor", lcp(hw_filament::switch_load_config_prefix));
    r.override_module("filament_motion_sensor", lcp(hw_filament::motion_load_config_prefix));
    r.override_module("neopixel", lcp(hw_led::neopixel_load_config_prefix));
    r.override_module("dotstar", lcp(hw_led::dotstar_load_config_prefix));
    r.override_module("pca9533", lcp(hw_led::pca9533_load_config_prefix));
    r.override_module("pca9632", lcp(hw_led::pca9632_load_config_prefix));
    r.override_module("servo", lcp(hw_servo::load_config_prefix));
    r.override_module("static_pwm_clock", lcp(hw_servo::static_pwm_clock_load_config_prefix));
    r.override_module("tsl1401cl_filament_width_sensor", lc(hw_fwidth::load_config));
    r.override_module("hall_filament_width_sensor", lc(hw_fwidth::load_config));
    r.override_module("tmc2208", lcp(hw_tmc2208::load_config_prefix));
    r.override_module("tmc2130", lcp(hw_tmc_spi::load_tmc2130));
    r.override_module("tmc5160", lcp(hw_tmc_spi::load_tmc5160));
    r.override_module("tmc2240", lcp(hw_tmc_spi::load_tmc2240));
    r.override_module("adxl345", kiln_config::printer::Module { load_config: Some(hw_adxl345::load_config), load_config_prefix: Some(hw_adxl345::load_config) });
    // ---- HW end ----
    // ---- HW2 ----
    pkg_hw2::register(&mut r);
    // ---- HW2 end ----

    // the oracle's test module (tools/edge-oracle/edge_trace.py)
    r.register("edge_trace", lc(edge_trace_load_config));
    r
}

/// The build state of the G-code modules
pub fn modules(p: &kiln_config::Printer) -> Rc<RefCell<load::Build>> {
    load::build(p)
}

// tools/edge-oracle/edge_trace.py EdgeTrace.__init__: G-code responses
// into the log, "edge_ready" at klippy:ready, EDGE_STATUS
fn edge_trace_load_config(p: &mut kiln_config::Printer, _config: &ConfigWrapper) -> kiln_config::Result<Object> {
    p.lookup_object("gcode")?;
    modules(p).borrow_mut().x.edge_trace = true;
    p.register_command("EDGE_STATUS")?;
    load::ported(p, &["EDGE_STATUS"])?;
    load::on(p, "klippy:ready", |_, _| {
        kiln_serial::log::info("edge_ready");
        Ok(())
    });
    Ok(Rc::new(()))
}

/// The wave 2 packages' commands by name (`Cmd::Ported(name)`), before
/// the stage 2/3 ones: each package's match is in its own file. None: no
/// package's command.
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    // ---- stage 9: the optional modules ----
    if let Some(r) = h.optional_command(name, gcmd) {
        return Some(r);
    }
    // ---- H ----
    if let Some(r) = pkg_h::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- H end ----

    // ---- O ----
    if let Some(r) = pkg_o::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- O end ----

    // ---- T ----
    if let Some(r) = pkg_t::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- T end ----

    // ---- M1 ----
    if let Some(r) = pkg_m1::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- M1 end ----

    // ---- M2 ----
    if let Some(r) = pkg_m2::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- M2 end ----

    // ---- E ----
    if let Some(r) = pkg_e::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- E end ----

    // ---- J ----
    if let Some(r) = pkg_j::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- J end ----

    // ---- W ----
    if let Some(r) = pkg_w::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- W end ----

    // ---- L ----
    if let Some(r) = pkg_l::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- L end ----

    // ---- M ----
    if let Some(r) = pkg_m::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- M end ----

    // Stage 7
    // ---- K0 ----
    if let Some(r) = pkg_k0::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- K0 end ----

    // ---- U1 ----
    if let Some(r) = pkg_u1::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- U1 end ----

    // ---- U2 ----
    if let Some(r) = pkg_u2::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- U2 end ----

    // ---- I ----
    if let Some(r) = pkg_i::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- I end ----

    // ---- W1 ----
    if let Some(r) = pkg_w1::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- W1 end ----

    // ---- W2 ----
    if let Some(r) = pkg_w2::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- W2 end ----

    // ---- KM1 ----
    if let Some(r) = pkg_km1::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- KM1 end ----

    // ---- KM2 ----
    if let Some(r) = pkg_km2::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- KM2 end ----

    // ---- P ----
    if let Some(r) = pkg_p::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- P end ----

    // ---- R ----
    if let Some(r) = pkg_r::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- R end ----

    // ---- S ----
    if let Some(r) = pkg_s::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- S end ----

    // ---- V ----
    if let Some(r) = pkg_v::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- V end ----

    // ---- N1 ----
    if let Some(r) = pkg_n1::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- N1 end ----

    // ---- H1 ----
    if let Some(r) = pkg_h1::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- H1 end ----

    // ---- R1 ----
    if let Some(r) = pkg_r1::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- R1 end ----

    // ---- D1 ----
    if let Some(r) = pkg_d1::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- D1 end ----

    // ---- HW ----
    if let Some(r) = pkg_hw::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- HW end ----
    // ---- HW2 ----
    if let Some(r) = pkg_hw2::command(h, name, gcmd) {
        return Some(r);
    }
    // ---- HW2 end ----
    None
}

/// The wave 2 packages' status objects, after the stage 2/3 ones: each
/// package's match is in its own file. None: no package's object.
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    // stage 15: [extruder_stepper NAME]
    if let Some(v) = h.extruder_stepper_status(name) {
        return Some(Ok(v));
    }
    if let Some(v) = h.gcode_button_status(name) {
        return Some(Ok(v));
    }
    // ---- H ----
    if let Some(r) = pkg_h::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- H end ----

    // ---- O ----
    if let Some(r) = pkg_o::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- O end ----

    // ---- T ----
    if let Some(r) = pkg_t::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- T end ----

    // ---- stage 9: the optional modules ----
    if let Some(v) = h.optional_status(name) {
        return Some(Ok(v));
    }
    // ---- M1 ----
    if let Some(r) = pkg_m1::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- M1 end ----

    // ---- M2 ----
    if let Some(r) = pkg_m2::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- M2 end ----

    // ---- E ----
    if let Some(r) = pkg_e::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- E end ----

    // ---- J ----
    if let Some(r) = pkg_j::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- J end ----

    // ---- W ----
    if let Some(r) = pkg_w::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- W end ----

    // ---- L ----
    if let Some(r) = pkg_l::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- L end ----

    // ---- M ----
    if let Some(r) = pkg_m::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- M end ----

    // Stage 7
    // ---- K0 ----
    if let Some(r) = pkg_k0::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- K0 end ----

    // ---- U1 ----
    if let Some(r) = pkg_u1::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- U1 end ----

    // ---- U2 ----
    if let Some(r) = pkg_u2::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- U2 end ----

    // ---- I ----
    if let Some(r) = pkg_i::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- I end ----

    // ---- W1 ----
    if let Some(r) = pkg_w1::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- W1 end ----

    // ---- W2 ----
    if let Some(r) = pkg_w2::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- W2 end ----

    // ---- KM1 ----
    if let Some(r) = pkg_km1::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- KM1 end ----

    // ---- KM2 ----
    if let Some(r) = pkg_km2::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- KM2 end ----

    // ---- P ----
    if let Some(r) = pkg_p::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- P end ----

    // ---- R ----
    if let Some(r) = pkg_r::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- R end ----

    // ---- S ----
    if let Some(r) = pkg_s::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- S end ----

    // ---- V ----
    if let Some(r) = pkg_v::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- V end ----

    // ---- N1 ----
    if let Some(r) = pkg_n1::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- N1 end ----

    // ---- H1 ----
    if let Some(r) = pkg_h1::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- H1 end ----

    // ---- R1 ----
    if let Some(r) = pkg_r1::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- R1 end ----

    // ---- D1 ----
    if let Some(r) = pkg_d1::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- D1 end ----

    // ---- HW ----
    if let Some(r) = pkg_hw::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- HW end ----
    // ---- HW2 ----
    if let Some(r) = pkg_hw2::status(h, name, eventtime) {
        return Some(r);
    }
    // ---- HW2 end ----
    None
}

// ---- the stage 7 hooks (docs/bleeding-edge.md, "Stage 7 K0") ----

/// printer.invoke_shutdown's wrappers (ad5x_log's `_shutdown_first`):
/// called first by Host::invoke_shutdown and invoke_shutdown_details,
/// before "Transition to shutdown state" (and before live_replay's own
/// shutdown line, as an instance attribute comes before
/// ReplayPrinter.invoke_shutdown). Python runs the wrapper of the module
/// loaded last first; here the blocks' order (one wrapper today).
pub fn shutdown_first(h: &mut Host, msg: &str) {
    // ---- K0 ----
    pkg_k0::shutdown_first(h, msg);
    // ---- K0 end ----

    // ---- U1 ----
    pkg_u1::shutdown_first(h, msg);
    // ---- U1 end ----

    // ---- U2 ----
    pkg_u2::shutdown_first(h, msg);
    // ---- U2 end ----

    // ---- I ----
    pkg_i::shutdown_first(h, msg);
    // ---- I end ----

    // ---- W1 ----
    pkg_w1::shutdown_first(h, msg);
    // ---- W1 end ----

    // ---- W2 ----
    pkg_w2::shutdown_first(h, msg);
    // ---- W2 end ----

    // ---- KM1 ----
    pkg_km1::shutdown_first(h, msg);
    // ---- KM1 end ----

    // ---- KM2 ----
    pkg_km2::shutdown_first(h, msg);
    // ---- KM2 end ----

    // ---- P ----
    pkg_p::shutdown_first(h, msg);
    // ---- P end ----

    // ---- R ----
    pkg_r::shutdown_first(h, msg);
    // ---- R end ----

    // ---- S ----
    pkg_s::shutdown_first(h, msg);
    // ---- S end ----

    // ---- V ----
    pkg_v::shutdown_first(h, msg);
    // ---- V end ----

    // ---- H1 ----
    pkg_h1::shutdown_first(h, msg);
    // ---- H1 end ----

    // ---- R1 ----
    pkg_r1::shutdown_first(h, msg);
    // ---- R1 end ----

    // ---- D1 ----
    pkg_d1::shutdown_first(h, msg);
    // ---- D1 end ----
}

/// The modules' webhooks endpoints (webhooks_ep.rs's run, after the
/// stage 6 ones); None: no package's endpoint
pub fn endpoint(h: &mut Host, path: &str, req: &mut WebRequest, set: &dyn Fn(ReqState)) -> Option<Result<(), WebErr>> {
    // ---- K0 ----
    if let Some(r) = pkg_k0::endpoint(h, path, req, set) {
        return Some(r);
    }
    // ---- K0 end ----

    // ---- U1 ----
    if let Some(r) = pkg_u1::endpoint(h, path, req, set) {
        return Some(r);
    }
    // ---- U1 end ----

    // ---- U2 ----
    if let Some(r) = pkg_u2::endpoint(h, path, req, set) {
        return Some(r);
    }
    // ---- U2 end ----

    // ---- I ----
    if let Some(r) = pkg_i::endpoint(h, path, req, set) {
        return Some(r);
    }
    // ---- I end ----

    // ---- W1 ----
    if let Some(r) = pkg_w1::endpoint(h, path, req, set) {
        return Some(r);
    }
    // ---- W1 end ----

    // ---- W2 ----
    if let Some(r) = pkg_w2::endpoint(h, path, req, set) {
        return Some(r);
    }
    // ---- W2 end ----

    // ---- KM1 ----
    if let Some(r) = pkg_km1::endpoint(h, path, req, set) {
        return Some(r);
    }
    // ---- KM1 end ----

    // ---- KM2 ----
    if let Some(r) = pkg_km2::endpoint(h, path, req, set) {
        return Some(r);
    }
    // ---- KM2 end ----

    // ---- P ----
    if let Some(r) = pkg_p::endpoint(h, path, req, set) {
        return Some(r);
    }
    // ---- P end ----

    // ---- R ----
    if let Some(r) = pkg_r::endpoint(h, path, req, set) {
        return Some(r);
    }
    // ---- R end ----

    // ---- S ----
    if let Some(r) = pkg_s::endpoint(h, path, req, set) {
        return Some(r);
    }
    // ---- S end ----

    // ---- V ----
    if let Some(r) = pkg_v::endpoint(h, path, req, set) {
        return Some(r);
    }
    // ---- V end ----

    // ---- H1 ----
    if let Some(r) = pkg_h1::endpoint(h, path, req, set) {
        return Some(r);
    }
    // ---- H1 end ----

    // ---- R1 ----
    if let Some(r) = pkg_r1::endpoint(h, path, req, set) {
        return Some(r);
    }
    // ---- R1 end ----

    // ---- D1 ----
    if let Some(r) = pkg_d1::endpoint(h, path, req, set) {
        return Some(r);
    }
    // ---- D1 end ----
    None
}

/// A runtime command wrapper (`Cmd::Wrapped(by, prev)`: kiln-config's
/// GCodeCommands::wrap); None: no package's wrapper of that name
pub fn wrapped(h: &mut Host, by: &str, prev: &Entry, gcmd: &mut GCodeCommand) -> Option<CResult> {
    // ---- K0 ----
    if let Some(r) = pkg_k0::wrapped(h, by, prev, gcmd) {
        return Some(r);
    }
    // ---- K0 end ----

    // ---- U1 ----
    if let Some(r) = pkg_u1::wrapped(h, by, prev, gcmd) {
        return Some(r);
    }
    // ---- U1 end ----

    // ---- U2 ----
    if let Some(r) = pkg_u2::wrapped(h, by, prev, gcmd) {
        return Some(r);
    }
    // ---- U2 end ----

    // ---- I ----
    if let Some(r) = pkg_i::wrapped(h, by, prev, gcmd) {
        return Some(r);
    }
    // ---- I end ----

    // ---- W1 ----
    if let Some(r) = pkg_w1::wrapped(h, by, prev, gcmd) {
        return Some(r);
    }
    // ---- W1 end ----

    // ---- W2 ----
    if let Some(r) = pkg_w2::wrapped(h, by, prev, gcmd) {
        return Some(r);
    }
    // ---- W2 end ----

    // ---- KM1 ----
    if let Some(r) = pkg_km1::wrapped(h, by, prev, gcmd) {
        return Some(r);
    }
    // ---- KM1 end ----

    // ---- KM2 ----
    if let Some(r) = pkg_km2::wrapped(h, by, prev, gcmd) {
        return Some(r);
    }
    // ---- KM2 end ----

    // ---- P ----
    if let Some(r) = pkg_p::wrapped(h, by, prev, gcmd) {
        return Some(r);
    }
    // ---- P end ----

    // ---- R ----
    if let Some(r) = pkg_r::wrapped(h, by, prev, gcmd) {
        return Some(r);
    }
    // ---- R end ----

    // ---- S ----
    if let Some(r) = pkg_s::wrapped(h, by, prev, gcmd) {
        return Some(r);
    }
    // ---- S end ----

    // ---- V ----
    if let Some(r) = pkg_v::wrapped(h, by, prev, gcmd) {
        return Some(r);
    }
    // ---- V end ----

    // ---- H1 ----
    if let Some(r) = pkg_h1::wrapped(h, by, prev, gcmd) {
        return Some(r);
    }
    // ---- H1 end ----

    // ---- R1 ----
    if let Some(r) = pkg_r1::wrapped(h, by, prev, gcmd) {
        return Some(r);
    }
    // ---- R1 end ----

    // ---- D1 ----
    if let Some(r) = pkg_d1::wrapped(h, by, prev, gcmd) {
        return Some(r);
    }
    // ---- D1 end ----
    None
}

impl Host {
    /// The ported module commands by name
    pub fn module_command(&mut self, name: &str, gcmd: &mut GCodeCommand) -> CResult {
        match name {
            "G2" => self.cmd_g2_g3(gcmd, true),
            "G3" => self.cmd_g2_g3(gcmd, false),
            "G17" => self.set_arc_plane(0),
            "G18" => self.set_arc_plane(1),
            "G19" => self.set_arc_plane(2),
            "SET_RETRACTION" => self.cmd_set_retraction(gcmd),
            "GET_RETRACTION" => self.cmd_get_retraction(),
            "G10" => self.cmd_g10(),
            "G11" => self.cmd_g11(),
            "EXCLUDE_OBJECT_START" => self.cmd_exclude_object_start(gcmd),
            "EXCLUDE_OBJECT_END" => self.cmd_exclude_object_end(gcmd),
            "EXCLUDE_OBJECT" => self.cmd_exclude_object(gcmd),
            "EXCLUDE_OBJECT_DEFINE" => self.cmd_exclude_object_define(gcmd),
            "TUNING_TOWER" => self.cmd_tuning_tower(gcmd),
            "SET_PRINT_STATS_INFO" => self.cmd_set_print_stats_info(gcmd),
            "M20" => self.cmd_m20(),
            "M21" => {
                self.respond_raw("SD card ok");
                Ok(())
            }
            "M23" => self.cmd_m23(gcmd),
            "M24" => self.sd_do_resume(),
            "M25" => {
                self.sd_do_pause();
                Ok(())
            }
            "M26" => self.cmd_m26(gcmd),
            "M27" => {
                self.cmd_m27();
                Ok(())
            }
            "M28" | "M29" | "M30" => Err(cerr("SD write not supported")),
            "SDCARD_RESET_FILE" => self.cmd_sdcard_reset_file(),
            "SDCARD_PRINT_FILE" => self.cmd_sdcard_print_file(gcmd),
            "PAUSE" => self.cmd_pause(),
            "RESUME" => self.cmd_resume(gcmd),
            "CLEAR_PAUSE" => {
                self.cmd_clear_pause();
                Ok(())
            }
            "CANCEL_PRINT" => self.cmd_cancel_print(),
            "SET_IDLE_TIMEOUT" => self.cmd_set_idle_timeout(gcmd),
            "UPDATE_DELAYED_GCODE" => self.cmd_update_delayed_gcode(gcmd),
            "M118" => self.cmd_m118(gcmd),
            "RESPOND" => self.cmd_respond(gcmd),
            "M73" => self.cmd_m73(gcmd),
            "M117" => {
                self.cmd_m117(gcmd);
                Ok(())
            }
            "SET_DISPLAY_TEXT" => self.cmd_set_display_text(gcmd),
            "SAVE_VARIABLE" => self.cmd_save_variable(gcmd),
            "EDGE_STATUS" => self.cmd_edge_status(gcmd),
            _ => self.motion_command(name, gcmd),
        }
    }

    // ---- status objects ----

    /// printer.lookup_object(name).get_status(eventtime) of a ported object
    pub fn get_status(&mut self, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
        Some(Ok(match name {
            "gcode" => {
                let cmds: Vec<(PyVal, PyVal)> = self
                    .printer
                    .gcode
                    .handlers(self.gcode.is_printer_ready)
                    .keys()
                    .map(|c| {
                        let mut d = Vec::new();
                        if let Some(h) = self.printer.gcode.help.get(c) {
                            d.push((PyVal::str("help"), PyVal::str(h)));
                        }
                        (PyVal::str(c), PyVal::Dict(d))
                    })
                    .collect();
                PyVal::dict(vec![("commands", PyVal::Dict(cmds))])
            }
            "gcode_move" => self.gcode_move_status(),
            "print_stats" if self.pstats.is_some() => self.print_stats_status(eventtime),
            "virtual_sdcard" if self.vsd.is_some() => self.vsd.as_ref().unwrap().get_status(),
            "pause_resume" if self.pause.is_some() => PyVal::dict(vec![("is_paused", PyVal::Bool(self.pause.as_ref().unwrap().is_paused))]),
            "idle_timeout" if self.idle.is_some() => self.idle_timeout_status(eventtime),
            "display_status" if self.display.is_some() => self.display_status_status(eventtime),
            "save_variables" if self.savevars.is_some() => {
                PyVal::dict(vec![("variables", PyVal::Dict(self.savevars.as_ref().unwrap().all.iter().map(|(k, v)| (PyVal::str(k), v.clone())).collect()))])
            }
            "exclude_object" if self.excl.is_some() => self.excl.as_ref().unwrap().borrow().get_status(),
            "firmware_retraction" if self.fwr.is_some() => self.fwr.as_ref().unwrap().get_status(),
            _ => return status(self, name, eventtime),
        }))
    }

    /// gcode_move.get_status()
    pub fn gcode_move_status(&mut self) -> PyVal {
        let gm = &self.mh.gm;
        let pos = gm.get_gcode_position();
        PyVal::dict(vec![
            ("speed_factor", PyVal::Float(gm.get_gcode_speed_override())),
            ("speed", PyVal::Float(gm.get_gcode_speed())),
            ("extrude_factor", PyVal::Float(gm.extrude_factor)),
            ("absolute_coordinates", PyVal::Bool(gm.absolute_coord)),
            ("absolute_extrude", PyVal::Bool(gm.allow_absolute_extrude)),
            ("homing_origin", PyVal::floats(&gm.homing_position)),
            ("position", PyVal::floats(&gm.last_position)),
            ("gcode_position", PyVal::floats(&pos)),
            ("axis_map", PyVal::Dict(gm.axis_map.iter().map(|(k, v)| (PyVal::str(k), PyVal::Int(*v as i128))).collect())),
        ])
    }

    /// EDGE_STATUS OBJECTS=... (tools/edge-oracle/edge_trace.py)
    fn cmd_edge_status(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let eventtime = self.monotonic();
        let names = gcmd.get("OBJECTS", None)?.unwrap();
        for name in names.split(',') {
            let name = kiln_motion::py::strip(name);
            match self.get_status(name, eventtime) {
                Some(Ok(st)) => {
                    let j = pyval::json_dumps_sorted(&st).map_err(crate::gcode::internal)?;
                    kiln_serial::log::info(&format!("edge_status {name} {j}"));
                }
                Some(Err(e)) => return Err(cerr(e)),
                None => {
                    if self.printer.has_object(name) {
                        return Err(cerr(format!("kiln-host: the status of '{name}' is not ported yet")));
                    }
                    return Err(cerr(format!("EDGE_STATUS: no status object '{name}'")));
                }
            }
        }
        Ok(())
    }
}
