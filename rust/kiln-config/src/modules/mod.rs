//! Config-read ports of klippy's modules ("config shapes"): each mirrors
//! its Python module's config reads in order (getters with the same
//! defaults and limits, pin lookups, objects it loads and adds, the
//! errors its constructor raises from config values), not its runtime
//! behaviour. Stage 4 replaces them one by one with full ports, which
//! register under the same name.

use crate::klippy_modules::KLIPPY_MODULES;
use crate::printer::{Module, Registry};

pub mod core;
pub mod display;
pub mod gcode_macro;
pub mod heaters;
pub mod heaters_fan;
pub mod heaters_tables;
// batch hw: add-on hardware modules
pub mod hw;
pub mod hw_probe;
pub mod hw_eddy;
pub mod hw_tmc_spi;
// batch hw2: adc_scaled, ads1x1x, sx1509, z_thermal_adjust,
// temperature_probe, angle
pub mod hw2;
pub mod kiln;
pub mod kiln_ifs;
pub mod kiln_plugins;
pub mod misc;
pub mod motion;
pub mod motion_stepper;
pub mod motion_tmc;
pub mod probe;
pub mod optional;

/// Every module kiln-config has, plus klippy's list of the others.
pub fn registry() -> Registry {
    let mut r = Registry::default();
    for m in KLIPPY_MODULES {
        r.python.insert(m.name.to_string(), *m);
    }
    core::register(&mut r);
    gcode_macro::register(&mut r);
    motion::register(&mut r);
    heaters::register(&mut r);
    probe::register(&mut r);
    misc::register(&mut r);
    kiln::register(&mut r);
    optional::register(&mut r);
    hw::register(&mut r);
    hw_probe::register(&mut r);
    hw_eddy::register(&mut r);
    hw_tmc_spi::register(&mut r);
    hw2::register(&mut r);
    r
}

/// Shorthand for a module with load_config only.
pub fn lc(f: crate::printer::LoadFn) -> Module {
    Module { load_config: Some(f), load_config_prefix: None }
}

/// Shorthand for a module with load_config_prefix only.
pub fn lcp(f: crate::printer::LoadFn) -> Module {
    Module { load_config: None, load_config_prefix: Some(f) }
}
