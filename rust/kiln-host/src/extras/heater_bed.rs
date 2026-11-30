//! heater_bed.py: PrinterHeaterBed (M140, M190; get_status and stats are
//! the heater's). The heater is made by the config shape's setup_heater
//! with gcode_id "B" (kiln-host's hooks in heaters.rs).

use kiln_config::configfile::ConfigWrapper;
use kiln_config::printer::{Object, Printer};
use kiln_config::Result;

use crate::load;

// heater_bed.PrinterHeaterBed.__init__
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let o = (p.registry.shape("heater_bed").load_config.unwrap())(p, config)?;
    load::ported(p, &["M140", "M190"])?;
    Ok(o)
}
