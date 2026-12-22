//! Batch hw: tmc.py's TMCStallguardDump, the tmc/stallguard_dump API
//! stream of every TMC driver (BatchBulkHelper with its start, stop and
//! dump callbacks, bulk_sensor.rs). While a client is subscribed a reactor
//! timer reads DRV_STATUS, SG_RESULT or SG4_RESULT as the driver allows
//! (every 1 ms on SPI with a status byte, every 5 ms otherwise) and the
//! batch timer sends the samples.

use std::rc::Rc;

use kiln_reactor::{NEVER, NOW};
use kiln_motion::CommandError;

use super::bulk_sensor::{Batch, BatchBulk, Owner};
use super::live_m;
use crate::printer::Host;
use crate::pyval::PyVal;

/// TMCStallguardDump's state
pub struct SgDump {
    pub sg2_supp: bool,
    /// "SG_RESULT", "SG4_RESULT" or None
    pub sg4_reg_name: Option<&'static str>,
    pub optimized_spi: bool,
    /// (print_time, sg_result, cs_actual)
    pub samples: Vec<(f64, i64, i64)>,
    pub query_timer: Option<kiln_reactor::Timer<Host>>,
    pub error: Option<CommandError>,
    pub bulk: BatchBulk,
}

impl SgDump {
    // TMCStallguardDump.__init__ (the driver's tables; None: no DRV_STATUS,
    // no endpoint)
    #[optimize(size)]
    pub fn new(t: &super::tmc::Tmc) -> Option<SgDump> {
        let drv = t.fields.all_fields.iter().find(|(r, _)| *r == "DRV_STATUS")?.1;
        if drv.is_empty() {
            return None;
        }
        let sg2_supp = drv.iter().any(|(f, _)| *f == "sg_result");
        let has = |n: &str| t.mcu_tmc.name_to_reg.iter().any(|(r, a)| *r == n && *a != 0);
        let sg4_reg_name = if has("SG_RESULT") {
            Some("SG_RESULT")
        } else if has("SG4_RESULT") {
            Some("SG4_RESULT")
        } else {
            None
        };
        let hdr = ["time", "sg_result", "cs_actual"].iter().map(|s| PyVal::str(s)).collect();
        Some(SgDump {
            sg2_supp,
            sg4_reg_name,
            optimized_spi: false,
            samples: Vec::new(),
            query_timer: None,
            error: None,
            // BatchBulkHelper(printer, ...): BATCH_INTERVAL
            bulk: BatchBulk::new(0.500, PyVal::dict(vec![("header", PyVal::Tuple(hdr))])),
        })
    }
}

impl Host {
    #[optimize(size)]
    fn sg(&mut self, i: usize) -> &mut SgDump {
        self.pkg_t.tmc.drivers[i].sg.as_mut().expect("stallguard dump")
    }

    // TMCStallguardDump._start
    #[optimize(size)]
    pub fn sg_start(&mut self, i: usize) -> Result<(), CommandError> {
        self.sg(i).error = None;
        self.tmc_get_register_raw(i, "DRV_STATUS")?;
        // status.get("spi_status"): the SPI reply's status byte, nonzero
        let spi_status = self.pkg_t.tmc.drivers[i].spi.map(|(ci, _)| self.pkg_t.tmc.spi_chains[ci].last_status).unwrap_or(0);
        if spi_status != 0 {
            self.sg(i).optimized_spi = true;
        }
        let t = self.reactor.register_timer(&format!("_query_tmc [{}]", self.pkg_t.tmc.drivers[i].stepper_name), Rc::new(move |h: &mut Host, et| h.sg_query_tmc(i, et)), NOW);
        self.sg(i).query_timer = Some(t);
        Ok(())
    }

    // TMCStallguardDump._stop
    #[optimize(size)]
    pub fn sg_stop(&mut self, i: usize) -> Result<(), CommandError> {
        if let Some(t) = self.sg(i).query_timer.take() {
            self.reactor.unregister_timer(&t);
        }
        self.sg(i).samples.clear();
        Ok(())
    }

    // TMCStallguardDump._query_tmc
    #[optimize(size)]
    fn sg_query_tmc(&mut self, i: usize, eventtime: f64) -> f64 {
        let mut sg_result = -1;
        let mut cs_actual = -1;
        let mut recv_time = eventtime;
        let (optimized_spi, sg4) = (self.sg(i).optimized_spi, self.sg(i).sg4_reg_name);
        let r: Result<(), CommandError> = (|| {
            if optimized_spi || sg4 == Some("SG4_RESULT") {
                // TMC2130/TMC5160/TMC2240
                let (reg_val, rt) = self.tmc_get_register_raw(i, "DRV_STATUS")?;
                let f = &self.pkg_t.tmc.drivers[i].fields;
                cs_actual = f.get_field("cs_actual", Some(reg_val), Some("DRV_STATUS"));
                sg_result = f.get_field("sg_result", Some(reg_val), Some("DRV_STATUS"));
                let is_stealth = f.get_field("stealth", Some(reg_val), Some("DRV_STATUS"));
                recv_time = rt;
                if is_stealth != 0 && sg4 == Some("SG4_RESULT") {
                    let (data, rt) = self.tmc_get_register_raw(i, "SG4_RESULT")?;
                    sg_result = data as i64;
                    recv_time = rt;
                }
            } else if sg4 == Some("SG_RESULT") {
                // TMC2209
                let (data, rt) = self.tmc_get_register_raw(i, "SG_RESULT")?;
                sg_result = data as i64;
                recv_time = rt;
            }
            Ok(())
        })();
        if let Err(e) = r {
            if crate::gcode::is_internal(&e) {
                super::lis2dw::unhandled(&e);
            }
            self.sg(i).error = Some(e);
            return NEVER;
        }
        let mcu = match self.pkg_t.tmc.drivers[i].spi {
            Some((ci, _)) => self.pkg_t.tmc.spi_chains[ci].mcu,
            None => self.pkg_t.tmc.uarts[self.pkg_t.tmc.drivers[i].mcu_tmc.uart].mcu,
        };
        let print_time = live_m::mcu_of(self, mcu).estimated_print_time(recv_time);
        self.sg(i).samples.push((print_time, sg_result, cs_actual));
        if optimized_spi {
            return eventtime + 0.001;
        }
        // UART queried as fast as possible
        eventtime + 0.005
    }

    // TMCStallguardDump._dump: {"data": samples} (a non-empty dict: sent
    // every batch)
    #[optimize(size)]
    pub fn sg_dump(&mut self, i: usize) -> Result<Option<Rc<Batch>>, CommandError> {
        if let Some(e) = self.sg(i).error.clone() {
            return Err(e);
        }
        let samples = std::mem::take(&mut self.sg(i).samples);
        let data = samples.iter().map(|&(t, s, c)| PyVal::Tuple(vec![PyVal::Float(t), PyVal::Int(s as i128), PyVal::Int(c as i128)])).collect();
        Ok(Some(Rc::new(Batch { data: Vec::new(), errors: 0, overflows: 0, raw: Some(PyVal::dict(vec![("data", PyVal::List(data))])) })))
    }

    /// The tmc/stallguard_dump endpoint (the driver whose stepper name the
    /// "name" mux value is)
    #[optimize(size)]
    pub fn sg_dump_endpoint(&mut self, req: &mut crate::webhooks::request::WebRequest) -> std::result::Result<(), crate::webhooks::WebErr> {
        let name = req.get("name", None, None)?;
        let i = self
            .pkg_t
            .tmc
            .drivers
            .iter()
            .position(|t| t.sg.is_some() && matches!(&name, PyVal::Str(s) if *s == t.stepper_name))
            .ok_or_else(|| crate::webhooks::WebErr::Command("kiln-host: no TMC driver for this name".into()))?;
        self.bulk_add_api_client(Owner::TmcSg(i), req)
    }
}
