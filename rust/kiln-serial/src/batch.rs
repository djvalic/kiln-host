//! Batch mode (klippy `-o OUT -d DICT [-d NAME=DICT]...`): the start
//! arguments that switch every MCU from a serial port to a file, and where
//! each MCU's file and data dictionary come from.
//!
//! The rest of batch mode sits where klippy has it: `SerialReader::
//! connect_file` (serialhdl.py), `ClockSync::connect_file` (clocksync.py),
//! the debug-file type of the serialqueue ('f': write only, no acks, no
//! retransmit, no block limit) and the file-output branches of `Mcu`
//! (mcu.py: `_attach_file`, `_send_get_config` answering itself,
//! `estimated_print_time` 0, no timeout check).

use std::collections::BTreeMap;
use std::sync::Arc;

use serde_json::Value as Json;

use crate::clocksync::ClockSync;
use crate::mcu::{BoardConfig, Mcu, Printer};
use crate::reactor::Reactor;
use crate::serialhdl::Error;

/// The batch-mode part of klippy.py's `start_args`.
#[derive(Clone, Debug, Default)]
pub struct StartArgs {
    /// `-o`: the primary MCU's output file; MCU `name` writes to
    /// `debugoutput + "-" + name`.
    pub debugoutput: Option<String>,
    /// `-d`: "dictionary" (the primary MCU's) or "dictionary_NAME"
    pub dictionary: BTreeMap<String, String>,
}

impl StartArgs {
    /// klippy.py `arg_dictionary`: `-d FILE` or `-d NAME=FILE`.
    pub fn arg_dictionary(&mut self, value: &str) {
        let (key, fname) = match value.split_once('=') {
            Some((mcu_name, fname)) => (format!("dictionary_{mcu_name}"), fname),
            None => ("dictionary".to_string(), value),
        };
        self.dictionary.insert(key, fname.to_string());
    }

    /// mcu.py `is_fileoutput`
    pub fn is_fileoutput(&self) -> bool {
        self.debugoutput.is_some()
    }

    /// mcu.py `_attach_file`: (output file, dictionary file) of MCU `name`
    /// ("mcu" is the primary).
    pub fn files(&self, name: &str) -> (Option<String>, Option<String>) {
        if name == "mcu" {
            (self.debugoutput.clone(), self.dictionary.get("dictionary").cloned())
        } else {
            (
                self.debugoutput.as_ref().map(|o| format!("{o}-{name}")),
                self.dictionary.get(&format!("dictionary_{name}")).cloned(),
            )
        }
    }
}

/// The boards of a resolved-config dump (`tools/edge-oracle.sh -C`, its
/// "mcu" object: per MCU klippy's config commands after `_finalize_config`,
/// with allocate_oids first and finalize_config last, restart and init
/// commands, oid count and CRC), in klippy's MCU order ("mcu" first).
pub fn boards_from_config_dump(dump: &Json) -> Result<Vec<BoardConfig>, String> {
    let mcus = dump.get("mcu").and_then(Json::as_object).ok_or("config dump: no \"mcu\" object")?;
    let strings = |m: &Json, k: &str| -> Result<Vec<String>, String> {
        m.get(k)
            .and_then(Json::as_array)
            .ok_or(format!("config dump: no {k}"))?
            .iter()
            .map(|s| s.as_str().map(str::to_string).ok_or(format!("config dump: {k}: not a string")))
            .collect()
    };
    let mut boards = Vec::new();
    for (name, m) in mcus {
        let mut config = strings(m, "config_cmds")?;
        // _finalize_config added these two; Mcu::finalize_config does again
        if !config.first().is_some_and(|c| c.starts_with("allocate_oids "))
            || !config.last().is_some_and(|c| c.starts_with("finalize_config "))
        {
            return Err(format!("config dump: MCU '{name}': config_cmds not as _finalize_config leaves them"));
        }
        config.remove(0);
        config.pop();
        boards.push(BoardConfig {
            name: name.clone(),
            serial: String::new(),
            baud: 0,
            oid_count: m.get("oid_count").and_then(Json::as_u64).unwrap_or(0) as u32,
            config_cmds: config,
            restart_cmds: strings(m, "restart_cmds")?,
            init_cmds: strings(m, "init_cmds")?,
            expect_crc: m.get("config_crc").and_then(Json::as_u64).map(|c| c as u32),
            responses: Vec::new(),
        });
    }
    if let Some(i) = boards.iter().position(|b| b.name == "mcu") {
        let b = boards.remove(i);
        boards.insert(0, b);
    } else {
        return Err("config dump: no MCU 'mcu' (the primary)".into());
    }
    Ok(boards)
}

/// A host in batch mode: the MCUs attached to their files, identified and
/// configured as klippy does at startup (klippy:mcu_identify for each MCU,
/// then klippy:connect for each), ready for more commands.
pub struct BatchHost {
    pub printer: Arc<Printer>,
    pub mcus: Vec<Arc<Mcu>>,
}

impl BatchHost {
    /// Boards in klippy's order; the first is the primary clock.
    pub fn start(start_args: StartArgs, boards: Vec<BoardConfig>) -> Result<BatchHost, Error> {
        if !start_args.is_fileoutput() {
            return Err(Error("batch mode needs debugoutput (-o)".into()));
        }
        let printer = Printer::new(Reactor::new());
        *printer.start_args.lock().unwrap() = start_args;
        let main_sync = ClockSync::new();
        let mcus: Vec<Arc<Mcu>> = boards
            .into_iter()
            .enumerate()
            .map(|(i, b)| {
                let cs = if i == 0 { main_sync.clone() } else { ClockSync::new_secondary(main_sync.clone()) };
                Mcu::new(&printer, b, cs)
            })
            .collect();
        let host = BatchHost { printer, mcus };
        for m in &host.mcus {
            m.identify()?;
        }
        for m in &host.mcus {
            m.connect()?;
            if let Some(want) = m.cfg.expect_crc {
                let crc = *m.config_crc.lock().unwrap();
                if crc != want {
                    return Err(Error(format!("MCU '{}': config crc {crc}, klippy's {want}", m.name)));
                }
            }
        }
        Ok(host)
    }

    pub fn mcu(&self, name: &str) -> Option<&Arc<Mcu>> {
        self.mcus.iter().find(|m| m.name == name)
    }

    /// klippy:disconnect: every queued message written, files closed.
    pub fn finish(self) {
        for m in &self.mcus {
            m.serial.disconnect();
        }
    }
}
