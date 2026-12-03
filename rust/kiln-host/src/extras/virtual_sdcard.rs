//! extras/virtual_sdcard.py and extras/print_stats.py: printing a file
//! from the "SD card" directory through the reactor as klippy does (the
//! work timer, a G-code mutex per line, the file read through the aio
//! executor), the M2x commands, SDCARD_PRINT_FILE / SDCARD_RESET_FILE and
//! the print statistics.
//!
//! The file object klippy reads is a TextIOWrapper over a BufferedReader
//! over the executor's wrapper of the raw file: every raw call (readable,
//! tell, seekable, seek, readinto, flush, close) is one executor call, i.e.
//! one reactor pause. [`SdFile`] counts them as CPython makes them
//! (checked against CPython 3.14's io module): open 10, seek 3, close 3,
//! read(8192) one readinto of 8192 bytes per chunk until 8192 characters
//! or end of file.
//!
//! On a shutdown (klippy:analyze_shutdown) the work loop stops and a
//! callback logs the file around the current line, as klippy.
//!
//! Stubbed for stage 5: `on_error_gcode` is a template; only plain text
//! is run (Kiln's is TURN_OFF_HEATERS, a heaters command with nothing to
//! do in these runs).

use std::path::PathBuf;

use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_serial::log;

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::misc;
use kiln_config::printer::{Object, Printer};

use crate::load;
use crate::gcode::{cerr, is_internal, CResult};
use crate::printer::Host;
use crate::pyval::PyVal;
use kiln_reactor::{NEVER, NOW};

const VALID_GCODE_EXTS: [&str; 3] = ["gcode", "g", "gco"];

/// The print file as klippy's io stack sees it
pub struct SdFile {
    /// current_file.name
    pub name: String,
    data: Vec<u8>,
    raw_pos: usize,
    /// decoded characters not yet returned
    decoded: Vec<char>,
    /// undecoded bytes (an incomplete UTF-8 sequence)
    carry: Vec<u8>,
}

/// `class PrintStats`
pub struct PrintStats {
    pub filename: String,
    pub error_message: String,
    pub state: &'static str,
    pub prev_pause_duration: f64,
    pub last_epos: f64,
    pub filament_used: f64,
    pub total_duration: f64,
    pub print_start_time: Option<f64>,
    pub last_pause_time: Option<f64>,
    pub init_duration: f64,
    pub info_total_layer: Option<i128>,
    pub info_current_layer: Option<i128>,
}

impl PrintStats {
    pub fn new() -> PrintStats {
        PrintStats {
            filename: String::new(),
            error_message: String::new(),
            state: "standby",
            prev_pause_duration: 0.,
            last_epos: 0.,
            filament_used: 0.,
            total_duration: 0.,
            print_start_time: None,
            last_pause_time: None,
            init_duration: 0.,
            info_total_layer: None,
            info_current_layer: None,
        }
    }

    /// reset()
    pub fn reset(&mut self) {
        *self = PrintStats::new();
    }
}

/// `class VirtualSD`
pub struct VirtualSD {
    pub sdcard_dirname: String,
    /// where kiln-host reads it (`--root`)
    pub dir: PathBuf,
    pub current_file: Option<SdFile>,
    pub file_position: i128,
    pub file_size: i128,
    pub must_pause_work: bool,
    pub cmd_from_sd: bool,
    pub next_file_position: i128,
    pub work_timer: Option<kiln_reactor::Timer<Host>>,
    pub on_error_gcode: String,
}

// virtual_sdcard.VirtualSD.__init__ (the shape loads print_stats)
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = misc::virtual_sdcard_config(p, config)?;
    load::ported(
        p,
        &["M20", "M21", "M23", "M24", "M25", "M26", "M27", "M28", "M29", "M30", "SDCARD_RESET_FILE", "SDCARD_PRINT_FILE"],
    )?;
    super::modules(p).borrow_mut().x.vsd = Some(VirtualSD {
        sdcard_dirname: c.sdcard_dirname.clone(),
        dir: PathBuf::from(&c.sdcard_dirname),
        current_file: None,
        file_position: 0,
        file_size: 0,
        must_pause_work: false,
        cmd_from_sd: false,
        next_file_position: 0,
        work_timer: None,
        on_error_gcode: c.on_error_gcode.script.clone(),
    });
    load::on(p, "klippy:analyze_shutdown", |h, _| {
        h.sd_handle_analyze_shutdown();
        Ok(())
    });
    Ok(Rc::new(c))
}

// print_stats.PrintStats.__init__
pub fn print_stats_load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("print_stats").load_config.unwrap())(p, config)?;
    load::ported(p, &["SET_PRINT_STATS_INFO"])?;
    super::modules(p).borrow_mut().x.pstats = Some(PrintStats::new());
    Ok(o)
}

impl VirtualSD {
    pub fn is_active(&self) -> bool {
        self.work_timer.is_some()
    }

    pub fn progress(&self) -> f64 {
        if self.file_size != 0 { self.file_position as f64 / self.file_size as f64 } else { 0. }
    }

    pub fn get_status(&self) -> PyVal {
        PyVal::dict(vec![
            ("file_path", match &self.current_file {
                Some(f) => PyVal::str(&f.name),
                None => PyVal::None,
            }),
            ("progress", PyVal::Float(self.progress())),
            ("is_active", PyVal::Bool(self.is_active())),
            ("file_position", PyVal::Int(self.file_position)),
            ("file_size", PyVal::Int(self.file_size)),
        ])
    }

    /// get_file_list(check_subdirs): (name, size) sorted case-insensitively
    fn get_file_list(&self, check_subdirs: bool) -> Result<Vec<(String, u64)>, String> {
        if check_subdirs {
            let mut flist = Vec::new();
            let mut stack = vec![self.dir.clone()];
            while let Some(d) = stack.pop() {
                let Ok(rd) = std::fs::read_dir(&d) else { continue };
                for e in rd.flatten() {
                    let p = e.path();
                    let meta = std::fs::metadata(&p);
                    let Ok(meta) = meta else { continue };
                    if meta.is_dir() {
                        stack.push(p);
                        continue;
                    }
                    let name = e.file_name().to_string_lossy().into_owned();
                    let ext = match name.rfind('.') {
                        Some(i) => &name[i + 1..],
                        None => &name[..],
                    };
                    if !VALID_GCODE_EXTS.contains(&ext) {
                        continue;
                    }
                    let rel = p.strip_prefix(&self.dir).unwrap().to_string_lossy().into_owned();
                    flist.push((rel, meta.len()));
                }
            }
            flist.sort_by_key(|f| f.0.to_lowercase());
            Ok(flist)
        } else {
            let rd = std::fs::read_dir(&self.dir).map_err(|e| e.to_string())?;
            let mut names: Vec<String> = rd.flatten().map(|e| e.file_name().to_string_lossy().into_owned()).collect();
            names.sort_by_key(|n| n.to_lowercase());
            Ok(names
                .into_iter()
                .filter(|n| !n.starts_with('.'))
                .filter_map(|n| {
                    let m = std::fs::metadata(self.dir.join(&n)).ok()?;
                    m.is_file().then(|| (n, m.len()))
                })
                .collect())
        }
    }
}

impl Host {
    pub(crate) fn vsd(&mut self) -> &mut VirtualSD {
        self.vsd.as_mut().unwrap()
    }

    /// One aio_executor call by the current greenlet: the call is made
    /// (by the caller, in this thread), its result comes back through the
    /// async queue (async_complete; the batch clock delivers it after
    /// COMPLETION_ITERS dispatch iterations) and the caller waits for it
    /// (completion.wait())
    pub fn executor_wait(&mut self) {
        let c = self.reactor.completion::<()>();
        if crate::live::replay::active() {
            // the live replay: the completion io_cost later
            crate::live::replay::aio_submit(&c);
        } else {
            self.reactor.async_complete(&c, ());
        }
        if let Err(e) = c.wait(self, NEVER) {
            panic!("kiln-host: an aio_executor wait while pauses are disabled ({e})");
        }
    }

    fn executor_calls(&mut self, n: usize) {
        for _ in 0..n {
            self.executor_wait();
        }
    }

    /// TextIOWrapper.read(8192)
    fn sd_read(&mut self) -> Result<String, String> {
        self.sd_read_n(8192)
    }

    /// TextIOWrapper.read(size): one readinto of 8192 bytes per chunk
    /// until size characters or end of file
    fn sd_read_n(&mut self, size: usize) -> Result<String, String> {
        const SIZE: usize = 8192;
        let mut result: Vec<char> = Vec::new();
        {
            let Some(f) = self.vsd().current_file.as_mut() else {
                return Err("ValueError".into());
            };
            let n = size.min(f.decoded.len());
            result.extend(f.decoded.drain(..n));
        }
        let mut eof = false;
        while result.len() < size && !eof {
            // _read_chunk: buffer.read1(8192) -> one raw readinto (made
            // when submitted, the result after the wait)
            let chunk = {
                let Some(f) = self.vsd().current_file.as_mut() else {
                    return Err("ValueError".into());
                };
                let n = SIZE.min(f.data.len() - f.raw_pos);
                let chunk = f.data[f.raw_pos..f.raw_pos + n].to_vec();
                f.raw_pos += n;
                chunk
            };
            self.executor_wait();
            let Some(f) = self.vsd().current_file.as_mut() else {
                // closed meanwhile (ValueError)
                return Err("ValueError".into());
            };
            eof = chunk.is_empty();
            let mut bytes = std::mem::take(&mut f.carry);
            bytes.extend(chunk);
            let (text, rest) = match std::str::from_utf8(&bytes) {
                Ok(s) => (s.to_string(), Vec::new()),
                Err(e) => {
                    let good = e.valid_up_to();
                    if e.error_len().is_some() || eof {
                        return Err("UnicodeDecodeError".into());
                    }
                    (std::str::from_utf8(&bytes[..good]).unwrap().to_string(), bytes[good..].to_vec())
                }
            };
            if eof && !rest.is_empty() {
                return Err("UnicodeDecodeError".into());
            }
            f.carry = rest;
            f.decoded.extend(text.chars());
            let want = size - result.len();
            let n = want.min(f.decoded.len());
            result.extend(f.decoded.drain(..n));
        }
        Ok(result.into_iter().collect())
    }

    /// TextIOWrapper.seek(pos): flush, seekable, seek
    fn sd_seek(&mut self, pos: i128) {
        self.executor_calls(3);
        if let Some(f) = self.vsd().current_file.as_mut() {
            f.raw_pos = (pos.max(0) as usize).min(f.data.len());
            f.decoded.clear();
            f.carry.clear();
        }
    }

    /// current_file.close(): flush, flush, close
    fn sd_close(&mut self) {
        self.executor_calls(3)
    }

    // ---- print_stats.py ----

    fn epos(&self) -> f64 {
        self.mh.gm.last_position[3]
    }

    /// _update_filament_usage(eventtime)
    pub fn ps_update_filament_usage(&mut self) {
        let cur_epos = self.epos();
        let ef = self.mh.gm.extrude_factor;
        let ps = self.pstats.as_mut().unwrap();
        ps.filament_used += (cur_epos - ps.last_epos) / ef;
        ps.last_epos = cur_epos;
    }

    /// set_current_file(filename)
    fn ps_set_current_file(&mut self, filename: &str) {
        let ps = self.pstats.as_mut().unwrap();
        ps.reset();
        ps.filename = filename.to_string();
    }

    /// note_start()
    fn ps_note_start(&mut self) {
        let curtime = self.monotonic();
        let epos = self.epos();
        let ps = self.pstats.as_mut().unwrap();
        if ps.print_start_time.is_none() {
            ps.print_start_time = Some(curtime);
        } else if let Some(lp) = ps.last_pause_time {
            // Update pause time duration
            ps.prev_pause_duration += curtime - lp;
            ps.last_pause_time = None;
        }
        // Reset last e-position
        ps.last_epos = epos;
        ps.state = "printing";
        ps.error_message.clear();
    }

    /// note_pause()
    fn ps_note_pause(&mut self) {
        if self.pstats.as_ref().unwrap().last_pause_time.is_none() {
            let curtime = self.monotonic();
            self.pstats.as_mut().unwrap().last_pause_time = Some(curtime);
            // update filament usage
            self.ps_update_filament_usage();
        }
        let ps = self.pstats.as_mut().unwrap();
        if ps.state != "error" {
            ps.state = "paused";
        }
    }

    /// _note_finish(state, error_message)
    fn ps_note_finish(&mut self, state: &'static str, error_message: &str) {
        let eventtime = self.monotonic();
        let ps = self.pstats.as_mut().unwrap();
        let Some(start) = ps.print_start_time else { return };
        ps.state = state;
        ps.error_message = error_message.to_string();
        ps.total_duration = eventtime - start;
        if ps.filament_used < 0.0000001 {
            // No positive extusion detected during print
            ps.init_duration = ps.total_duration - ps.prev_pause_duration;
        }
        ps.print_start_time = None;
    }

    /// cmd_SET_PRINT_STATS_INFO
    pub fn cmd_set_print_stats_info(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let ps = self.pstats.as_ref().unwrap();
        let min0 = Check { minval: Some(Num::I(0)), ..Check::NONE };
        let total_layer = gcmd.get_int("TOTAL_LAYER", Some(ps.info_total_layer), min0)?;
        let current_layer = gcmd.get_int("CURRENT_LAYER", Some(ps.info_current_layer), min0)?;
        let ps = self.pstats.as_mut().unwrap();
        if total_layer == Some(0) {
            ps.info_total_layer = None;
            ps.info_current_layer = None;
        } else if total_layer != ps.info_total_layer {
            ps.info_total_layer = total_layer;
            ps.info_current_layer = Some(0);
        }
        if let Some(tl) = ps.info_total_layer
            && let Some(cl) = current_layer
            && Some(cl) != ps.info_current_layer
        {
            ps.info_current_layer = Some(cl.min(tl));
        }
        Ok(())
    }

    /// print_stats.get_status(eventtime)['state'] (None without print_stats)
    pub fn print_stats_state(&mut self, eventtime: f64) -> Option<String> {
        self.pstats.as_ref()?;
        match self.print_stats_status(eventtime) {
            PyVal::Dict(d) => d.into_iter().find(|(k, _)| matches!(k, PyVal::Str(s) if s == "state")).and_then(|(_, v)| match v {
                PyVal::Str(s) => Some(s),
                _ => None,
            }),
            _ => None,
        }
    }

    /// print_stats.get_status(eventtime)
    pub fn print_stats_status(&mut self, eventtime: f64) -> PyVal {
        let ps = self.pstats.as_ref().unwrap();
        let mut time_paused = ps.prev_pause_duration;
        if let Some(start) = ps.print_start_time {
            if let Some(lp) = ps.last_pause_time {
                // Calculate the total time spent paused during the print
                time_paused += eventtime - lp;
            } else {
                // Accumulate filament if not paused
                self.ps_update_filament_usage();
            }
            let ps = self.pstats.as_mut().unwrap();
            ps.total_duration = eventtime - start;
            if ps.filament_used < 0.0000001 {
                // Track duration prior to extrusion
                ps.init_duration = ps.total_duration - time_paused;
            }
        }
        let ps = self.pstats.as_ref().unwrap();
        let print_duration = ps.total_duration - ps.init_duration - time_paused;
        let opt = |v: Option<i128>| v.map(PyVal::Int).unwrap_or(PyVal::None);
        PyVal::dict(vec![
            ("filename", PyVal::str(&ps.filename)),
            ("total_duration", PyVal::Float(ps.total_duration)),
            ("print_duration", PyVal::Float(print_duration)),
            ("filament_used", PyVal::Float(ps.filament_used)),
            ("state", PyVal::str(ps.state)),
            ("message", PyVal::str(&ps.error_message)),
            ("info", PyVal::dict(vec![
                ("total_layer", opt(ps.info_total_layer)),
                ("current_layer", opt(ps.info_current_layer)),
            ])),
        ])
    }

    // ---- virtual_sdcard.py ----

    /// _handle_analyze_shutdown(msg, details): stop the work loop and log
    /// the file around the current line from a reactor callback
    fn sd_handle_analyze_shutdown(&mut self) {
        if self.vsd.as_ref().is_none_or(|v| v.work_timer.is_none()) {
            return;
        }
        let file_position = self.vsd().file_position;
        self.vsd().must_pause_work = true;
        self.reactor.register_callback("log_debug_data", move |h: &mut Host, _| h.sd_log_debug_data(file_position), NOW);
    }

    /// _handle_analyze_shutdown's log_debug_data(eventtime)
    fn sd_log_debug_data(&mut self, file_position: i128) {
        // klippy keeps the file object: closed, its seek raises. The
        // work loop may be waiting for a read of the same file (CPython
        // 3.14's BufferedReader doesn't refuse the second greenlet): the
        // two share its position, as here.
        let closed = || log::exception("virtual_sdcard shutdown read", "ValueError", "I/O operation on closed file.");
        if self.vsd().current_file.is_none() {
            closed();
            return;
        }
        let readpos = (file_position - 1024).max(0);
        let readcount = (file_position - readpos) as usize;
        self.sd_seek(readpos);
        if self.vsd().current_file.is_none() {
            closed();
            return;
        }
        let data: Vec<char> = match self.sd_read_n(readcount + 128) {
            Ok(d) => d.chars().collect(),
            Err(_) => {
                // (a UnicodeDecodeError: logged without its text, as the
                // work loop's "virtual_sdcard read")
                log::error("virtual_sdcard shutdown read");
                return;
            }
        };
        let k = readcount.min(data.len());
        let before: String = data[..k].iter().collect();
        let after: String = data[k..].iter().collect();
        log::info(&format!(
            "Virtual sdcard ({readpos}): {}\nUpcoming ({file_position}): {}",
            kiln_py::repr_str(&before),
            kiln_py::repr_str(&after)
        ));
    }

    fn set_work_timer(&mut self, t: Option<kiln_reactor::Timer<Host>>) {
        self.vsd().work_timer = t;
    }

    /// do_pause()
    pub fn sd_do_pause(&mut self) {
        if self.vsd().work_timer.is_some() {
            self.vsd().must_pause_work = true;
            while self.vsd().work_timer.is_some() && !self.vsd().cmd_from_sd {
                let t = self.monotonic() + 0.001;
                self.pause(t);
            }
        }
    }

    /// do_resume()
    pub fn sd_do_resume(&mut self) -> CResult {
        if self.vsd().work_timer.is_some() {
            return Err(cerr("SD busy"));
        }
        self.vsd().must_pause_work = false;
        let t = self.reactor.register_timer("work_handler", Rc::new(|h: &mut Host, eventtime| h.sd_work_handler(eventtime)), NOW);
        self.set_work_timer(Some(t));
        Ok(())
    }

    /// do_cancel()
    pub fn sd_do_cancel(&mut self) {
        if self.vsd().current_file.is_some() {
            self.sd_do_pause();
            self.sd_close();
            self.vsd().current_file = None;
            self.ps_note_finish("cancelled", "");
        }
        self.vsd().file_position = 0;
        self.vsd().file_size = 0;
    }

    /// _reset_file()
    pub(crate) fn sd_reset_file(&mut self) {
        if self.vsd().current_file.is_some() {
            self.sd_do_pause();
            self.sd_close();
            self.vsd().current_file = None;
        }
        self.vsd().file_position = 0;
        self.vsd().file_size = 0;
        self.pstats.as_mut().unwrap().reset();
        // exclude_object (Kiln's ad5x_config forgets its marks there too:
        // its shape has no runtime port, nothing to do in these runs)
        if let Err(e) = self.send_event("virtual_sdcard:reset_file", &[]) {
            log::error(&format!("virtual_sdcard:reset_file: {}", e.msg));
        }
    }

    /// cmd_SDCARD_RESET_FILE
    pub fn cmd_sdcard_reset_file(&mut self) -> CResult {
        if self.vsd().cmd_from_sd {
            return Err(cerr("SDCARD_RESET_FILE cannot be run from the sdcard"));
        }
        self.sd_reset_file();
        Ok(())
    }

    /// cmd_SDCARD_PRINT_FILE
    pub fn cmd_sdcard_print_file(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        if self.vsd().work_timer.is_some() {
            return Err(cerr("SD busy"));
        }
        self.sd_reset_file();
        let mut filename = gcmd.get("FILENAME", None)?.unwrap();
        if filename.is_empty() {
            return Err(crate::gcode::internal("IndexError: string index out of range"));
        }
        if filename.starts_with('/') {
            filename.remove(0);
        }
        self.sd_load_file(&filename, true)?;
        self.sd_do_resume()
    }

    /// cmd_M20: list SD card
    pub fn cmd_m20(&mut self) -> CResult {
        let files = match self.vsd().get_file_list(false) {
            Ok(f) => f,
            Err(_) => {
                log::error("virtual_sdcard get_file_list");
                return Err(cerr("Unable to get file list"));
            }
        };
        self.respond_raw("Begin file list");
        for (fname, fsize) in files {
            self.respond_raw(&format!("{fname} {fsize}"));
        }
        self.respond_raw("End file list");
        Ok(())
    }

    /// cmd_M23: select SD file
    pub fn cmd_m23(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        if self.vsd().work_timer.is_some() {
            return Err(cerr("SD busy"));
        }
        self.sd_reset_file();
        let raw = gcmd.get_raw_command_parameters();
        let mut filename = kiln_motion::py::strip(&raw).to_string();
        if filename.starts_with('/') {
            filename.remove(0);
        }
        self.sd_load_file(&filename, false)?;
        Ok(())
    }

    /// _load_file(gcmd, filename, check_subdirs)
    pub(crate) fn sd_load_file(&mut self, filename: &str, check_subdirs: bool) -> Result<(), kiln_motion::CommandError> {
        let unable = || {
            log::error("virtual_sdcard file open");
            cerr("Unable to open file")
        };
        let files = self.vsd().get_file_list(check_subdirs).map_err(|_| unable())?;
        let mut fname = filename.to_string();
        if !files.iter().any(|(n, _)| *n == fname) {
            // files_by_lower: the last of equal lower-case names wins
            let lower = fname.to_lowercase();
            match files.iter().rev().find(|(n, _)| n.to_lowercase() == lower) {
                Some((n, _)) => fname = n.clone(),
                None => return Err(unable()),
            }
        }
        let logical = format!("{}/{}", self.vsd().sdcard_dirname.trim_end_matches('/'), fname);
        let path = self.vsd().dir.join(&fname);
        // executor.submit(io.open), BufferedReader (readable, tell), seek
        // end (seekable, seek), tell, seek 0 (seekable, seek), TextIOWrapper
        // (readable, seekable)
        let data = std::fs::read(&path);
        self.executor_calls(10);
        let data = data.map_err(|_| unable())?;
        let fsize = data.len() as i128;
        self.respond_raw(&format!("File opened:{filename} Size:{fsize}"));
        self.respond_raw("File selected");
        let v = self.vsd();
        v.current_file = Some(SdFile { name: logical, data, raw_pos: 0, decoded: Vec::new(), carry: Vec::new() });
        v.file_position = 0;
        v.file_size = fsize;
        self.ps_set_current_file(filename);
        Ok(())
    }

    /// cmd_M26: set SD position
    pub fn cmd_m26(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        if self.vsd().work_timer.is_some() {
            return Err(cerr("SD busy"));
        }
        let pos = gcmd.get_int("S", None, Check { minval: Some(Num::I(0)), ..Check::NONE })?.unwrap();
        self.vsd().file_position = pos;
        Ok(())
    }

    /// cmd_M27: report SD print status
    pub fn cmd_m27(&mut self) {
        if self.vsd().current_file.is_none() {
            self.respond_raw("Not SD printing.");
            return;
        }
        let (p, s) = (self.vsd().file_position, self.vsd().file_size);
        self.respond_raw(&format!("SD printing byte {p}/{s}"));
    }

    /// work_handler(eventtime): the print, in the work timer's callback
    pub fn sd_work_handler(&mut self, _eventtime: f64) -> f64 {
        self.sd_work();
        NEVER
    }

    fn sd_work(&mut self) {
        let pos = self.vsd().file_position;
        log::info(&format!("Starting SD card print (position {pos})"));
        let timer = self.vsd().work_timer.clone().expect("work_timer");
        self.reactor.unregister_timer(&timer);
        if self.vsd().current_file.is_none() {
            // current_file.seek raises (AttributeError: no file: M24
            // after M26 without a file, as ad5x_resume's script does)
            log::error("virtual_sdcard seek");
            self.set_work_timer(None);
            return;
        }
        self.sd_seek(pos);
        self.ps_note_start();
        let mut partial_input = String::new();
        let mut lines: Vec<String> = Vec::new();
        let mut error_message: Option<String> = None;
        while !self.vsd().must_pause_work {
            if lines.is_empty() {
                // Read more data
                let data = match self.sd_read() {
                    Ok(d) => d,
                    Err(_) => {
                        log::error("virtual_sdcard read");
                        break;
                    }
                };
                if data.is_empty() {
                    // End of file
                    self.sd_close();
                    self.vsd().current_file = None;
                    log::info("Finished SD card print");
                    self.respond_raw("Done printing file");
                    break;
                }
                lines = data.split('\n').map(str::to_string).collect();
                lines[0] = std::mem::take(&mut partial_input) + &lines[0];
                partial_input = lines.pop().unwrap();
                lines.reverse();
                self.pause(NOW);
                continue;
            }
            // Pause if any other request is pending in the gcode class
            if self.gcode_mutex.test() {
                let t = self.monotonic() + 0.050;
                self.pause(t);
                continue;
            }
            // Dispatch command
            self.vsd().cmd_from_sd = true;
            let line = lines.pop().unwrap();
            let next_file_position = self.vsd().file_position + line.len() as i128 + 1;
            self.vsd().next_file_position = next_file_position;
            let r = self.run_script(&line);
            if let Err(e) = r {
                if is_internal(&e) {
                    log::error("virtual_sdcard dispatch");
                    break;
                }
                error_message = Some(e.0.clone());
                let oeg = self.vsd().on_error_gcode.clone();
                let script = super::pkg_j::render(self, "virtual_sdcard:on_error_gcode", &oeg, super::pkg_j::Ctx::Plain);
                match script {
                    Ok(s) => {
                        if let Err(e) = self.run_script(&s) {
                            super::pkg_j::log_exception("virtual_sdcard on_error", &e.0);
                        }
                    }
                    Err(e) => super::pkg_j::log_exception("virtual_sdcard on_error", &e.0),
                }
                break;
            }
            self.vsd().cmd_from_sd = false;
            let nfp = self.vsd().next_file_position;
            self.vsd().file_position = nfp;
            // Do we need to skip around?
            if nfp != next_file_position {
                self.sd_seek(nfp);
                lines.clear();
                partial_input.clear();
            }
        }
        let pos = self.vsd().file_position;
        log::info(&format!("Exiting SD card print (position {pos})"));
        self.set_work_timer(None);
        self.vsd().cmd_from_sd = false;
        if let Some(m) = error_message {
            self.ps_note_finish("error", &m);
        } else if self.vsd().current_file.is_some() {
            self.ps_note_pause();
        } else {
            self.ps_note_finish("complete", "");
        }
    }
}
