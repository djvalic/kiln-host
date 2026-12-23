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
//! The file stays open and is read 8192 bytes at a time at its raw
//! position, as klippy's FileIO: never held whole in memory. In a live run
//! the open and each readinto are made in the module's executor thread
//! (aio_executor.rs), so a slow disk doesn't hold the reactor; batch mode
//! and the live replay make them in the reactor thread before the pause.
//! A live run's load_file also lists the directory and matches the name
//! in that thread, in the open's call, and makes IFS's file scan there
//! (ifs/file_scan.rs, `prefetch`); M20 lists in the reactor, as klippy.
//!
//! On a shutdown (klippy:analyze_shutdown) the work loop stops and a
//! callback logs the file around the current line, as klippy.
//!
//! Stubbed for stage 5: `on_error_gcode` is a template; only plain text
//! is run (Kiln's is TURN_OFF_HEATERS, a heaters command with nothing to
//! do in these runs).

use std::os::unix::fs::FileExt;
use std::path::PathBuf;
use std::sync::Arc;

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

/// BufferedReader's buffer size (io.DEFAULT_BUFFER_SIZE): each readinto
const CHUNK: usize = 8192;

/// The print file as klippy's io stack sees it
pub struct SdFile {
    /// current_file.name
    pub name: String,
    /// the open file (FileIO), shared with a read under way
    file: Arc<std::fs::File>,
    /// FileIO's position
    raw_pos: u64,
    /// seeks so far (a live read doesn't move a position seeked meanwhile)
    seeks: u32,
    /// the readinto buffer, reused
    buf: Vec<u8>,
    /// decoded characters not yet returned
    decoded: Vec<char>,
    /// undecoded bytes (an incomplete UTF-8 sequence)
    carry: Vec<u8>,
    /// IncrementalNewlineDecoder.pendingcr
    pending_cr: bool,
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
    /// aio.allocate_executor("virtual_sdcard")
    pub executor: super::aio_executor::Executor,
}

/// FileIO.readinto(8192) at `pos` (one read; fewer bytes near the end,
/// none at or past it), into `buf` (reused)
fn read_chunk(file: &std::fs::File, pos: u64, mut buf: Vec<u8>) -> std::io::Result<Vec<u8>> {
    #[cfg(test)]
    {
        // a slow disk in the tests
        let us = tests::READ_DELAY_US.load(std::sync::atomic::Ordering::Relaxed);
        if us > 0 {
            std::thread::sleep(std::time::Duration::from_micros(us as u64));
        }
    }
    buf.resize(CHUNK, 0);
    loop {
        match file.read_at(&mut buf, pos) {
            Ok(n) => {
                buf.truncate(n);
                return Ok(buf);
            }
            // (CPython retries an EINTR)
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => {}
            Err(e) => return Err(e),
        }
    }
}

/// load_file's name: as given, else the last of the case-insensitively
/// equal names (files_by_lower)
fn match_name(files: &[(String, u64)], fname: &str) -> Option<String> {
    if files.iter().any(|(n, _)| n == fname) {
        return Some(fname.to_string());
    }
    let lower = fname.to_lowercase();
    files.iter().rev().find(|(n, _)| n.to_lowercase() == lower).map(|(n, _)| n.clone())
}

/// io.open(fname, 'rb', buffering=0) and the size its seek to the end
/// gives
fn open_file(path: &std::path::Path) -> std::io::Result<(std::fs::File, u64)> {
    let f = std::fs::File::open(path)?;
    let size = f.metadata()?.len();
    Ok((f, size))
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
        executor: super::aio_executor::Executor::new("virtual_sdcard"),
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
        file_list(&self.dir, check_subdirs)
    }
}

/// VirtualSD.get_file_list of the directory `dir` (a free function: a
/// live run's load_file lists in the executor's thread)
fn file_list(dir: &std::path::Path, check_subdirs: bool) -> Result<Vec<(String, u64)>, String> {
    if check_subdirs {
        let mut flist = Vec::new();
        let mut stack = vec![dir.to_path_buf()];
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
                let rel = p.strip_prefix(dir).unwrap().to_string_lossy().into_owned();
                flist.push((rel, meta.len()));
            }
        }
        kiln_py::sort_by_key(&mut flist, |f| f.0.to_lowercase());
        Ok(flist)
    } else {
        let rd = std::fs::read_dir(dir).map_err(|e| e.to_string())?;
        let mut names: Vec<String> = rd.flatten().map(|e| e.file_name().to_string_lossy().into_owned()).collect();
        kiln_py::sort_by_key(&mut names, |n| n.to_lowercase());
        Ok(names
            .into_iter()
            .filter(|n| !n.starts_with('.'))
            .filter_map(|n| {
                let m = std::fs::metadata(dir.join(&n)).ok()?;
                m.is_file().then(|| (n, m.len()))
            })
            .collect())
    }
}

/// What the file reads need from their host: kiln-host's Host, or a
/// test's reactor
trait SdReader: kiln_reactor::Root + Sized {
    fn sd_file(&mut self) -> Option<&mut SdFile>;
    /// the executor's queue (None: calls made here)
    fn sd_sender(&mut self) -> Option<super::aio_executor::Sender>;
    /// the calls are made in the reactor thread (batch mode, live replay)
    fn sd_inline(&self) -> bool;
    /// one executor call's pause (executor_wait)
    fn sd_wait(&mut self);
}

impl SdReader for Host {
    fn sd_file(&mut self) -> Option<&mut SdFile> {
        self.vsd.as_mut()?.current_file.as_mut()
    }

    fn sd_sender(&mut self) -> Option<super::aio_executor::Sender> {
        self.vsd().executor.sender()
    }

    fn sd_inline(&self) -> bool {
        !super::live_m::is_live(self) || crate::live::replay::active()
    }

    fn sd_wait(&mut self) {
        self.executor_wait()
    }
}

impl SdFile {
    /// TextIOWrapper.seek(pos) after its executor calls: the raw position,
    /// the decoders reset
    fn seek(&mut self, pos: i128) {
        // (past the end: the next read gives nothing)
        self.raw_pos = pos.clamp(0, u64::MAX as i128) as u64;
        self.seeks = self.seeks.wrapping_add(1);
        self.decoded.clear();
        self.carry.clear();
        self.pending_cr = false;
    }

    /// decoder.decode(input_chunk, eof) into the decoded characters
    fn decode(&mut self, chunk: &[u8], eof: bool) -> Result<(), String> {
        // the UTF-8 decoder (an incomplete sequence kept for the next
        // chunk) ...
        let joined;
        let bytes: &[u8] = if self.carry.is_empty() {
            chunk
        } else {
            joined = [std::mem::take(&mut self.carry).as_slice(), chunk].concat();
            &joined
        };
        let good = match std::str::from_utf8(bytes) {
            Ok(_) => bytes.len(),
            Err(e) => {
                if e.error_len().is_some() || eof {
                    return Err("UnicodeDecodeError".into());
                }
                e.valid_up_to()
            }
        };
        let text = std::str::from_utf8(&bytes[..good]).unwrap();
        // ... then IncrementalNewlineDecoder (newline='': no translation):
        // a '\r' at the end is held back until the next chunk or the end
        // of the file (it may be the first half of a "\r\n")
        let start = self.decoded.len();
        if self.pending_cr && (!text.is_empty() || eof) {
            self.decoded.push('\r');
            self.pending_cr = false;
        }
        self.decoded.extend(text.chars());
        if !eof && self.decoded.len() > start && self.decoded.last() == Some(&'\r') {
            self.decoded.pop();
            self.pending_cr = true;
        }
        self.carry = bytes[good..].to_vec();
        Ok(())
    }
}

/// The raw readinto of one chunk at the file's position, through the
/// executor (None: the file was closed before or meanwhile)
fn sd_read_chunk<C: SdReader>(c: &mut C) -> Option<std::io::Result<Vec<u8>>> {
    let f = c.sd_file()?;
    let (file, pos, seeks, buf) = (f.file.clone(), f.raw_pos, f.seeks, std::mem::take(&mut f.buf));
    if c.sd_inline() {
        // the call made when submitted (the position moves then), its
        // result after the wait
        let r = read_chunk(&file, pos, buf);
        if let Ok(ch) = &r {
            c.sd_file().unwrap().raw_pos = pos + ch.len() as u64;
        }
        c.sd_wait();
        return c.sd_file().is_some().then_some(r);
    }
    // in the executor's thread; the position moves when it is back,
    // unless the file was seeked meanwhile
    let tx = c.sd_sender();
    let r = super::aio_executor::submit(c, tx, move || read_chunk(&file, pos, buf));
    let f = c.sd_file()?;
    if let Ok(ch) = &r
        && f.seeks == seeks
    {
        f.raw_pos = pos + ch.len() as u64;
    }
    Some(r)
}

/// TextIOWrapper.read(size): one readinto of 8192 bytes per chunk until
/// size characters or the end of the file
fn sd_read_n<C: SdReader>(c: &mut C, size: usize) -> Result<String, String> {
    let mut result: Vec<char> = Vec::new();
    {
        let Some(f) = c.sd_file() else {
            return Err("ValueError".into());
        };
        let n = size.min(f.decoded.len());
        result.extend(f.decoded.drain(..n));
    }
    let mut eof = false;
    while result.len() < size && !eof {
        // _read_chunk: buffer.read1(8192) -> one raw readinto
        let chunk = match sd_read_chunk(c) {
            // closed (ValueError)
            None => return Err("ValueError".into()),
            // OSError
            Some(Err(e)) => return Err(e.to_string()),
            Some(Ok(ch)) => ch,
        };
        let f = c.sd_file().unwrap();
        eof = chunk.is_empty();
        let r = f.decode(&chunk, eof);
        f.buf = chunk;
        r?;
        let want = size - result.len();
        let n = want.min(f.decoded.len());
        result.extend(f.decoded.drain(..n));
    }
    Ok(result.into_iter().collect())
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
        sd_read_n(self, CHUNK)
    }

    /// TextIOWrapper.seek(pos): flush, seekable, seek
    fn sd_seek(&mut self, pos: i128) {
        self.executor_calls(3);
        if let Some(f) = self.vsd().current_file.as_mut() {
            f.seek(pos);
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
        let data: Vec<char> = match sd_read_n(self, readcount + 128) {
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
        // A live run: get_file_list, the name's match, the open and IFS's
        // scan of the file (its print start's read) in one executor call,
        // the pause klippy makes for the open. Batch mode and the live
        // replay: the list here (no pause when no name matches), the open
        // as before
        let dir = self.vsd().dir.clone();
        let dirname = self.vsd().sdcard_dirname.trim_end_matches('/').to_string();
        let thread = self.io_in_thread();
        let scan = thread && self.pkg_i.ifs.is_some();
        let found = if thread {
            None
        } else {
            let files = self.vsd().get_file_list(check_subdirs).map_err(|_| unable())?;
            Some(match_name(&files, filename).ok_or_else(unable)?)
        };
        let filename2 = filename.to_string();
        let opened = self.executor_run(
            |h| h.vsd().executor.sender(),
            move || {
                let fname = match found {
                    Some(f) => f,
                    None => match file_list(&dir, check_subdirs).ok().and_then(|files| match_name(&files, &filename2)) {
                        Some(f) => f,
                        None => return None,
                    },
                };
                let path = dir.join(&fname);
                let logical = format!("{dirname}/{fname}");
                let r = open_file(&path);
                let pre = (scan && r.is_ok()).then(|| super::ifs::file_scan::prefetch(logical.clone(), &path)).flatten();
                Some((logical, r, pre))
            },
        );
        let (logical, opened, pre) = opened.ok_or_else(unable)?;
        let (file, fsize) = opened.map_err(|_| unable())?;
        if pre.is_some() {
            super::ifs::state::ifs(self).file_prefetch = pre;
        }
        self.executor_calls(9);
        let fsize = fsize as i128;
        self.respond_raw(&format!("File opened:{filename} Size:{fsize}"));
        self.respond_raw("File selected");
        let v = self.vsd();
        v.current_file = Some(SdFile {
            name: logical,
            file: Arc::new(file),
            raw_pos: 0,
            seeks: 0,
            buf: Vec::new(),
            decoded: Vec::new(),
            carry: Vec::new(),
            pending_cr: false,
        });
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

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU32, Ordering};

    pub static READ_DELAY_US: AtomicU32 = AtomicU32::new(0);
    /// READ_DELAY_US is global: the tests that set it run one at a time
    static DELAY_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

    struct Ctx {
        reactor: kiln_reactor::Reactor<Ctx>,
        executor: super::super::aio_executor::Executor,
        file: Option<SdFile>,
        inline: bool,
        /// executor calls made (the inline model: one per raw call)
        waits: u32,
        /// read(size) results: (characters, raw readintos)
        reads: Vec<(usize, u32)>,
        text: String,
        err: Option<String>,
        /// the latest a periodic timer ran after its waketime
        worst_late: f64,
        /// the reads are over (the timer stops)
        done: bool,
    }

    impl kiln_reactor::Root for Ctx {
        fn reactor(&self) -> &kiln_reactor::Reactor<Ctx> {
            &self.reactor
        }
    }

    impl SdReader for Ctx {
        fn sd_file(&mut self) -> Option<&mut SdFile> {
            self.file.as_mut()
        }
        fn sd_sender(&mut self) -> Option<super::super::aio_executor::Sender> {
            self.executor.sender()
        }
        fn sd_inline(&self) -> bool {
            self.inline
        }
        fn sd_wait(&mut self) {
            self.waits += 1;
            let c = self.reactor.completion::<()>();
            self.reactor.async_complete(&c, ());
            c.wait(self, NEVER).unwrap();
        }
    }

    fn tmpfile(name: &str, data: &[u8]) -> PathBuf {
        let d = std::env::temp_dir().join(format!("kiln-vsd-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        let p = d.join("f.gcode");
        std::fs::write(&p, data).unwrap();
        p
    }

    fn sdfile(p: &std::path::Path) -> SdFile {
        let (f, _) = open_file(p).unwrap();
        SdFile {
            name: "f.gcode".into(),
            file: Arc::new(f),
            raw_pos: 0,
            seeks: 0,
            buf: Vec::new(),
            decoded: Vec::new(),
            carry: Vec::new(),
            pending_cr: false,
        }
    }

    fn ctx(p: &std::path::Path, inline: bool) -> Ctx {
        Ctx {
            reactor: kiln_reactor::Reactor::new(kiln_reactor::Clock::Live),
            executor: super::super::aio_executor::Executor::new("vsd-test"),
            file: Some(sdfile(p)),
            inline,
            waits: 0,
            reads: Vec::new(),
            text: String::new(),
            err: None,
            worst_late: 0.,
            done: false,
        }
    }

    /// The work loop's reads: read(8192) until it gives nothing, with a
    /// timer every 2 ms beside it (how late it runs: the reactor held)
    fn read_all(c: &mut Ctx, each: impl FnMut(&mut Ctx, usize) + 'static) {
        let each = std::cell::RefCell::new(each);
        c.reactor.register_timer(
            "work",
            Rc::new(move |c: &mut Ctx, _| {
                let mut n = 0;
                loop {
                    let w0 = c.waits;
                    match sd_read_n(c, CHUNK) {
                        Ok(d) => {
                            c.reads.push((d.chars().count(), c.waits - w0));
                            if d.is_empty() {
                                break;
                            }
                            c.text.push_str(&d);
                        }
                        Err(e) => {
                            c.err = Some(e);
                            break;
                        }
                    }
                    n += 1;
                    (each.borrow_mut())(c, n);
                }
                c.done = true;
                c.reactor.end();
                NEVER
            }),
            NOW,
        );
        let t0 = c.reactor.monotonic();
        let next = Rc::new(std::cell::Cell::new(t0 + 0.002));
        c.reactor.register_timer(
            "tick",
            Rc::new(move |c: &mut Ctx, eventtime| {
                let late = eventtime - next.get();
                if late > c.worst_late {
                    c.worst_late = late;
                }
                next.set(eventtime + 0.002);
                if c.done { NEVER } else { eventtime + 0.002 }
            }),
            t0 + 0.002,
        );
        kiln_reactor::Reactor::run(c);
        c.executor.join();
    }

    // The reads CPython 3.14's TextIOWrapper(BufferedReader(raw),
    // newline='') makes of these files: (characters, raw readintos) per
    // read(8192); a '\r' at a chunk's end waits for the next chunk
    #[test]
    fn chunk_edges_as_cpython() {
        let a = |n: usize| vec![b'a'; n];
        let cases: Vec<(Vec<u8>, Vec<(usize, u32)>)> = vec![
            ([a(8191), b"\r\n".to_vec(), vec![b'b'; 100]].concat(), vec![(8192, 2), (101, 1), (0, 1)]),
            ([a(8191), b"\r".to_vec(), vec![b'b'; 100]].concat(), vec![(8192, 2), (100, 1), (0, 1)]),
            ([a(8191), b"\r".to_vec()].concat(), vec![(8192, 2), (0, 1)]),
            ([a(8190), "ü".as_bytes().to_vec(), vec![b'b'; 100]].concat(), vec![(8192, 2), (99, 1), (0, 1)]),
            ([a(8191), "€".as_bytes().to_vec(), vec![b'\n'; 3]].concat(), vec![(8192, 2), (3, 1), (0, 1)]),
            (Vec::new(), vec![(0, 1)]),
            (b"G1 X1".to_vec(), vec![(5, 2), (0, 1)]),
        ];
        for (i, (data, want)) in cases.into_iter().enumerate() {
            for inline in [true, false] {
                let p = tmpfile(&format!("edge{i}{inline}"), &data);
                let mut c = ctx(&p, inline);
                read_all(&mut c, |_, _| {});
                assert_eq!(c.err, None);
                assert_eq!(c.text.as_bytes(), &data[..], "case {i}");
                if inline {
                    assert_eq!(c.reads, want, "case {i}");
                }
                let _ = std::fs::remove_dir_all(p.parent().unwrap());
            }
        }
    }

    // A slow disk (50 ms a chunk) holds the reactor in batch mode's model
    // (the call in the reactor thread), not in a live run's (the
    // executor's thread): a 2 ms timer stays on time
    #[test]
    fn slow_reads_do_not_block_the_reactor() {
        let _g = DELAY_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let data: Vec<u8> = (0..4000).flat_map(|i| format!("G1 X{} Y{}\n", i % 200, i % 7).into_bytes()).collect();
        let p = tmpfile("slow", &data);
        READ_DELAY_US.store(50_000, Ordering::Relaxed);
        let mut live = ctx(&p, false);
        read_all(&mut live, |_, _| {});
        let mut inline = ctx(&p, true);
        read_all(&mut inline, |_, _| {});
        READ_DELAY_US.store(0, Ordering::Relaxed);
        assert_eq!(live.text.as_bytes(), &data[..]);
        assert!(live.worst_late < 0.02, "a live read held the reactor {} s", live.worst_late);
        assert!(inline.worst_late > 0.04, "the inline model: {} s", inline.worst_late);
        let _ = std::fs::remove_dir_all(p.parent().unwrap());
    }

    // The file is read where it is, not copied: shortened during the
    // print the reads end at its new end; removed, the open file is
    // still read to its end (both as klippy's FileIO)
    #[test]
    fn truncated_and_removed_files() {
        let data: Vec<u8> = (0..5000).flat_map(|i| format!("G1 X{}\n", i % 100).into_bytes()).collect();
        for inline in [true, false] {
            let p = tmpfile(&format!("trunc{inline}"), &data);
            let mut c = ctx(&p, inline);
            let p2 = p.clone();
            read_all(&mut c, move |_, n| {
                if n == 1 {
                    std::fs::OpenOptions::new().write(true).open(&p2).unwrap().set_len(10000).unwrap();
                }
            });
            assert_eq!(c.err, None);
            assert_eq!(c.text.as_bytes(), &data[..10000]);
            let _ = std::fs::remove_dir_all(p.parent().unwrap());

            let p = tmpfile(&format!("gone{inline}"), &data);
            let mut c = ctx(&p, inline);
            let p2 = p.clone();
            read_all(&mut c, move |_, n| {
                if n == 1 {
                    std::fs::remove_file(&p2).unwrap();
                }
            });
            assert_eq!(c.err, None);
            assert_eq!(c.text.as_bytes(), &data[..]);
            let _ = std::fs::remove_dir_all(p.parent().unwrap());
        }
    }

    // The file closed while a live read is under way (a cancel): the
    // read gives ValueError, as klippy's closed file
    #[test]
    fn closed_during_a_read() {
        let _g = DELAY_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let data = vec![b'x'; 30000];
        let p = tmpfile("closed", &data);
        let mut c = ctx(&p, false);
        READ_DELAY_US.store(30_000, Ordering::Relaxed);
        let t0 = c.reactor.monotonic();
        c.reactor.register_timer(
            "cancel",
            Rc::new(|c: &mut Ctx, _| {
                c.file = None;
                NEVER
            }),
            t0 + 0.045,
        );
        read_all(&mut c, |_, _| {});
        READ_DELAY_US.store(0, Ordering::Relaxed);
        assert_eq!(c.err.as_deref(), Some("ValueError"));
        assert_eq!(c.text.len(), 8192);
        let _ = std::fs::remove_dir_all(p.parent().unwrap());
    }

    // A seek while a live read is under way (the shutdown's log of the
    // file around the current line): the read's bytes come back, the
    // position stays the seek's
    #[test]
    fn seek_during_a_live_read() {
        let _g = DELAY_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        let data = [vec![b'A'; CHUNK], vec![b'B'; CHUNK]].concat();
        let p = tmpfile("seeklive", &data);
        let mut c = ctx(&p, false);
        READ_DELAY_US.store(30_000, Ordering::Relaxed);
        c.reactor.register_timer(
            "work",
            Rc::new(|c: &mut Ctx, _| {
                assert_eq!(sd_read_n(c, CHUNK).unwrap(), "A".repeat(CHUNK));
                let t = c.reactor.monotonic() + 0.01;
                c.reactor.register_timer(
                    "seek",
                    Rc::new(|c: &mut Ctx, _| {
                        c.file.as_mut().unwrap().seek(0);
                        NEVER
                    }),
                    t,
                );
                assert_eq!(sd_read_n(c, CHUNK).unwrap(), "B".repeat(CHUNK));
                assert_eq!(c.file.as_ref().unwrap().raw_pos, 0);
                assert_eq!(sd_read_n(c, 4).unwrap(), "AAAA");
                c.reactor.end();
                NEVER
            }),
            NOW,
        );
        kiln_reactor::Reactor::run(&mut c);
        c.executor.join();
        READ_DELAY_US.store(0, Ordering::Relaxed);
        let _ = std::fs::remove_dir_all(p.parent().unwrap());
    }

    // A seek after a read starts again at the new position, the held
    // '\r' and an incomplete UTF-8 sequence dropped
    #[test]
    fn seek_resets_the_decoders() {
        let data = [vec![b'a'; 8190], "ü".as_bytes().to_vec(), b"\r\nG1 X2\n".to_vec()].concat();
        let p = tmpfile("seek", &data);
        for inline in [true, false] {
            let mut c = ctx(&p, inline);
            c.reactor.register_timer(
                "work",
                Rc::new(|c: &mut Ctx, _| {
                    let d = sd_read_n(c, 10).unwrap();
                    assert_eq!(d, "aaaaaaaaaa");
                    c.file.as_mut().unwrap().seek(8191);
                    // the second half of the ü: not UTF-8
                    assert_eq!(sd_read_n(c, 5).unwrap_err(), "UnicodeDecodeError");
                    c.file.as_mut().unwrap().seek(8192);
                    assert_eq!(sd_read_n(c, 8192).unwrap(), "\r\nG1 X2\n");
                    c.file.as_mut().unwrap().seek(1_000_000);
                    assert_eq!(sd_read_n(c, 8192).unwrap(), "");
                    c.reactor.end();
                    NEVER
                }),
                NOW,
            );
            kiln_reactor::Reactor::run(&mut c);
            c.executor.join();
        }
        let _ = std::fs::remove_dir_all(p.parent().unwrap());
    }

    /// VmHWM of this process, kB
    fn vm_hwm() -> u64 {
        let s = std::fs::read_to_string("/proc/self/status").unwrap_or_default();
        s.lines().find(|l| l.starts_with("VmHWM:")).and_then(|l| l.split_whitespace().nth(1)).and_then(|v| v.parse().ok()).unwrap_or(0)
    }

    /// Drop the file's pages from the page cache (a cold read)
    fn uncache(p: &std::path::Path) {
        use std::os::fd::AsRawFd;
        let f = std::fs::File::open(p).unwrap();
        // SAFETY: an advice on our own descriptor
        unsafe { libc::posix_fadvise(f.as_raw_fd(), 0, 0, libc::POSIX_FADV_DONTNEED) };
    }

    // Bench (run by hand): KILN_SD_BENCH=FILE [KILN_SD_BENCH_COLD=1]
    // KILN_SD_BENCH_MODE=before|after, the test binary with --ignored
    // --exact extras::virtual_sdcard::tests::bench_sd_read --nocapture,
    // one process per mode. before: the whole file read in the reactor
    // thread at select (std::fs::read, kept for the print as before), the
    // reads in the reactor thread; after: the chunks read in the
    // executor's thread. Prints the longest reactor block (how late a
    // 2 ms timer ran, the select included), the time and the peak RSS.
    #[test]
    #[ignore]
    fn bench_sd_read() {
        let Ok(path) = std::env::var("KILN_SD_BENCH") else { return };
        let p = PathBuf::from(path);
        let before = std::env::var("KILN_SD_BENCH_MODE").as_deref() == Ok("before");
        let cold = std::env::var("KILN_SD_BENCH_COLD").is_ok();
        if cold {
            uncache(&p);
        }
        let hwm0 = vm_hwm();
        let t = std::time::Instant::now();
        let mut c = ctx(&p, before);
        let kept: Rc<std::cell::RefCell<Vec<u8>>> = Rc::new(std::cell::RefCell::new(Vec::new()));
        let select = Rc::new(std::cell::Cell::new(0f64));
        if before {
            let (kept, select) = (kept.clone(), select.clone());
            let p = p.clone();
            c.reactor.register_timer(
                "select",
                Rc::new(move |_: &mut Ctx, _| {
                    let s = std::time::Instant::now();
                    *kept.borrow_mut() = std::fs::read(&p).unwrap();
                    select.set(s.elapsed().as_secs_f64());
                    NEVER
                }),
                NOW,
            );
        }
        // the work loop's line split, the text then dropped
        read_all(&mut c, |c, _| {
            std::hint::black_box(c.text.split('\n').count());
            c.text.clear();
        });
        let total = t.elapsed().as_secs_f64();
        assert_eq!(c.err, None);
        println!(
            "bench_sd_read {}{}: size {} B; select in the reactor thread {:.3} ms; longest reactor block {:.3} ms; {} reads; total {:.3} s; VmHWM {} kB -> {} kB (kept {} B)",
            if before { "before" } else { "after" },
            if cold { " cold" } else { "" },
            std::fs::metadata(&p).unwrap().len(),
            select.get() * 1e3,
            c.worst_late * 1e3,
            c.reads.len(),
            total,
            hwm0,
            vm_hwm(),
            kept.borrow().len()
        );
    }

    // Bench (run by hand) of the reactor blocks the second batch moved:
    // KILN_LOAD_BENCH_DIR=DIR (a gcodes tree) KILN_LOAD_BENCH_FILE=FILE
    // [KILN_LOAD_BENCH_COLD=1], the test binary with --ignored --exact
    // extras::virtual_sdcard::tests::bench_load_io --nocapture. Before:
    // load_file's get_file_list(True), IFS's stat and 2 x 128 KiB scan at
    // the print start, ad5x_log's mode file read and write, all in the
    // reactor thread; after: what stays there (the stat and the prefetched
    // scan's key check; the write's queueing)
    #[test]
    #[ignore]
    fn bench_load_io() {
        use super::super::ifs::file_scan;
        let (Ok(dir), Ok(file)) = (std::env::var("KILN_LOAD_BENCH_DIR"), std::env::var("KILN_LOAD_BENCH_FILE")) else { return };
        let (dir, file) = (PathBuf::from(dir), PathBuf::from(file));
        let cold = std::env::var("KILN_LOAD_BENCH_COLD").is_ok();
        let mode = std::env::temp_dir().join(format!("kiln-bench-log-mode-{}", std::process::id()));
        let mut ex = super::super::aio_executor::Executor::new("bench");
        let ms = |t: std::time::Instant| t.elapsed().as_secs_f64() * 1e3;
        let mut rows: Vec<[f64; 6]> = Vec::new();
        let mut nfiles = 0;
        for i in 0..7 {
            let t = std::time::Instant::now();
            nfiles = file_list(&dir, true).unwrap().len();
            let list = ms(t);
            if cold {
                uncache(&file);
            }
            let t = std::time::Instant::now();
            let st = std::fs::metadata(&file).unwrap();
            let res = file_scan::parse_file_filaments(&file, st.len()).unwrap();
            let scan_before = ms(t);
            std::hint::black_box(&res);
            let pre = file_scan::prefetch("/sd/f".into(), &file).unwrap();
            let t = std::time::Instant::now();
            let st = std::fs::metadata(&file).unwrap();
            let key = file_scan::file_key("/sd/f".into(), &st);
            let res2 = file_scan::scan(Some(pre), &key, &file).unwrap();
            let scan_after = ms(t);
            assert_eq!(res, res2);
            let t = std::time::Instant::now();
            let tool = file_scan::parse_first_tool(&file).unwrap();
            let first = ms(t);
            std::hint::black_box(&tool);
            let text = super::super::ad5x_log::mode_text(if i % 2 == 0 { "short" } else { "extended" }, None);
            let t = std::time::Instant::now();
            super::super::ad5x_log::write_mode_file(&mode.to_string_lossy(), &text);
            let write_before = ms(t);
            let (m, tx) = (mode.to_string_lossy().into_owned(), text.clone());
            let t = std::time::Instant::now();
            ex.spawn(Box::new(move || super::super::ad5x_log::write_mode_file(&m, &tx)));
            let write_after = ms(t);
            ex.join();
            if i > 0 {
                // the first round warms the thread start and the caches
                rows.push([list, scan_before, scan_after, write_before, write_after, first]);
            }
        }
        let _ = std::fs::remove_file(&mode);
        let span = |k: usize| {
            let v: Vec<f64> = rows.iter().map(|r| r[k]).collect();
            format!("{:.3}-{:.3} ms", v.iter().cloned().fold(f64::MAX, f64::min), v.iter().cloned().fold(0., f64::max))
        };
        println!(
            "bench_load_io{}: {} files listed in {}; IFS scan in the reactor: before {}, after {}; mode file write: before {}, after {} (queued); IFS_FILE_FIRST_TOOL {}",
            if cold { " cold" } else { "" },
            nfiles,
            span(0),
            span(1),
            span(2),
            span(3),
            span(4),
            span(5)
        );
    }
}
