//! klipper/extras/ifs.py's file and print handling: the filaments a
//! G-code file names (_parse_file_filaments, _used_tools,
//! _file_filaments: Orca's and PrusaSlicer's '; filament_type',
//! '; filament_colour', '; filament used [mm]' in the first and last
//! FILAMENT_SCAN_BYTES, and the slicer settings no_flush.rs reads), the
//! loaded-slot map (_match_slot, _map_loaded),
//! the shared-slot warning, the print watch (_watch_print,
//! _catch_print_start, _note_print_state) and zMod-compat's restore
//! (_zmod_restore), the file's first tool change (_parse_first_tool,
//! IFS_FILE_FIRST_TOOL).
//!
//! In a live run the file's scan is made ahead, in virtual_sdcard's
//! executor thread when the file is opened (`prefetch`); the print start
//! takes it if the file is unchanged, else reads in the reactor as klippy.

use std::io::{Read, Seek, SeekFrom};
use std::os::unix::fs::MetadataExt;

use super::no_flush::Slicer;
use super::model::{self, FILAMENT_SCAN_BYTES, FIRST_TOOL_SCAN_BYTES, PRINT_END_STATES};
use super::state::{color_distance, ifs};
use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;

/// (types, colours, used) per tool, and the slicer's settings
pub type Filaments = (Vec<String>, Vec<String>, Vec<String>, Slicer);

/// _file_filaments' cache key: (path, st_size, st_mtime_ns)
pub type Key = (String, u64, i128);

/// A scan made ahead in virtual_sdcard's executor thread when the file
/// was opened (live runs only): the key it was made for and its result
pub struct Prefetch {
    pub key: Key,
    pub res: std::io::Result<Filaments>,
}

#[optimize(size)]
pub(crate) fn file_key(path: String, st: &std::fs::Metadata) -> Key {
    (path, st.size(), st.mtime() as i128 * 1_000_000_000 + st.mtime_nsec() as i128)
}

/// _file_filaments' os.stat and _parse_file_filaments, made off the
/// reactor at the file's open: the print start then reads nothing if the
/// file is unchanged (None: no stat, the print start reads as before)
#[optimize(size)]
pub fn prefetch(path: String, real: &std::path::Path) -> Option<Prefetch> {
    let st = std::fs::metadata(real).ok()?;
    let res = parse_file_filaments(real, st.size());
    Some(Prefetch { key: file_key(path, &st), res })
}

/// str.splitlines(): \n, \r, \r\n, \v, \f, \x1c, \x1d, \x1e, \x85,
/// U+2028, U+2029 end a line
#[optimize(size)]
pub fn splitlines(s: &str) -> Vec<&str> {
    let mut out = Vec::new();
    let mut start = 0;
    let mut it = s.char_indices().peekable();
    while let Some((i, c)) = it.next() {
        if matches!(c, '\n' | '\r' | '\x0b' | '\x0c' | '\x1c' | '\x1d' | '\x1e' | '\u{85}' | '\u{2028}' | '\u{2029}') {
            out.push(&s[start..i]);
            let mut end = i + c.len_utf8();
            if c == '\r'
                && let Some(&(j, '\n')) = it.peek()
            {
                it.next();
                end = j + 1;
            }
            start = end;
        }
    }
    if start < s.len() {
        out.push(&s[start..]);
    }
    out
}

// IFS._parse_file_filaments: (types, colours, used, slicer) from the
// first and last FILAMENT_SCAN_BYTES of the file, the last winning
#[optimize(size)]
pub fn parse_file_filaments(path: &std::path::Path, size: u64) -> std::io::Result<Filaments> {
    let chunk = FILAMENT_SCAN_BYTES;
    let mut f = std::fs::File::open(path)?;
    let blocks: Vec<Vec<u8>> = if size <= 2 * chunk {
        // one block: no line is cut
        let mut b = Vec::new();
        f.read_to_end(&mut b)?;
        vec![b]
    } else {
        // One byte more on each side tells whether the edge line is whole
        let mut head = vec![0u8; (chunk + 1) as usize];
        let n = read_full(&mut f, &mut head)?;
        head.truncate(n);
        f.seek(SeekFrom::Start(size - chunk - 1))?;
        let mut tail = Vec::new();
        f.read_to_end(&mut tail)?;
        let head_end = head.iter().rposition(|&b| b == b'\n').map_or(0, |i| i + 1);
        let tail_block = match tail.iter().position(|&b| b == b'\n') {
            Some(nl) => tail[nl + 1..].to_vec(),
            None => Vec::new(),
        };
        vec![head[..head_end].to_vec(), tail_block]
    };
    let mut types: Option<Vec<String>> = None;
    let mut colours: Option<Vec<String>> = None;
    let mut used: Option<Vec<String>> = None;
    let mut slicer = Slicer::default();
    for (i, block) in blocks.iter().enumerate() {
        // decode('utf-8', 'replace')
        let text = String::from_utf8_lossy(block);
        for line in splitlines(&text) {
            if i == 0 && line.contains("SAVE_") && !line.starts_with(';') {
                slicer.saves.push(line.to_string());
            }
            let Some(rest) = line.strip_prefix(';') else { continue };
            let Some((key, value)) = rest.split_once('=') else { continue };
            let key = kiln_py::strip(key);
            if key == "filament_type" || key == "filament_colour" {
                let v: Vec<String> = value.split(';').map(|v| kiln_py::text::strip_chars(kiln_py::strip(v), "\"").to_string()).collect();
                if key == "filament_type" {
                    types = Some(v);
                } else {
                    colours = Some(v);
                }
            } else if key == "filament used [mm]" {
                used = Some(value.split(',').map(|v| kiln_py::strip(v).to_string()).collect());
            } else {
                // SLICER_KEYS, the last one winning
                slicer.set(key, kiln_py::strip(value));
            }
        }
    }
    Ok((types.unwrap_or_default(), colours.unwrap_or_default(), used.unwrap_or_default(), slicer))
}

/// f.read(n) of a regular file: up to n bytes
#[optimize(size)]
fn read_full(f: &mut std::fs::File, buf: &mut [u8]) -> std::io::Result<usize> {
    let mut n = 0;
    while n < buf.len() {
        let k = f.read(&mut buf[n..])?;
        if k == 0 {
            break;
        }
        n += k;
    }
    Ok(n)
}

// IFS._used_tools: the tools a file prints with: above 0 mm in its
// '; filament used [mm]' line; every tool without the line, and a tool
// it leaves out or gives no number for
#[optimize(size)]
pub fn used_tools(used: &[String], tools: std::ops::Range<usize>) -> Vec<usize> {
    let prints = |t: usize| match used.get(t) {
        None => true,
        Some(v) => kiln_py::parse_float(v).map(|x| x > 0.).unwrap_or(true),
    };
    tools.filter(|&t| used.is_empty() || prints(t)).collect()
}

// IFS._parse_first_tool's loop: the digits of the first line that is
// T<n> alone (FIRST_TOOL_RE `[Tt](\d+)$` matched at the start of the line
// with its comment cut and bytes.strip()), within FIRST_TOOL_SCAN_LINES
// non-empty lines; Python's int(): no leading zeros, any length
#[optimize(size)]
pub fn first_tool_digits(data: &[u8]) -> Option<String> {
    // bytes.strip(): ASCII whitespace, \x0b included
    let ws = |c: &u8| matches!(c, b' ' | b'\t' | b'\n' | b'\r' | 0x0b | 0x0c);
    let mut lines = 0;
    for raw in data.split(|&c| c == b'\n') {
        let code = raw.split(|&c| c == b';').next().unwrap_or(raw);
        let start = code.iter().position(|c| !ws(c)).unwrap_or(code.len());
        let end = code.iter().rposition(|c| !ws(c)).map_or(start, |i| i + 1);
        let line = &code[start..end];
        if line.is_empty() {
            continue;
        }
        lines += 1;
        if lines > model::FIRST_TOOL_SCAN_LINES {
            break;
        }
        if let [b'T' | b't', digits @ ..] = line
            && !digits.is_empty()
            && digits.iter().all(u8::is_ascii_digit)
        {
            let d = std::str::from_utf8(digits).unwrap_or_default().trim_start_matches('0');
            return Some(if d.is_empty() { "0".into() } else { d.into() });
        }
    }
    None
}

// IFS._parse_first_tool: the tool of the file's first tool change line
// within FIRST_TOOL_SCAN_LINES G-code lines and FIRST_TOOL_SCAN_BYTES from
// the top (a line cut at the byte limit dropped); None without one
#[optimize(size)]
pub fn parse_first_tool(path: &std::path::Path) -> std::io::Result<Option<String>> {
    let mut f = std::fs::File::open(path)?;
    let mut data = vec![0u8; FIRST_TOOL_SCAN_BYTES];
    let n = read_full(&mut f, &mut data)?;
    data.truncate(n);
    if n == FIRST_TOOL_SCAN_BYTES {
        // data[:data.rfind(b'\n') + 1]
        let keep = data.iter().rposition(|&c| c == b'\n').map_or(0, |i| i + 1);
        data.truncate(keep);
    }
    Ok(first_tool_digits(&data))
}

// IFS.cmd_IFS_FILE_FIRST_TOOL: the printing file's first tool change into
// printer.ifs.file_first_tool (-1 none)
#[optimize(size)]
pub fn cmd_file_first_tool(h: &mut Host, _gcmd: &mut kiln_motion::gcode::GCodeCommand) -> CResult {
    ifs(h).file_first_tool = -1;
    let Some((path, real)) = sd_file_path(h) else {
        h.respond_info("IFS: no file printing, no first tool", true);
        return Ok(());
    };
    let digits = match parse_first_tool(&real) {
        Ok(d) => d,
        Err(e) => {
            let text = kiln_serial::sys::py_oserror(&e, &path);
            kiln_serial::log::warning(&format!("ifs: cannot read {path} for its first tool: {text}"));
            let base = path.rsplit('/').next().unwrap_or(&path);
            h.respond_info(&format!("IFS: warning: cannot read {base} for its first tool: {text}"), true);
            return Ok(());
        }
    };
    let Some(digits) = digits else {
        // One colour: the file never changes tool, what is loaded prints
        h.respond_info("IFS: no tool change near the top of the file", true);
        return Ok(());
    };
    let s = ifs(h);
    let tool = digits.parse::<usize>().ok().filter(|t| s.tools().contains(t));
    let Some(tool) = tool else {
        let last = s.tools().end as i64 - 1;
        h.respond_info(&format!("IFS: the file's first tool change T{digits} is not a tool here (T0-T{last}), none loaded for it"), true);
        return Ok(());
    };
    ifs(h).file_first_tool = tool as i64;
    h.respond_info(&format!("IFS: the file's first tool is T{tool}"), true);
    Ok(())
}

/// The file printing now: (klippy's path, where kiln-host reads it)
#[optimize(size)]
fn sd_file_path(h: &Host) -> Option<(String, std::path::PathBuf)> {
    let v = h.vsd.as_ref()?;
    let f = v.current_file.as_ref()?;
    let rel = f.name.strip_prefix(v.sdcard_dirname.trim_end_matches('/')).map(|r| r.trim_start_matches('/'));
    let real = match rel {
        Some(r) => v.dir.join(r),
        None => std::path::PathBuf::from(&f.name),
    };
    Some((f.name.clone(), real))
}

/// _file_filaments' _parse_file_filaments call: the scan made at the
/// open (a live run) if it was made of this file as it is now (`key`:
/// the same path, size and mtime), else read here as klippy does
#[optimize(size)]
pub fn scan(pre: Option<Prefetch>, key: &Key, real: &std::path::Path) -> std::io::Result<Filaments> {
    match pre {
        Some(p) if p.key == *key => p.res,
        _ => parse_file_filaments(real, key.1),
    }
}

impl Host {
    // IFS._file_filaments: (types, colours, used, slicer) of the file printing
    // now, read once per print (the cache), one warning per print for an
    // unreadable file
    #[optimize(size)]
    pub fn ifs_file_filaments(&mut self) -> Filaments {
        let Some((path, real)) = sd_file_path(self) else { return Default::default() };
        let r = std::fs::metadata(&real).and_then(|st| {
            let key = file_key(path.clone(), &st);
            let s = ifs(self);
            if let Some((k, res)) = &s.file_filaments_cache
                && *k == key
            {
                return Ok((key, res.clone(), true));
            }
            let pre = s.file_prefetch.take();
            scan(pre, &key, &real).map(|res| (key, res, false))
        });
        match r {
            Ok((key, res, cached)) => {
                if !cached {
                    ifs(self).file_filaments_cache = Some((key, res.clone()));
                }
                res
            }
            Err(e) => {
                if ifs(self).file_filaments_warned.as_deref() != Some(&path) {
                    ifs(self).file_filaments_warned = Some(path.clone());
                    let text = kiln_serial::sys::py_oserror(&e, &path);
                    kiln_serial::log::warning(&format!("ifs: cannot read {path} for filament colours: {text}"));
                    let base = path.rsplit('/').next().unwrap_or(&path).to_string();
                    self.respond_info(&format!("IFS: warning: cannot read {base} for filament colours: {text}"), true);
                }
                Default::default()
            }
        }
    }

    // IFS._warn_shared_slots: two tools the file prints with on one slot
    // but with different filament named: a message, once at print start
    #[optimize(size)]
    pub fn ifs_warn_shared_slots(&mut self) {
        let (types, colours, used, _) = self.ifs_file_filaments();
        if types.is_empty() && colours.is_empty() {
            return;
        }
        let printing = used_tools(&used, ifs(self).tools());
        let filament = |t: usize| {
            let mtype = types.get(t).map(|s| kiln_py::strip(s).to_uppercase()).unwrap_or_default();
            let col = colours.get(t).map(|s| kiln_py::strip(s)).unwrap_or("");
            // parse_color(col) or col.upper()
            let c = match model::parse_color(col) {
                Some(rgb) => Ok(rgb),
                None => Err(col.to_uppercase()),
            };
            (mtype, c)
        };
        let label = |t: usize| {
            let parts: Vec<&str> =
                [types.get(t).map(String::as_str).unwrap_or(""), colours.get(t).map(String::as_str).unwrap_or("")].into_iter().filter(|x| !x.is_empty()).collect();
            if parts.is_empty() { "no filament named".to_string() } else { parts.join(" ") }
        };
        let tool_map = ifs(self).tool_map.clone();
        for slot in ifs(self).channels() {
            let tools: Vec<usize> = printing.iter().copied().filter(|&t| tool_map[t] == slot).collect();
            for (i, &a) in tools.iter().enumerate() {
                for &b in &tools[i + 1..] {
                    if filament(a) != filament(b) {
                        self.respond_info(
                            &format!("IFS: warning: T{a} ({}) and T{b} ({}) both use slot {slot}; the print uses that slot's filament for both", label(a), label(b)),
                            true,
                        );
                    }
                }
            }
        }
    }

    // IFS._match_slot: the loaded slot for one tool's filament: the same
    // material and the nearest colour, else the nearest colour of any
    #[optimize(size)]
    pub fn ifs_match_slot(&mut self, mtype: Option<&str>, color: Option<&str>, present: &[i64]) -> Option<i64> {
        let s = ifs(self);
        let rgb = color.and_then(model::parse_color);
        let distance = |chan: i64| {
            let orgb = s.materials[(chan - 1) as usize].color.as_deref().and_then(model::parse_color);
            match (rgb, orgb) {
                (Some(a), Some(b)) => color_distance(a, b),
                // unknown colour: no preference
                _ => 441.,
            }
        };
        let same: Vec<i64> =
            present.iter().copied().filter(|&c| mtype.is_some_and(|t| !t.is_empty()) && s.materials[(c - 1) as usize].mtype.as_deref() == mtype).collect();
        let pool = if same.is_empty() { present.to_vec() } else { same };
        // min(pool, key=distance): the first of the smallest
        let mut best: Option<(i64, f64)> = None;
        for c in pool {
            let d = distance(c);
            if best.is_none_or(|(_, bd)| d < bd) {
                best = Some((c, d));
            }
        }
        best.map(|(c, _)| c)
    }

    // IFS._map_loaded: loaded-slot mode: each tool the loaded slot that
    // matches its filament in the file, else the (t mod n)th loaded slot;
    // returns the loaded slots (none: the map stays)
    #[optimize(size)]
    pub fn ifs_map_loaded(&mut self) -> Vec<i64> {
        let loaded = ifs(self).present();
        if loaded.is_empty() {
            return loaded;
        }
        let (types, colours, _, _) = self.ifs_file_filaments();
        let mut new = vec![0i64; ifs(self).count as usize];
        for t in ifs(self).tools() {
            let fallback = loaded[t % loaded.len()];
            if t >= colours.len() && t >= types.len() {
                new[t] = fallback;
                continue;
            }
            let mtype = types.get(t).and_then(|x| model::parse_material(x).ok().flatten());
            let color = colours.get(t).map(String::as_str);
            new[t] = self.ifs_match_slot(mtype.as_deref(), color, &loaded).unwrap_or(fallback);
        }
        ifs(self).tool_map = new;
        loaded
    }

    // IFS._watch_print (a 1 s timer from klippy:ready)
    #[optimize(size)]
    pub fn ifs_watch_print(&mut self, eventtime: f64) -> f64 {
        if self.pstats.is_some() {
            let state = self.ifs_print_state(eventtime);
            if let Err(e) = self.ifs_note_print_state(state.as_deref()) {
                super::exit_in_callback("_watch_print", &e.0);
            }
        }
        eventtime + 1.
    }

    // IFS._catch_print_start (from get_status): the print's start before
    // the 1 s poll, so a macro reading printer.ifs in the file's first
    // line gets this print's map
    #[optimize(size)]
    pub fn ifs_catch_print_start(&mut self, eventtime: f64) -> Result<(), String> {
        let s = ifs(self);
        if !s.is_ready || s.zmod_prev.is_some() || matches!(s.print_state.as_deref(), Some("printing" | "paused")) {
            return Ok(());
        }
        if self.pstats.is_some() && self.ifs_print_state(eventtime).as_deref() == Some("printing") {
            self.ifs_note_print_state(Some("printing")).map_err(|e| e.0)?;
        }
        Ok(())
    }

    // IFS._zmod_restore: the map mode from before a zMod-compat print;
    // not saved while shut down (the next start restores it)
    #[optimize(size)]
    pub fn ifs_zmod_restore(&mut self) -> CResult {
        let s = ifs(self);
        let prev = s.zmod_prev.take().unwrap_or_default();
        s.map_mode = prev.clone();
        if prev == "fixed" {
            s.tool_map = s.channels().collect();
        }
        if self.printer.in_shutdown_state {
            return Ok(());
        }
        // Only from the print watch timer and the startup callback: under
        // the G-code mutex, as a command would (_background_save, Kiln
        // 63c57ff3)
        self.gcode_mutex_lock();
        let r = self.ifs_save_variable("ifs_zmod_prev", &PyVal::None).and_then(|()| self.ifs_save_variable("ifs_map_mode", &PyVal::Str(prev)));
        self.gcode_mutex_unlock();
        r
    }

    // IFS._note_print_state: a print's start (a new map, its first swap
    // purges) and end (the map reset), zMod-compat's mode back
    #[optimize(size)]
    pub fn ifs_note_print_state(&mut self, state: Option<&str>) -> CResult {
        let s = ifs(self);
        let prev = s.print_state.clone();
        let was_running = matches!(prev.as_deref(), Some("printing" | "paused"));
        let is_end = state.is_some_and(|st| PRINT_END_STATES.contains(&st));
        if s.zmod_prev.is_some() && ((state == Some("printing") && !was_running) || (is_end && state != prev.as_deref())) {
            self.ifs_zmod_restore()?;
        }
        // The tool map belongs to one print (as FX): reset when it ends
        let ended = was_running && is_end;
        if state == Some("printing") && !was_running {
            // A new print (not a resume): its first tool load purges
            super::run::resume_clear(self, "a new print");
            let s = ifs(self);
            s.first_swap_pending = true;
            s.refill_pending = None;
            s.refill_noticed.clear();
            s.refill_notice.clear();
            s.file_filaments_cache = None;
            s.file_filaments_warned = None;
            if s.map_mode == "loaded" {
                self.ifs_map_loaded();
            }
            self.ifs_warn_shared_slots();
            self.ifs_warn_no_flush();
        }
        let s = ifs(self);
        s.print_state = state.map(str::to_string);
        if ended {
            s.file_filaments_cache = None;
            s.file_filaments_warned = None;
            // Not at the start: START_PRINT may ask before the state is seen
            s.file_first_tool = -1;
            super::refill::refill_disarm(self, "the print ended");
            // Ended, cancelled or stopped by an error: nothing to resume
            super::run::resume_clear(self, "the print ended");
        }
        let s = ifs(self);
        if ended && s.tool_map.iter().copied().ne(s.channels()) {
            s.tool_map = s.channels().collect();
            self.respond_info("IFS: print ended, tool map reset", true);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[optimize(size)]
    fn tmp(name: &str, data: &[u8]) -> std::path::PathBuf {
        let dir = std::env::temp_dir().join(format!("kiln-ifs-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join(name);
        std::fs::write(&p, data).unwrap();
        p
    }

    #[optimize(size)]
    fn parse(p: &std::path::Path) -> Filaments {
        parse_file_filaments(p, std::fs::metadata(p).unwrap().len()).unwrap()
    }

    #[optimize(size)]
    fn none() -> Slicer {
        Slicer::default()
    }

    // _parse_file_filaments' fourth value: the last SLICER_KEYS line wins,
    // 'saves' are the first block's G-code lines with SAVE_
    #[test]
    #[optimize(size)]
    fn slicer_settings() {
        let p = big_file(
            "s.gcode",
            b"; toolchange_gcode = T[next]\n; SAVE_VARIABLE x\n SAVE_VARIABLE VARIABLE=a VALUE=1\nMY_SAVE_X\n; other_gcode = 1\n",
            b"SAVE_VARIABLE late\n; toolchange_gcode =  M600 = 1 \n; wipe_tower = 1\n",
        );
        let s = parse(&p).3;
        assert_eq!(s.saves, v(&[" SAVE_VARIABLE VARIABLE=a VALUE=1", "MY_SAVE_X"]));
        assert_eq!((s.get("toolchange_gcode"), s.get("wipe_tower"), s.get("other_gcode")), (Some("M600 = 1"), Some("1"), None));
    }

    #[optimize(size)]
    fn v(items: &[&str]) -> Vec<String> {
        items.iter().map(|s| s.to_string()).collect()
    }

    // test_ifs.py 13c3's big_file: head + filler + tail, longer than two
    // blocks
    #[optimize(size)]
    fn big_file(name: &str, head: &[u8], tail: &[u8]) -> std::path::PathBuf {
        let chunk = FILAMENT_SCAN_BYTES as usize;
        let mut data = head.to_vec();
        for _ in 0..(3 * chunk) / 9 {
            data.extend_from_slice(b"G1 X1 Y1\n");
        }
        data.extend_from_slice(tail);
        tmp(name, &data)
    }

    #[test]
    #[optimize(size)]
    fn big_file_footer_wins_header_read() {
        // "big file: the footer wins over the header"
        let p = big_file("a.gcode", b"; filament_type = PLA\n; filament_colour = \"#111111\"\n", b"; filament_type = PETG\n; filament_colour = \"#FF0000\"\n");
        assert_eq!(parse(&p), (v(&["PETG"]), v(&["#FF0000"]), vec![], none()));
        // "big file: the header is read when the footer has nothing"
        let p = big_file("b.gcode", b"; filament_type = TPU\n", b"");
        assert_eq!(parse(&p), (v(&["TPU"]), vec![], vec![], none()));
    }

    /// The scan made at the open is used for the same file unchanged,
    /// read again when the file changed or was another
    #[test]
    #[optimize(size)]
    fn prefetched_scan_used_only_for_the_same_file() {
        let p = tmp("pre.gcode", b"; filament_type = PLA\n");
        let pre = prefetch("/sd/pre.gcode".into(), &p).unwrap();
        assert_eq!(pre.res.as_ref().unwrap(), &(v(&["PLA"]), vec![], vec![], none()));
        let key = file_key("/sd/pre.gcode".into(), &std::fs::metadata(&p).unwrap());
        assert_eq!(pre.key, key);
        // a scan result the file doesn't give: taken without a read
        let fake = || Prefetch { key: key.clone(), res: Ok((v(&["TPU"]), vec![], vec![], none())) };
        assert_eq!(scan(Some(fake()), &key, &p).unwrap().0, v(&["TPU"]));
        // another path, or the file rewritten (size or mtime): read again
        let other = ("/sd/other.gcode".to_string(), key.1, key.2);
        assert_eq!(scan(Some(fake()), &other, &p).unwrap().0, v(&["PLA"]));
        std::fs::write(&p, b"; filament_type = PETG\n").unwrap();
        let key2 = file_key("/sd/pre.gcode".into(), &std::fs::metadata(&p).unwrap());
        assert_ne!(key2, key);
        assert_eq!(scan(Some(fake()), &key2, &p).unwrap().0, v(&["PETG"]));
        assert_eq!(scan(None, &key2, &p).unwrap().0, v(&["PETG"]));
        // an open's error is kept for the print start's warning
        let gone = Prefetch { key: key2.clone(), res: Err(std::io::Error::from_raw_os_error(13)) };
        assert_eq!(scan(Some(gone), &key2, &p).unwrap_err().raw_os_error(), Some(13));
        // no stat at the open: nothing made ahead
        assert!(prefetch("/sd/x".into(), &p.with_file_name("missing.gcode")).is_none());
    }

    // test_ifs.py 13c3's edge_file
    #[optimize(size)]
    fn edge_file(name: &str, cut: bool) -> std::path::PathBuf {
        let chunk = FILAMENT_SCAN_BYTES as usize;
        let line = b"; filament_type = ABS\n";
        let tail_line = b"; filament_colour = \"#00FF00\"\n";
        let start = chunk + 1 - line.len() + if cut { line.len() / 2 } else { 0 };
        let mut body = vec![b'G'; start - 1];
        body.push(b'\n');
        body.extend_from_slice(line);
        for _ in 0..(chunk / 6 + 10) {
            body.extend_from_slice(b"G1 X1\n");
        }
        let off = if cut { tail_line.len() / 2 } else { 0 };
        let trailing = chunk + off - tail_line.len();
        body.push(b'\n');
        body.extend_from_slice(tail_line);
        body.extend(std::iter::repeat_n(b'G', trailing - 1));
        body.push(b'\n');
        tmp(name, &body)
    }

    #[test]
    #[optimize(size)]
    fn big_file_edges() {
        // "big file, filament lines ending/starting exactly at both block
        // edges: both read", "... cut ...: both dropped"
        assert_eq!(parse(&edge_file("whole.gcode", false)), (v(&["ABS"]), v(&["#00FF00"]), vec![], none()));
        assert_eq!(parse(&edge_file("cut.gcode", true)), (vec![], vec![], vec![], none()));
    }

    #[test]
    #[optimize(size)]
    fn orca_and_prusa_lines() {
        let p = tmp(
            "o.gcode",
            b"; HEADER_BLOCK_START\nG28\n; filament used [mm] = 281.99, 0.00, 12.50\n; filament_type = PLA;PETG;\"PLA\"\n; filament_colour = #1729AB;\"#FFFFFF\" ; #CD7F32\r\n;filament_type=TPU\x1cG1\n",
        );
        assert_eq!(parse(&p), (v(&["TPU"]), v(&["#1729AB", "#FFFFFF", "#CD7F32"]), v(&["281.99", "0.00", "12.50"]), none()));
    }

    #[test]
    #[optimize(size)]
    fn used_tools_cases() {
        // "usage: above 0 mm prints; missing or not a number counts"
        assert_eq!(used_tools(&[], 0..4), vec![0, 1, 2, 3]);
        assert_eq!(used_tools(&v(&["0", "1"]), 0..8), vec![1, 2, 3, 4, 5, 6, 7]);
        assert_eq!(used_tools(&v(&["1.5", "0.00", "x"]), 0..4), vec![0, 2, 3]);
        assert_eq!(used_tools(&v(&["0", "0", "0", "0"]), 0..4), Vec::<usize>::new());
        assert_eq!(used_tools(&v(&["nan", "-1", " 2 ", "1_0"]), 0..4), vec![2, 3]);
    }

    // Values from CPython running ifs.py's _parse_first_tool on the same bytes
    #[test]
    #[optimize(size)]
    fn first_tool_as_python() {
        let d = |b: &[u8]| first_tool_digits(b);
        assert_eq!(d(b"; T3 in a comment\nG28\nM104 T1 S200\nT2 ; first\nT1\n").as_deref(), Some("2"));
        assert_eq!(d(b"t007\n").as_deref(), Some("7"));
        assert_eq!(d(b"T\nT1x\nTT1\n T4\x0b\r\n").as_deref(), Some("4"));
        assert_eq!(d(b"\xffT1\nT5").as_deref(), Some("5"));
        assert_eq!(d(b"T99999999999999999999999\n").as_deref(), Some("99999999999999999999999"));
        assert_eq!(d(b"\n\n  ;x\n\tT0\t;y").as_deref(), Some("0"));
        assert_eq!(d(b"T1\r\n").as_deref(), Some("1"));
        assert_eq!(d(b"T\xd9\xa1\n"), None);
        assert_eq!(d(b"T1 2\n"), None);
        // Comment lines (thumbnails) aren't counted; 3000 G-code lines are
        assert_eq!(d(&[&b"; thumbnail\n".repeat(5000)[..], b"T3\n"].concat()).as_deref(), Some("3"));
        assert_eq!(d(&[&b"G1\n".repeat(2999)[..], b"T3\n"].concat()).as_deref(), Some("3"));
        assert_eq!(d(&[&b"G1\n".repeat(3000)[..], b"T3\n"].concat()), None);
        // The byte limit: a line cut at it is dropped
        const B: usize = FIRST_TOOL_SCAN_BYTES;
        let fill = |n: usize| {
            let line = [&b";"[..], &[b'x'; 1022], b"\n"].concat();
            let mut out = Vec::new();
            while out.len() + line.len() <= n {
                out.extend_from_slice(&line);
            }
            out.resize(n, b'\n');
            out
        };
        let file = |name: &str, data: Vec<u8>| parse_first_tool(&tmp(name, &data)).unwrap();
        assert_eq!(file("ft-a", [fill(B - 2), b"T4".to_vec()].concat()), None);
        assert_eq!(file("ft-b", [fill(B - 3), b"T4\n".to_vec()].concat()).as_deref(), Some("4"));
        assert_eq!(file("ft-c", [fill(B - 1), b"T4\n".to_vec()].concat()), None);
        assert_eq!(file("ft-d", b"G28\nT1".to_vec()).as_deref(), Some("1"));
    }

    #[test]
    #[optimize(size)]
    fn splitlines_as_python() {
        assert_eq!(splitlines("a\r\nb\rc\nd\x0be\u{85}f\u{2028}"), vec!["a", "b", "c", "d", "e", "f"]);
        assert_eq!(splitlines("a\n\nb"), vec!["a", "", "b"]);
        assert_eq!(splitlines(""), Vec::<&str>::new());
        assert_eq!(splitlines("x\n"), vec!["x"]);
    }
}
