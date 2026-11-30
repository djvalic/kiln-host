//! Kiln's klipper/extras/ad5x_sound.py (ported from Kiln v1.0.1-next
//! c783e3df): the speaker through /usr/bin/ad5x-sound in the background
//! (dev::spawn: posix_spawn, stdin/stdout/stderr DEVNULL), M300,
//! PLAY_MIDI, PLAY_SOUND, SOUND_STOP, SOUND_SETUP, the saved settings
//! (save_variables ad5x_sound), the sounds on print events and at a
//! shutdown, printer.ad5x_sound. The config reads are kiln-config's shape.
//!
//! The print-event watch (`_watch`, every second from klippy:ready) is a
//! wall-clock timer: registered in live mode only, as kiln-host's other
//! wall-clock timers (batch mode's clock jumps to the next timer, so a
//! 1 s timer would run it ahead; klippy's batch runs reach it or not by
//! wall time). The IFS refill sound reads printer.ifs's status once ifs
//! is ported (package I); until then no refill is seen.

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::kiln::{self as shape, Plain};
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_serial::log;

use crate::dev::spawn::{self, Child, Spec};
use crate::gcode::{cerr, CResult};
use crate::load;
use crate::printer::Host;
use crate::pyval::{self, PyVal};

const VARIABLE: &str = "ad5x_sound";
pub const EVENTS: [&str; 7] = ["startup", "start", "complete", "error", "cancelled", "paused", "refill"];
const DEFAULTS: [&str; 7] = ["", "start.mid", "complete.mid", "error.mid", "", "paused.mid", "refill.mid"];

/// print_stats state -> event
#[optimize(size)]
fn state_event(state: &str) -> Option<&'static str> {
    Some(match state {
        "printing" => "start",
        "complete" => "complete",
        "error" => "error",
        "cancelled" => "cancelled",
        "paused" => "paused",
        _ => return None,
    })
}

/// self.volume: an int, or a bool a variables file gave (isinstance(True,
/// int) holds in Python)
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Volume {
    Int(i128),
    Bool(bool),
}

impl Volume {
    #[optimize(size)]
    fn py(self) -> PyVal {
        match self {
            Volume::Int(i) => PyVal::Int(i),
            Volume::Bool(b) => PyVal::Bool(b),
        }
    }
    /// str(volume)
    #[optimize(size)]
    fn str(self) -> String {
        match self {
            Volume::Int(i) => i.to_string(),
            Volume::Bool(b) => if b { "True" } else { "False" }.to_string(),
        }
    }
    /// "%d" % volume
    #[optimize(size)]
    fn pct_d(self) -> String {
        match self {
            Volume::Int(i) => i.to_string(),
            Volume::Bool(b) => (b as i32).to_string(),
        }
    }
}

/// ad5x_sound.AD5XSound (Host.pkg_km2.sound)
pub struct Sound {
    pub player: String,
    pub shipped_dir: String,
    pub user_dir: String,
    pub speaker: bool,
    pub enabled: bool,
    pub volume: Volume,
    /// self.events (DEFAULTS' order)
    pub events: Vec<(&'static str, String)>,
    pub proc: Option<Child>,
    pub state: Option<String>,
    pub refill: Option<String>,
}

impl Sound {
    #[optimize(size)]
    fn event(&self, e: &str) -> Option<&str> {
        self.events.iter().find(|(k, _)| *k == e).map(|(_, v)| v.as_str())
    }

    #[optimize(size)]
    fn set_event(&mut self, e: &str, v: String) {
        if let Some(x) = self.events.iter_mut().find(|(k, _)| *k == e) {
            x.1 = v;
        }
    }

    // AD5XSound.files
    #[optimize(size)]
    pub fn files(&self) -> Vec<String> {
        let mut names: Vec<String> = Vec::new();
        for d in [&self.shipped_dir, &self.user_dir] {
            let Ok(rd) = std::fs::read_dir(d) else { continue };
            for e in rd.flatten() {
                let n = e.file_name().to_string_lossy().into_owned();
                let low = n.to_lowercase();
                if (low.ends_with(".mid") || low.ends_with(".midi")) && !names.contains(&n) {
                    names.push(n);
                }
            }
        }
        names.sort();
        names
    }

    // AD5XSound.find
    #[optimize(size)]
    pub fn find(&self, name: &str) -> Option<String> {
        let name = basename(name);
        for d in [&self.user_dir, &self.shipped_dir] {
            let p = kiln_config::pyos::join(d, name);
            if !name.is_empty() && std::path::Path::new(&p).is_file() {
                return Some(p);
            }
        }
        None
    }

    // AD5XSound.stop
    #[optimize(size)]
    pub fn stop(&mut self) {
        if let Some(p) = self.proc.as_mut()
            && p.poll().is_none()
        {
            let _ = p.terminate();
            if p.wait_timeout(0.5).is_none() {
                let _ = p.kill();
            }
        }
        self.proc = None;
    }

    // AD5XSound._run
    #[optimize(size)]
    fn run(&mut self, args: &[&str]) -> bool {
        if !self.speaker || !self.enabled {
            return false;
        }
        self.stop();
        let mut argv = vec![self.player.clone()];
        argv.extend(args.iter().map(|s| s.to_string()));
        argv.push("--volume".into());
        argv.push(self.volume.str());
        match spawn::spawn(&Spec::quiet(argv)) {
            Ok(c) => {
                self.proc = Some(c);
                true
            }
            Err(e) => {
                log::info(&format!("ad5x_sound: {}", spawn::py_error(&e, &self.player)));
                false
            }
        }
    }

    // AD5XSound.play_file
    #[optimize(size)]
    pub fn play_file(&mut self, name: &str) -> bool {
        match self.find(name) {
            Some(path) => self.run(&["play", &path]),
            None => false,
        }
    }

    // AD5XSound.play_event
    #[optimize(size)]
    pub fn play_event(&mut self, event: &str) {
        if let Some(name) = self.event(event).filter(|n| !n.is_empty()).map(str::to_string) {
            self.play_file(&name);
        }
    }

    #[optimize(size)]
    fn playing(&mut self) -> bool {
        match self.proc.as_mut() {
            Some(p) => p.poll().is_none(),
            None => false,
        }
    }
}

/// os.path.basename
#[optimize(size)]
fn basename(p: &str) -> &str {
    match p.rfind('/') {
        Some(i) => &p[i + 1..],
        None => p,
    }
}

// ad5x_sound.load_config (AD5XSound.__init__)
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = shape::ad5x_sound_load_config(p, config)?;
    let c = o.clone().downcast::<Plain>().map_err(|_| load::not_ported("ad5x_sound object"))?;
    let val = |k: &str| c.values.iter().find(|(n, _)| n == k).map(|(_, v)| v.py_str()).unwrap_or_default();
    let speaker = std::path::Path::new(&val("speaker_conf")).exists();
    let s = Sound {
        player: val("player"),
        shipped_dir: val("shipped_dir"),
        user_dir: val("user_dir"),
        speaker,
        enabled: true,
        volume: Volume::Int(70),
        events: EVENTS.iter().zip(DEFAULTS).map(|(e, d)| (*e, d.to_string())).collect(),
        proc: None,
        state: None,
        refill: None,
    };
    super::modules(p).borrow_mut().x.pkg_km2.sound = Some(s);
    load::on(p, "klippy:connect", handle_load);
    load::on(p, "klippy:ready", |h, _| {
        handle_ready(h);
        Ok(())
    });
    load::on(p, "klippy:shutdown", |h, _| {
        if let Some(s) = h.pkg_km2.sound.as_mut() {
            s.play_event("error");
        }
        Ok(())
    });
    load::ported(p, &["M300", "PLAY_MIDI", "PLAY_SOUND", "SOUND_STOP", "SOUND_SETUP"])?;
    Ok(o)
}

#[optimize(size)]
fn snd(h: &mut Host) -> &mut Sound {
    h.pkg_km2.sound.as_mut().expect("[ad5x_sound]")
}

// AD5XSound._load
#[optimize(size)]
fn handle_load(h: &mut Host, _: &[kiln_config::printer::EventArg]) -> kiln_config::Result<()> {
    let v = h.savevars.as_ref().and_then(|s| s.all.iter().find(|(n, _)| n == VARIABLE).map(|(_, v)| v.clone()));
    let Some(PyVal::Dict(items)) = v else { return Ok(()) };
    let get = |k: &str| items.iter().find(|(n, _)| matches!(n, PyVal::Str(s) if s == k)).map(|(_, v)| v.clone());
    let s = snd(h);
    if let Some(PyVal::Bool(b)) = get("enabled") {
        s.enabled = b;
    }
    // isinstance(v, int): an int or a bool; max(0, min(100, v))
    match get("volume") {
        Some(PyVal::Int(i)) => s.volume = Volume::Int(i.clamp(0, 100)),
        Some(PyVal::Bool(true)) => s.volume = Volume::Bool(true),
        Some(PyVal::Bool(false)) => s.volume = Volume::Int(0),
        _ => {}
    }
    // v.get('events', {}).get(e)
    let events = get("events");
    let items = match &events {
        None => Vec::new(),
        Some(PyVal::Dict(d)) => d.clone(),
        Some(other) => {
            return Err(kiln_config::Error::internal("AttributeError", format!("'{}' object has no attribute 'get'", pyval::type_name(other))));
        }
    };
    for e in EVENTS {
        if let Some((_, PyVal::Str(f))) = items.iter().find(|(k, _)| matches!(k, PyVal::Str(s) if s == e)) {
            s.set_event(e, f.clone());
        }
    }
    Ok(())
}

// AD5XSound._ready
#[optimize(size)]
fn handle_ready(h: &mut Host) {
    snd(h).play_event("startup");
    // reactor.register_timer(self._watch, reactor.NOW): live mode only
    // (the module doc)
    if super::live_m::is_live(h) {
        h.reactor.register_timer("_watch", Rc::new(watch), kiln_reactor::NOW);
    }
}

// AD5XSound._watch
#[optimize(size)]
fn watch(h: &mut Host, eventtime: f64) -> f64 {
    if h.pstats.is_some() {
        let st = h.print_stats_status(eventtime);
        let state = dict_get(&st, "state").and_then(|v| if let PyVal::Str(s) = v { Some(s.clone()) } else { None });
        let s = snd(h);
        if state != s.state {
            if let (Some(_), Some(new)) = (&s.state, &state)
                && let Some(ev) = state_event(new)
                && !(new == "printing" && s.state.as_deref() == Some("paused"))
            {
                s.play_event(ev);
            }
            s.state = state;
        }
    }
    if h.printer.has_object("ifs") {
        // ifs.get_status(eventtime).get('refill') (package I's status)
        let refill = match h.get_status("ifs", eventtime) {
            Some(Ok(st)) => dict_get(&st, "refill").cloned(),
            _ => None,
        };
        let r = match refill {
            Some(PyVal::Str(t)) if !t.is_empty() => Some(t),
            _ => None,
        };
        let s = snd(h);
        if let Some(t) = &r
            && s.refill.as_ref() != Some(t)
            && s.refill.is_some()
        {
            s.play_event("refill");
        }
        s.refill = Some(r.unwrap_or_default());
    }
    let s = snd(h);
    if let Some(p) = s.proc.as_mut()
        && p.poll().is_some()
    {
        s.proc = None;
    }
    eventtime + 1.
}

#[optimize(size)]
fn dict_get<'a>(d: &'a PyVal, k: &str) -> Option<&'a PyVal> {
    match d {
        PyVal::Dict(items) => items.iter().find(|(n, _)| matches!(n, PyVal::Str(s) if s == k)).map(|(_, v)| v),
        _ => None,
    }
}

// AD5XSound._save
#[optimize(size)]
fn save(h: &mut Host) -> CResult {
    if h.savevars.is_none() {
        return Ok(());
    }
    let s = snd(h);
    let events = PyVal::Dict(s.events.iter().map(|(k, v)| (PyVal::str(k), PyVal::str(v))).collect());
    let val = PyVal::dict(vec![("enabled", PyVal::Bool(s.enabled)), ("volume", s.volume.py()), ("events", events)]);
    let script = format!("SAVE_VARIABLE VARIABLE={VARIABLE} VALUE=\"{}\"", pyval::repr(&val));
    h.run_script_from_command(&script)
}

#[optimize(size)]
fn check(minval: f64, maxval: f64) -> Check {
    Check { minval: Some(Num::F(minval)), maxval: Some(Num::F(maxval)), ..Check::NONE }
}

#[optimize(size)]
fn check_i(minval: i128, maxval: i128) -> Check {
    Check { minval: Some(Num::I(minval)), maxval: Some(Num::I(maxval)), ..Check::NONE }
}

/// The package's commands (pkg_km2::command)
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    Some(match name {
        "M300" => cmd_m300(h, gcmd),
        "PLAY_MIDI" => cmd_play_midi(h, gcmd),
        "PLAY_SOUND" => cmd_play_sound(h, gcmd),
        "SOUND_STOP" => {
            snd(h).stop();
            Ok(())
        }
        "SOUND_SETUP" => cmd_sound_setup(h, gcmd),
        _ => return None,
    })
}

// AD5XSound.cmd_M300
#[optimize(size)]
fn cmd_m300(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let hz = gcmd.get_float("S", Some(Some(1000.)), check(20., 20000.))?.unwrap();
    let ms = gcmd.get_float("P", Some(Some(100.)), check(0., 10000.))?.unwrap();
    if ms > 0. {
        let (a, b) = (kiln_py::fmt_f(hz, 0), kiln_py::fmt_f(ms, 0));
        snd(h).run(&["tone", &a, &b]);
    }
    Ok(())
}

// AD5XSound.cmd_PLAY_MIDI
#[optimize(size)]
fn cmd_play_midi(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let name = gcmd.get("FILE", Some("complete.mid"))?.unwrap();
    let s = snd(h);
    if s.find(&name).is_none() {
        let files = s.files().join(", ");
        return Err(cerr(format!(
            "No MIDI file '{name}'. Files: {} (yours go in the config folder's midi/)",
            if files.is_empty() { "none" } else { &files }
        )));
    }
    if !s.speaker {
        return Err(cerr("This system found no speaker"));
    }
    if !s.enabled {
        h.respond_info("Sound is off (SOUND_SETUP ENABLE=1)", true);
        return Ok(());
    }
    snd(h).play_file(&name);
    Ok(())
}

// AD5XSound.cmd_PLAY_SOUND
#[optimize(size)]
fn cmd_play_sound(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let event = gcmd.get("EVENT", None)?.unwrap().to_lowercase();
    if !EVENTS.contains(&event.as_str()) {
        return Err(cerr(format!("EVENT is one of {}", EVENTS.join(", "))));
    }
    snd(h).play_event(&event);
    Ok(())
}

// AD5XSound.cmd_SOUND_SETUP
#[optimize(size)]
fn cmd_sound_setup(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let mut changed = false;
    let p = gcmd.get_command_parameters().clone();
    if p.get("ENABLE").is_some() {
        let v = gcmd.get_int("ENABLE", None, check_i(0, 1))?.unwrap();
        snd(h).enabled = v == 1;
        changed = true;
    }
    if p.get("VOLUME").is_some() {
        let v = gcmd.get_int("VOLUME", None, check_i(0, 100))?.unwrap();
        snd(h).volume = Volume::Int(v);
        changed = true;
    }
    for e in EVENTS {
        let Some(val) = p.get(&e.to_uppercase()) else { continue };
        let val = if val == "0" || val.is_empty() { String::new() } else { basename(val).to_string() };
        let s = snd(h);
        if !val.is_empty() && s.find(&val).is_none() {
            return Err(cerr(format!("No MIDI file '{val}'. Files: {}", s.files().join(", "))));
        }
        s.set_event(e, val);
        changed = true;
    }
    if changed {
        save(h)?;
    }
    let s = snd(h);
    let lines: Vec<String> = EVENTS.iter().map(|e| format!("  {e}: {}", s.event(e).filter(|v| !v.is_empty()).unwrap_or("-"))).collect();
    let files = s.files().join(", ");
    let msg = format!(
        "Speaker: {}, sound {}, volume {}\n{}\nFiles: {}",
        if s.speaker { "found" } else { "none found" },
        if s.enabled { "on" } else { "off" },
        s.volume.pct_d(),
        lines.join("\n"),
        if files.is_empty() { "none" } else { &files }
    );
    h.respond_info(&msg, true);
    Ok(())
}

// AD5XSound.get_status
#[optimize(size)]
pub fn get_status(s: &mut Sound) -> PyVal {
    let events = PyVal::Dict(s.events.iter().map(|(k, v)| (PyVal::str(k), PyVal::str(v))).collect());
    let files = PyVal::List(s.files().iter().map(|f| PyVal::str(f)).collect());
    let playing = s.playing();
    PyVal::dict(vec![
        ("speaker", PyVal::Bool(s.speaker)),
        ("enabled", PyVal::Bool(s.enabled)),
        ("volume", s.volume.py()),
        ("events", events),
        ("files", files),
        ("playing", PyVal::Bool(playing)),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[optimize(size)]
    fn sound(dir: &std::path::Path, speaker: bool) -> Sound {
        Sound {
            player: dir.join("player").to_string_lossy().into_owned(),
            shipped_dir: dir.join("shipped").to_string_lossy().into_owned(),
            user_dir: dir.join("user").to_string_lossy().into_owned(),
            speaker,
            enabled: true,
            volume: Volume::Int(70),
            events: EVENTS.iter().zip(DEFAULTS).map(|(e, d)| (*e, d.to_string())).collect(),
            proc: None,
            state: None,
            refill: None,
        }
    }

    // test_ad5x_sound.py: M300 / PLAY_MIDI argv (the user's midi/ first),
    // no speaker, a missing player (logged, not raised), the files list
    #[test]
    #[optimize(size)]
    fn sound_files_find_and_player() {
        let d = std::env::temp_dir().join(format!("kiln-ad5x-sound-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(d.join("shipped")).unwrap();
        std::fs::create_dir_all(d.join("user")).unwrap();
        for f in ["shipped/complete.mid", "shipped/a.MIDI", "shipped/x.txt", "user/complete.mid", "user/mine.mid"] {
            std::fs::write(d.join(f), b"").unwrap();
        }
        let log = d.join("argv");
        let player = d.join("player");
        std::fs::write(&player, format!("#!/bin/sh\nprintf '%s\\n' \"$*\" >> {}\n", log.display())).unwrap();
        std::fs::set_permissions(&player, std::os::unix::fs::PermissionsExt::from_mode(0o755)).unwrap();
        let mut s = sound(&d, true);
        assert_eq!(s.files(), vec!["a.MIDI", "complete.mid", "mine.mid"]);
        assert_eq!(s.find("../x/complete.mid"), Some(format!("{}/user/complete.mid", d.display())));
        assert_eq!(s.find("a.MIDI"), Some(format!("{}/shipped/a.MIDI", d.display())));
        assert_eq!(s.find(""), None);
        // the script just written: another test thread's fork can hold it
        // open for writing a moment (ETXTBSY), so a spawn may be retried
        let retry = |f: &mut dyn FnMut() -> bool| (0..50).any(|_| f() || (std::thread::sleep(std::time::Duration::from_millis(10)), false).1);
        assert!(retry(&mut || s.play_file("complete.mid")));
        let _ = s.proc.as_mut().unwrap().wait();
        s.volume = Volume::Bool(true);
        s.play_event("error");
        assert!(retry(&mut || s.run(&["tone", "880", "250"])));
        let _ = s.proc.as_mut().unwrap().wait();
        let text = std::fs::read_to_string(&log).unwrap();
        assert_eq!(text, format!("play {}/user/complete.mid --volume 70\ntone 880 250 --volume True\n", d.display()));
        // no speaker, sound off: nothing runs
        let mut q = sound(&d, false);
        assert!(!q.run(&["tone", "1", "1"]));
        q.speaker = true;
        q.enabled = false;
        assert!(!q.run(&["tone", "1", "1"]));
        // a missing player: False (the OSError logged)
        q.enabled = true;
        q.player = d.join("none").to_string_lossy().into_owned();
        assert!(!q.run(&["tone", "1", "1"]));
        assert!(q.proc.is_none());
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    #[optimize(size)]
    fn sound_state_events() {
        assert_eq!(state_event("printing"), Some("start"));
        assert_eq!(state_event("standby"), None);
        assert_eq!(Volume::Bool(true).pct_d(), "1");
        assert_eq!(Volume::Bool(true).str(), "True");
    }
}
