//! klipper/extras/ifs.py's IFS state (IFS.__init__'s runtime fields), the
//! [ifs] options it keeps, the save variables (_load_variables,
//! _save_variable, _save_materials), the loaded slot (_set_channel,
//! _close_find, _refuse_blocked) and the auto-refill matching
//! (_refill_candidates, _refill_backups, _refill_check_backup).

use kiln_config::modules::gcode_macro::Template;
use kiln_config::modules::kiln_ifs::Ifs as IfsShape;

use super::model::{self, Material, MAP_MODES, MAX_CHANNELS, MAX_SLOTS, REFILL_MATCHES, SAVED_SOURCES, UNIT_CHANNELS};
use crate::gcode::{cerr, CResult};
use crate::printer::Host;
use crate::pyval::{self, PyVal};

/// The [ifs] options IFS.__init__ reads (kiln-config's shape read them)
pub struct Cfg {
    pub name: String,
    pub mode: String,
    pub presence_interval: f64,
    pub feeder_name: String,
    pub selector_name: String,
    pub selector_channel_dist: f64,
    pub selector_release_offset: f64,
    pub serial_port: String,
    pub baud: i64,
    pub reply_timeout: f64,
    pub poll_interval: f64,
    pub status_interval: f64,
    /// channels: None auto (F13's channel_count, else 4), or 1-16
    pub channels_fixed: Option<i64>,
    pub load_length: f64,
    pub load_speed: f64,
    pub unload_length: f64,
    pub unload_speed: f64,
    pub backoff_length: f64,
    pub retract_length: f64,
    pub retract_speed: f64,
    pub purge_rounds: i64,
    pub purge_threshold: i64,
    pub stock_color_quirk: bool,
    pub load_retries: i64,
    pub head_sensor: Option<String>,
    pub head_below: f64,
    pub head_above: f64,
    pub push_length: f64,
    pub push_speed: f64,
    pub flush_length: f64,
    pub flush_speed: f64,
    pub prefeed: bool,
    pub prefeed_length: f64,
    pub prefeed_speed: f64,
    pub prefeed_backoff: f64,
    pub eject_length: f64,
    pub eject_speed: f64,
    pub eject_timeout: f64,
    pub default_temp: f64,
    pub find_temp: f64,
    pub find_settle: f64,
    /// self.material_temps (dict order)
    pub material_temps: Vec<(String, f64)>,
    pub sensor_poll: f64,
    pub tune_max_speed: f64,
    pub tune_load_margin: f64,
    pub sensor_purge: bool,
    pub purge_step: f64,
    pub purge_confirm: f64,
    pub purge_finish: f64,
    pub purge_mode_variable: Option<String>,
    pub prime_at_print: bool,
    pub refill_color_tolerance: f64,
    pub refill_poll: f64,
    pub prime_length: f64,
    pub pre_cut_retract_length: f64,
    pub pre_cut_retract_speed: f64,
    pub select_timeout: f64,
    pub load_timeout: f64,
    pub unload_timeout: f64,
    pub release_timeout: f64,
    /// before, cut, unload, purge_start, purge, prime, prime_at_print,
    /// after, abort (the shape's order)
    pub templates: Vec<Template>,
}

impl Cfg {
    #[optimize(size)]
    pub fn from_shape(s: &IfsShape) -> Cfg {
        Cfg {
            name: s.name.clone(),
            mode: s.mode.as_str().unwrap_or("auto").to_string(),
            presence_interval: s.float("presence_interval"),
            feeder_name: s.str("feeder_stepper").unwrap_or_default(),
            selector_name: s.str("selector_stepper").unwrap_or_default(),
            selector_channel_dist: s.float("selector_channel_dist"),
            selector_release_offset: s.float("selector_release_offset"),
            serial_port: s.str("serial").unwrap_or_default(),
            baud: s.int("baud"),
            reply_timeout: s.float("reply_timeout"),
            poll_interval: s.float("poll_interval"),
            status_interval: s.float("status_interval"),
            channels_fixed: s.int_opt("channels"),
            load_length: s.float("load_length"),
            load_speed: s.float("load_speed"),
            unload_length: s.float("unload_length"),
            unload_speed: s.float("unload_speed"),
            backoff_length: s.float("backoff_length"),
            retract_length: s.float("retract_length"),
            retract_speed: s.float("retract_speed"),
            purge_rounds: s.int("purge_rounds"),
            purge_threshold: s.int("purge_volume_threshold"),
            stock_color_quirk: s.bool("stock_color_quirk"),
            load_retries: s.int("load_retries"),
            head_sensor: s.str("head_sensor"),
            head_below: s.float("head_sensor_present_below"),
            head_above: s.float("head_sensor_present_above"),
            push_length: s.float("push_length"),
            push_speed: s.float("push_speed"),
            flush_length: s.float("flush_length"),
            flush_speed: s.float("flush_speed"),
            prefeed: s.bool("prefeed_on_insert"),
            prefeed_length: s.float("prefeed_length"),
            prefeed_speed: s.float("prefeed_speed"),
            prefeed_backoff: s.float("prefeed_backoff"),
            eject_length: s.float("eject_length"),
            eject_speed: s.float("eject_speed"),
            eject_timeout: s.float("eject_timeout"),
            default_temp: s.float("default_temp"),
            find_temp: s.float("find_temp"),
            find_settle: s.float("find_settle"),
            material_temps: s.material_temps.clone(),
            sensor_poll: s.float("sensor_poll"),
            tune_max_speed: s.float("tune_max_speed"),
            tune_load_margin: s.float("tune_load_margin"),
            sensor_purge: s.bool("sensor_purge"),
            purge_step: s.float("purge_step"),
            purge_confirm: s.float("purge_confirm"),
            purge_finish: s.float("purge_finish"),
            purge_mode_variable: s.str("purge_mode_variable"),
            prime_at_print: s.bool("prime_at_print"),
            refill_color_tolerance: s.float("refill_color_tolerance"),
            refill_poll: s.float("refill_poll"),
            prime_length: s.float("prime_length"),
            pre_cut_retract_length: s.float("pre_cut_retract_length"),
            pre_cut_retract_speed: s.float("pre_cut_retract_speed"),
            select_timeout: s.float("select_timeout"),
            load_timeout: s.float("load_timeout"),
            unload_timeout: s.float("unload_timeout"),
            release_timeout: s.float("release_timeout"),
            templates: s.templates.clone(),
        }
    }
    /// self.material_temps.get(t)
    #[optimize(size)]
    pub fn material_temp(&self, t: &str) -> Option<f64> {
        self.material_temps.iter().find(|(k, _)| k == t).map(|(_, v)| *v)
    }
}

/// self.tuned (None = the [ifs] option)
#[derive(Clone, Debug, Default)]
pub struct Tuned {
    pub speed: Option<f64>,
    pub unload_dist: Option<f64>,
    pub tube_unload: Option<f64>,
    pub flush: Option<f64>,
    /// per slot (MAX_CHANNELS: a count change keeps them)
    pub load_dist: [Option<f64>; MAX_SLOTS],
}

/// The IFS object's runtime fields (IFS.__init__ "Runtime state" and the
/// MCU-mode and progress fields)
pub struct Ifs {
    pub cfg: Cfg,
    pub mutex: kiln_reactor::Mutex,
    /// the IFS board's dictionary version (batch mode: from -d at load)
    pub mcu_dict_version: Option<String>,
    pub is_mcu_mode: bool,
    pub mcu_present: Option<i64>,
    pub mcu_inserted: i64,
    pub mcu_selected: i64,
    pub presence_timer: Option<kiln_reactor::Timer<Host>>,
    pub selector_homed: bool,
    pub auto_refill: bool,
    pub refill_match: String,
    pub refill_busy: bool,
    /// (old slot, backup slot) between the slot's IFS sensor going empty
    /// and the toolhead runout (IFS_RUNOUT), else None
    pub refill_pending: Option<(i64, i64)>,
    // A tool change (IFS_SWAP, IFS_LOAD, T0-T3) from its start, queued
    // moves waited for included, to its end: no refill arms meanwhile
    pub changing: bool,
    pub refill_note: String,
    pub refill_warned: i64,
    pub refill_noticed: Vec<i64>,
    pub refill_notice: String,
    /// (old, new) between before_gcode and after_gcode
    pub swap_open: Option<(i64, i64)>,
    /// the serial link is open (self.fd is not None)
    pub connected: bool,
    pub status_timer: Option<kiln_reactor::Timer<Host>>,
    pub retry_timer: Option<kiln_reactor::Timer<Host>>,
    /// _runout_off: operations holding the toolhead runout off now, and
    /// the timer that switches it back on after the last one
    pub runout_holds: i64,
    pub runout_timer: Option<kiln_reactor::Timer<Host>>,
    pub version: Option<String>,
    /// channel_count in F13 (a splitter), None absent
    pub board_channels: Option<i64>,
    /// IFS.tool_cmds: the TOOL_CMDS the module registered
    pub tool_cmds: Vec<&'static str>,
    /// IFS.shrink_to, shrink_seen: a lower count seen, in this many F13
    /// replies in a row
    pub shrink_to: Option<i64>,
    pub shrink_seen: i64,
    /// IFS.count_checked: the loaded slot checked against the first count
    pub count_checked: bool,
    /// len(self.channels): channels 1..=count, tools 0..count
    pub count: i64,
    pub channel: i64,
    pub channel_source: String,
    pub saved_source: Option<String>,
    /// per slot (MAX_CHANNELS)
    pub materials: [Material; MAX_SLOTS],
    /// slicer tool n -> channel, one per tool
    pub tool_map: Vec<i64>,
    pub map_mode: String,
    pub zmod_prev: Option<String>,
    /// last_status (dict order; F13's fields, or MCU mode's five)
    pub last_status: Vec<(String, i128)>,
    /// per slot (MAX_CHANNELS)
    pub silk: Vec<i128>,
    pub stall: Vec<i128>,
    pub busy: bool,
    pub is_ready: bool,
    pub led_enabled: bool,
    pub led_sleep: bool,
    /// (red, green): the pins' request queues (output_pin.rs)
    pub led_pins: Option<[usize; 2]>,
    pub led_sent: [Option<f64>; 2],
    pub led_blink: bool,
    pub led_timer: Option<kiln_reactor::Timer<Host>>,
    pub error: Option<String>,
    pub error_channel: i64,
    pub driver_fault: bool,
    pub operation: String,
    pub phase: String,
    pub step_activity: Option<String>,
    pub step_channel: i64,
    pub target_channel: i64,
    pub stop_requested: bool,
    pub print_state: Option<String>,
    pub adopt_pending: bool,
    /// ((path, size, mtime_ns), (types, colours, used))
    pub file_filaments_cache: Option<((String, u64, i128), super::file_scan::Filaments)>,
    pub file_filaments_warned: Option<String>,
    pub heat_wait: Option<f64>,
    pub tuned: Tuned,
    pub tune_progress: Option<f64>,
    pub first_swap_pending: bool,
    pub tune_unloaded: i64,
    pub head_found: i64,
    pub find_result: String,
    pub find_open: bool,
    pub tube_blocked: bool,
    pub tube_slot: i64,
    pub find_strand: Option<i64>,
    pub unload_strand: i64,
    pub tune_message: String,
    pub last_feed: f64,
    pub mcu_stop_at: Option<f64>,
    /// the "not ported yet" texts logged so far (skip_not_ported)
    pub not_ported_seen: Vec<String>,
}

impl Ifs {
    // IFS.__init__'s runtime fields
    #[optimize(size)]
    pub fn new(shape: &IfsShape, mutex: kiln_reactor::Mutex, mcu_dict_version: Option<String>) -> Ifs {
        let cfg = Cfg::from_shape(shape);
        let count = cfg.channels_fixed.unwrap_or(UNIT_CHANNELS);
        Ifs {
            auto_refill: shape.bool("auto_refill"),
            refill_match: shape.str("refill_match").unwrap_or_else(|| "similar".into()),
            cfg,
            mutex,
            mcu_dict_version,
            is_mcu_mode: false,
            mcu_present: None,
            mcu_inserted: 0,
            mcu_selected: 0,
            presence_timer: None,
            selector_homed: false,
            refill_busy: false,
            refill_pending: None,
            changing: false,
            refill_note: String::new(),
            refill_warned: 0,
            refill_noticed: Vec::new(),
            refill_notice: String::new(),
            swap_open: None,
            connected: false,
            status_timer: None,
            retry_timer: None,
            runout_holds: 0,
            runout_timer: None,
            version: None,
            board_channels: None,
            tool_cmds: Vec::new(),
            shrink_to: None,
            shrink_seen: 0,
            count_checked: false,
            count,
            channel: 0,
            channel_source: String::new(),
            saved_source: None,
            materials: Default::default(),
            tool_map: (1..=count).collect(),
            map_mode: "fixed".into(),
            zmod_prev: None,
            last_status: Vec::new(),
            silk: vec![0; MAX_SLOTS],
            stall: vec![0; MAX_SLOTS],
            busy: false,
            is_ready: false,
            led_enabled: true,
            led_sleep: false,
            led_pins: None,
            led_sent: [None, None],
            led_blink: false,
            led_timer: None,
            error: None,
            error_channel: 0,
            driver_fault: false,
            operation: String::new(),
            phase: String::new(),
            step_activity: None,
            step_channel: 0,
            target_channel: 0,
            stop_requested: false,
            print_state: None,
            adopt_pending: false,
            file_filaments_cache: None,
            file_filaments_warned: None,
            heat_wait: None,
            tuned: Tuned::default(),
            tune_progress: None,
            first_swap_pending: false,
            tune_unloaded: 0,
            head_found: 0,
            find_result: String::new(),
            find_open: false,
            tube_blocked: false,
            tube_slot: 0,
            find_strand: None,
            unload_strand: 0,
            tune_message: String::new(),
            last_feed: 0.,
            mcu_stop_at: None,
            not_ported_seen: Vec::new(),
        }
    }

    /// self.last_status.get(key)
    #[optimize(size)]
    pub fn st(&self, key: &str) -> Option<i128> {
        self.last_status.iter().find(|(k, _)| k == key).map(|(_, v)| *v)
    }
    /// self.last_status[key] = v
    #[optimize(size)]
    pub fn set_st(&mut self, key: &str, v: i128) {
        match self.last_status.iter_mut().find(|(k, _)| k == key) {
            Some(e) => e.1 = v,
            None => self.last_status.push((key.to_string(), v)),
        }
    }
    /// self.channels: 1..=count
    #[optimize(size)]
    pub fn channels(&self) -> std::ops::RangeInclusive<i64> {
        1..=self.count
    }
    /// self.tools: 0..count
    #[optimize(size)]
    pub fn tools(&self) -> std::ops::Range<usize> {
        0..self.count as usize
    }
    /// IFS._mask: mask_channels(mask, len(self.channels))
    #[optimize(size)]
    pub fn mask(&self, mask: Option<i64>) -> Vec<i64> {
        model::mask_channels(mask, self.count)
    }
    /// self._mask(self.last_status.get('silk_state'))
    #[optimize(size)]
    pub fn present(&self) -> Vec<i64> {
        self.mask(self.st("silk_state").map(|v| v as i64))
    }
    /// IFS._activity: decode_activity(st.get('FFS_state'), count,
    /// st.get('chan') or 0)
    #[optimize(size)]
    pub fn activity(&self) -> (Option<String>, Option<i64>) {
        model::decode_activity(self.st("FFS_state").map(|v| v as i64), self.count, self.st("chan").unwrap_or(0) as i64)
    }
    /// IFS._fmt_move: L and S of an IFS move; whole numbers (at least 1)
    /// on a splitter (it reports channel_count, or [ifs] channels is over
    /// 4): the IFS Jacker drops both when either has a decimal point
    #[optimize(size)]
    pub fn fmt_move(&self, v: f64) -> String {
        model::fmt_move(v, self.board_channels.is_some() || self.count > UNIT_CHANNELS)
    }
    /// "F10 C%d L%s S%s" % (chan, self._fmt_move(length),
    /// self._fmt_move(speed)): feed a lane
    #[optimize(size)]
    pub fn feed_cmd(&self, chan: i64, length: f64, speed: f64) -> String {
        format!("F10 C{chan} L{} S{}", self.fmt_move(length), self.fmt_move(speed))
    }
    /// "F11 C%d L%s S%s" with _fmt_move: pull a lane back
    #[optimize(size)]
    pub fn retract_cmd(&self, chan: i64, length: f64, speed: f64) -> String {
        format!("F11 C{chan} L{} S{}", self.fmt_move(length), self.fmt_move(speed))
    }
    /// self.colors: the channels in use
    #[optimize(size)]
    pub fn colors(&self) -> Vec<Option<String>> {
        self.channels().map(|c| self.materials[(c - 1) as usize].color.clone()).collect()
    }
    // IFS._slot_temp
    #[optimize(size)]
    pub fn slot_temp(&self, chan: i64) -> Option<f64> {
        let m = &self.materials[(chan - 1) as usize];
        if let Some(t) = m.temp.filter(|t| *t != 0.) {
            return Some(t);
        }
        m.mtype.as_deref().and_then(|t| self.cfg.material_temp(t))
    }
    // IFS._unload_len, _tube_len, _tube_speed (a tuned 0 is never saved)
    #[optimize(size)]
    pub fn unload_len(&self) -> f64 {
        self.tuned.unload_dist.filter(|v| *v != 0.).unwrap_or(self.cfg.unload_length)
    }
    #[optimize(size)]
    pub fn tube_len(&self) -> f64 {
        self.tuned.tube_unload.filter(|v| *v != 0.).unwrap_or(self.cfg.retract_length)
    }
    // IFS._refill_candidates
    #[optimize(size)]
    pub fn refill_candidates(&self, chan: i64, present: &[i64]) -> Vec<i64> {
        refill_candidates(&self.materials, self.count, &self.refill_match, self.cfg.refill_color_tolerance, chan, present)
    }
    // IFS._refill_backups: per slot with filament, the slots that would
    // take over ({str(c): [...]})
    #[optimize(size)]
    pub fn refill_backups(&self) -> Vec<(i64, Vec<i64>)> {
        let present = self.present();
        self.channels().map(|c| (c, if present.contains(&c) { self.refill_candidates(c, &present) } else { Vec::new() })).collect()
    }
}

// IFS._refill_candidates: the other slots with filament of chan's
// material and a matching colour (refill_match), the nearest colour first
#[optimize(size)]
pub fn refill_candidates(materials: &[Material], count: i64, refill_match: &str, tolerance: f64, chan: i64, present: &[i64]) -> Vec<i64> {
    let m = &materials[(chan - 1) as usize];
    let Some(mtype) = m.mtype.as_ref().filter(|t| !t.is_empty()) else { return Vec::new() };
    let rgb = m.color.as_deref().and_then(model::parse_color);
    let mut found: Vec<(f64, i64)> = Vec::new();
    for c in 1..=count {
        if c == chan || !present.contains(&c) {
            continue;
        }
        let o = &materials[(c - 1) as usize];
        if o.mtype.as_ref() != Some(mtype) {
            continue;
        }
        let orgb = o.color.as_deref().and_then(model::parse_color);
        let d;
        if refill_match == "any" {
            d = 0.;
        } else if rgb.is_none() != orgb.is_none() {
            continue;
        } else {
            d = match (rgb, orgb) {
                (Some(a), Some(b)) => color_distance(a, b),
                _ => 0.,
            };
            let limit = if refill_match == "exact" { 0. } else { tolerance };
            if d > limit {
                continue;
            }
        }
        found.push((d, c));
    }
    // sorted(found): by distance, then slot
    found.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal).then(a.1.cmp(&b.1)));
    found.into_iter().map(|(_, c)| c).collect()
}

/// math.sqrt(sum((a - b) ** 2 for a, b in zip(rgb, orgb))): int sums,
/// then the float root
#[optimize(size)]
pub fn color_distance(a: (i64, i64, i64), b: (i64, i64, i64)) -> f64 {
    let s = (a.0 - b.0).pow(2) + (a.1 - b.1).pow(2) + (a.2 - b.2).pow(2);
    (s as f64).sqrt()
}

/// The IFS object (Host.pkg_i.ifs)
#[optimize(size)]
pub fn ifs(h: &mut Host) -> &mut Ifs {
    h.pkg_i.ifs.as_mut().expect("[ifs]")
}

/// `isinstance(val, (int, float)) and not isinstance(val, bool) and val > 0`
#[optimize(size)]
fn positive_num(v: Option<&PyVal>) -> Option<f64> {
    match v? {
        PyVal::Int(i) if *i > 0 => Some(*i as f64),
        PyVal::Float(f) if *f > 0. => Some(*f),
        _ => None,
    }
}

/// `(text or "")` of a saved value for parse_color/parse_material: Err
/// for a truthy value that isn't a str (Python's AttributeError on .strip())
#[optimize(size)]
fn saved_text(v: Option<&PyVal>) -> Result<String, String> {
    match v {
        None | Some(PyVal::None) => Ok(String::new()),
        Some(PyVal::Str(s)) => Ok(s.clone()),
        Some(v) if !truthy(v) => Ok(String::new()),
        Some(v) => Err(format!("AttributeError: '{}' object has no attribute 'strip'", pyval::type_name(v))),
    }
}

#[optimize(size)]
fn truthy(v: &PyVal) -> bool {
    match v {
        PyVal::None => false,
        PyVal::Bool(b) => *b,
        PyVal::Int(i) => *i != 0,
        PyVal::Float(f) => *f != 0.,
        PyVal::Str(s) => !s.is_empty(),
        PyVal::List(l) | PyVal::Tuple(l) | PyVal::Set(l) => !l.is_empty(),
        PyVal::Dict(d) => !d.is_empty(),
        PyVal::Bytes(b) => !b.is_empty(),
        PyVal::BigInt(_) => true,
    }
}

#[optimize(size)]
fn dict_get<'a>(d: &'a [(PyVal, PyVal)], key: &str) -> Option<&'a PyVal> {
    d.iter().find(|(k, _)| matches!(k, PyVal::Str(s) if s == key)).map(|(_, v)| v)
}

/// self.printer.lookup_object('save_variables').allVariables.get(name)
#[optimize(size)]
pub fn saved(h: &Host, name: &str) -> Option<PyVal> {
    h.savevars.as_ref()?.all.iter().find(|(k, _)| k == name).map(|(_, v)| v.clone())
}

impl Host {
    // IFS._set_channel_count: channels 1..count, tools T0..T<count-1>;
    // the tool map keeps its tools, new tools map to their own slot, a
    // tool aimed at a slot that is gone goes back to its own
    #[optimize(size)]
    pub fn ifs_set_channel_count(&mut self, count: i64) {
        let s = ifs(self);
        if count == s.count {
            return;
        }
        kiln_serial::log::info(&format!("ifs: {count} channels"));
        s.count = count;
        s.tool_map = model::remap_tool_map(&s.tool_map, count);
        if s.channel > count {
            // Loaded from a unit that is not on the link now: the record
            // (ifs_loaded) is kept for when it comes back
            kiln_serial::log::warning(&format!("ifs: loaded channel {} is beyond the {count} channels", s.channel));
        }
        super::sync_tools(self);
    }
    // IFS._update_channel_count: from an F13 reply's channel_count (a
    // splitter), unless [ifs] channels sets the count
    #[optimize(size)]
    pub fn ifs_update_channel_count(&mut self, channel_count: Option<i128>) {
        let s = ifs(self);
        let reported = model::reported_count(channel_count);
        if reported != s.board_channels {
            s.board_channels = reported;
            if let Some(r) = reported {
                kiln_serial::log::info(&format!("ifs: the board reports {r} channels"));
            }
        }
        if let Some(fixed) = s.cfg.channels_fixed {
            if let Some(r) = reported.filter(|r| *r != fixed) {
                kiln_serial::log::warning(&format!("ifs: [ifs] channels is {fixed} but the board reports {r}"));
            }
        } else {
            self.ifs_apply_count(reported.unwrap_or(UNIT_CHANNELS));
        }
        self.ifs_check_loaded_count();
    }
    // IFS._apply_count: more channels are used now; fewer never while a
    // print runs or is paused, else once SHRINK_REPLIES replies in a row
    // say so
    #[optimize(size)]
    pub fn ifs_apply_count(&mut self, count: i64) {
        if count >= ifs(self).count {
            let s = ifs(self);
            (s.shrink_to, s.shrink_seen) = (None, 0);
            self.ifs_set_channel_count(count);
            return;
        }
        if self.ifs_print_holds_printer() {
            let s = ifs(self);
            if s.shrink_to != Some(count) {
                kiln_serial::log::info(&format!("ifs: the board reports {count} channels; kept at {} during the print", s.count));
            }
            (s.shrink_to, s.shrink_seen) = (Some(count), 0);
            return;
        }
        let s = ifs(self);
        if s.shrink_to == Some(count) {
            s.shrink_seen += 1;
        } else {
            (s.shrink_to, s.shrink_seen) = (Some(count), 1);
        }
        if s.shrink_seen >= model::SHRINK_REPLIES {
            (s.shrink_to, s.shrink_seen) = (None, 0);
            self.ifs_set_channel_count(count);
        }
    }
    // IFS._check_loaded_count: once, at the first count, a loaded slot
    // beyond it counts as unknown (ifs_loaded stays saved)
    #[optimize(size)]
    pub fn ifs_check_loaded_count(&mut self) {
        let s = ifs(self);
        if s.count_checked {
            return;
        }
        s.count_checked = true;
        if s.channel > s.count {
            kiln_serial::log::warning(&format!("ifs: saved loaded slot {} is beyond the {} channels: unknown", s.channel, s.count));
            s.channel = 0;
            s.channel_source = String::new();
        }
    }
    // IFS._load_variables: the loaded channel and slot materials from
    // save_variables (ifs_loaded replaced ifs_channel, ifs_materials
    // replaced ifs_colors: the old ones read when the new are absent).
    // Err: Python's exception (a saved value of an unusable type)
    #[optimize(size)]
    pub fn ifs_load_variables(&mut self) -> Result<(), String> {
        if self.savevars.is_none() {
            return Ok(());
        }
        let all: Vec<(String, PyVal)> = self.savevars.as_ref().unwrap().all.clone();
        let get = |n: &str| all.iter().find(|(k, _)| k == n).map(|(_, v)| v);
        let s = ifs(self);
        // int(v.get('ifs_loaded', v.get('ifs_channel', 0)))
        let raw = get("ifs_loaded").or_else(|| get("ifs_channel"));
        s.channel = match raw {
            None => 0,
            Some(PyVal::Int(i)) => *i as i64,
            Some(PyVal::Bool(b)) => *b as i64,
            Some(PyVal::Float(f)) if f.is_finite() => f.trunc() as i64,
            Some(PyVal::Str(t)) => kiln_py::parse_int(t).map(|i| i as i64).unwrap_or(0),
            _ => 0,
        };
        if !(0..=MAX_CHANNELS).contains(&s.channel) {
            s.channel = 0;
        }
        let src = get("ifs_loaded_source");
        s.saved_source = match src {
            Some(PyVal::Str(t)) if SAVED_SOURCES.contains(&t.as_str()) => Some(t.clone()),
            _ => None,
        };
        s.channel_source = if s.channel != 0 { s.saved_source.clone().unwrap_or_else(|| "kiln".into()) } else { String::new() };
        let mats = get("ifs_materials");
        let colors = get("ifs_colors");
        match (mats, colors) {
            // One entry per slot: 4, or as many as a splitter had
            (Some(PyVal::List(l) | PyVal::Tuple(l)), _) if (1..=MAX_SLOTS).contains(&l.len()) => {
                for (slot, m) in s.materials.iter_mut().zip(l.iter()) {
                    let PyVal::Dict(m) = m else { continue };
                    if let Ok(t) = model::parse_material(&saved_text(dict_get(m, "type"))?) {
                        slot.mtype = t;
                    }
                    slot.color = model::format_color(&saved_text(dict_get(m, "color"))?);
                    slot.temp = match dict_get(m, "temp") {
                        Some(PyVal::Int(i)) if *i > 0 => Some(*i as f64),
                        Some(PyVal::Bool(true)) => Some(1.),
                        Some(PyVal::Float(f)) if *f > 0. => Some(*f),
                        _ => None,
                    };
                    // Spool details (1.12); one that can't be used is dropped
                    let none = PyVal::None;
                    let text = |f: &str| match dict_get(m, f) {
                        Some(v @ PyVal::Str(_)) => v.clone(),
                        _ => PyVal::None,
                    };
                    slot.spool_id = model::parse_spool_id(dict_get(m, "spool_id").unwrap_or(&none)).unwrap_or(None);
                    slot.vendor = model::parse_slot_text(&text("vendor")).unwrap_or(None);
                    slot.name = model::parse_slot_text(&text("name")).unwrap_or(None);
                    slot.filament_id = model::parse_slot_text(&text("filament_id")).unwrap_or(None);
                    slot.bed_temp = model::parse_bed_temp(dict_get(m, "bed_temp").unwrap_or(&none)).unwrap_or(None);
                }
            }
            (_, Some(PyVal::List(l) | PyVal::Tuple(l))) if (1..=MAX_SLOTS).contains(&l.len()) => {
                for (slot, c) in s.materials.iter_mut().zip(l.iter()) {
                    slot.color = model::format_color(&saved_text(Some(c))?);
                }
            }
            _ => {}
        }
        match get("ifs_auto_refill") {
            Some(PyVal::Bool(b)) => s.auto_refill = *b,
            Some(PyVal::Int(i)) => s.auto_refill = *i != 0,
            _ => {}
        }
        match get("ifs_led") {
            Some(PyVal::Bool(b)) => s.led_enabled = *b,
            Some(PyVal::Int(i)) => s.led_enabled = *i != 0,
            _ => {}
        }
        if let Some(PyVal::Str(rm)) = get("ifs_refill_match")
            && REFILL_MATCHES.contains(&rm.as_str())
        {
            s.refill_match = rm.clone();
        }
        if let Some(PyVal::Str(mm)) = get("ifs_map_mode")
            && MAP_MODES.contains(&mm.as_str())
        {
            s.map_mode = mm.clone();
        }
        s.zmod_prev = match get("ifs_zmod_prev") {
            Some(PyVal::Str(z)) if MAP_MODES.contains(&z.as_str()) => Some(z.clone()),
            _ => None,
        };
        s.find_open = matches!(get("ifs_find_open"), Some(PyVal::Bool(true)));
        s.tube_blocked = matches!(get("ifs_tube_blocked"), Some(PyVal::Bool(true)));
        s.tuned = Tuned {
            speed: positive_num(get("ifs_speed")),
            unload_dist: positive_num(get("ifs_unload_dist")),
            tube_unload: positive_num(get("ifs_tube_unload")),
            flush: positive_num(get("ifs_flush")),
            load_dist: std::array::from_fn(|i| positive_num(get(&model::load_dist_var(i as i64 + 1)))),
        };
        Ok(())
    }

    // IFS._save_variable: SAVE_VARIABLE VARIABLE=name VALUE="repr(value)"
    #[optimize(size)]
    pub fn ifs_save_variable(&mut self, name: &str, value: &PyVal) -> CResult {
        if self.savevars.is_none() {
            return Ok(());
        }
        self.run_script_from_command(&format!("SAVE_VARIABLE VARIABLE={name} VALUE=\"{}\"", pyval::repr(value)))
    }

    // IFS._save_materials: the slots in use, and any set slot beyond them
    // (a unit off the link now keeps its spools)
    #[optimize(size)]
    pub fn ifs_save_materials(&mut self) -> CResult {
        let s = ifs(self);
        let used = s.materials.iter().rposition(Material::any_set).map_or(0, |i| i as i64 + 1);
        let count = s.count.max(used) as usize;
        let v = PyVal::List(s.materials[..count].iter().map(Material::to_py).collect());
        self.ifs_save_variable("ifs_materials", &v)
    }

    // IFS._set_channel: the slot in the nozzle (ifs_loaded), its source;
    // a guess or a user's word saved before the channel, Kiln's own after
    #[optimize(size)]
    pub fn ifs_set_channel(&mut self, chan: i64, source: &str) -> CResult {
        let source = if chan != 0 { source } else { "" };
        let keep = SAVED_SOURCES.contains(&source).then(|| source.to_string());
        let s = ifs(self);
        if keep.is_some() && keep != s.saved_source {
            s.saved_source = keep.clone();
            self.ifs_save_variable("ifs_loaded_source", &PyVal::opt_str(&keep))?;
        }
        let s = ifs(self);
        s.channel = chan;
        s.channel_source = source.to_string();
        if let Some((old, _)) = s.refill_pending
            && chan != old
        {
            // The slot that ran out left the nozzle: nothing to take over from
            super::refill::refill_disarm(self, &format!("slot {old} is no longer loaded"));
        }
        self.ifs_save_variable("ifs_loaded", &PyVal::Int(chan as i128))?;
        let s = ifs(self);
        if chan != 0 && keep != s.saved_source {
            s.saved_source = keep.clone();
            self.ifs_save_variable("ifs_loaded_source", &PyVal::opt_str(&keep))?;
        }
        self.ifs_close_find(chan == 0)?;
        // For plugins (docs/plugin-api.md): the slot now in the nozzle
        crate::events::send_ifs_loaded(self, chan).map_err(|e| cerr(e.msg))?;
        self.ifs_refill_check_backup(chan)
    }

    // IFS._close_find: the toolhead's slot is known again
    #[optimize(size)]
    pub fn ifs_close_find(&mut self, tube: bool) -> CResult {
        if ifs(self).find_open {
            ifs(self).find_open = false;
            self.ifs_save_variable("ifs_find_open", &PyVal::None)?;
        }
        let s = ifs(self);
        if tube && s.tube_blocked {
            s.tube_blocked = false;
            s.tube_slot = 0;
            self.ifs_save_variable("ifs_tube_blocked", &PyVal::None)?;
        }
        Ok(())
    }

    // IFS._refuse_blocked
    #[optimize(size)]
    pub fn ifs_refuse_blocked(&mut self) -> CResult {
        let s = ifs(self);
        if !s.tube_blocked {
            return Ok(());
        }
        if s.tube_slot != 0 {
            let t = s.tube_slot;
            return Err(cerr(format!(
                "IFS: slot {t}'s filament sits in the tube above the toolhead sensor (an unload or find that did not finish): IFS_FIND_HEAD_SLOT SLOT={t} pulls it back; pulled out by hand: IFS_SET_CHANNEL CHANNEL=0"
            )));
        }
        Err(cerr(
            "IFS: filament from an unknown slot sits in the tube above the toolhead sensor: IFS_FIND_HEAD_SLOT SLOT=n (the slot it is from) pulls it back; pulled out by hand: IFS_SET_CHANNEL CHANNEL=0",
        ))
    }

    // IFS._refill_check_backup: a print loaded chan with auto-refill on
    // and no backup for it: told once per slot and print
    #[optimize(size)]
    pub fn ifs_refill_check_backup(&mut self, chan: i64) -> CResult {
        let in_print = self.ifs_in_print();
        let s = ifs(self);
        if !s.auto_refill || !s.channels().contains(&chan) || s.refill_noticed.contains(&chan) || !in_print {
            return Ok(());
        }
        let present = s.present();
        if !s.refill_candidates(chan, &present).is_empty() {
            return Ok(());
        }
        s.refill_noticed.push(chan);
        let m = &s.materials[(chan - 1) as usize];
        let what: Vec<&str> = [m.mtype.as_deref(), m.color.as_deref()].into_iter().flatten().filter(|x| !x.is_empty()).collect();
        let what = what.join(" ");
        s.refill_notice = format!(
            "Auto-refill: slot {chan}{} has no backup spool. If it runs out, the print pauses for a reload.",
            if what.is_empty() { String::new() } else { format!(" ({what})") }
        );
        let msg = format!("IFS: {}", s.refill_notice);
        self.respond_info(&msg, true);
        Ok(())
    }

    /// print_stats' state now (None without print_stats)
    #[optimize(size)]
    pub fn ifs_print_state(&mut self, eventtime: f64) -> Option<String> {
        match self.get_status("print_stats", eventtime) {
            Some(Ok(PyVal::Dict(d))) => match dict_get(&d, "state") {
                Some(PyVal::Str(s)) => Some(s.clone()),
                _ => None,
            },
            _ => None,
        }
    }

    // IFS._in_print: print_stats says "printing"
    #[optimize(size)]
    pub fn ifs_in_print(&mut self) -> bool {
        let t = self.monotonic();
        self.ifs_print_state(t).as_deref() == Some("printing")
    }

    // IFS._print_holds_printer: printing or paused
    #[optimize(size)]
    pub fn ifs_print_holds_printer(&mut self) -> bool {
        let t = self.monotonic();
        matches!(self.ifs_print_state(t).as_deref(), Some("printing" | "paused"))
    }
}

/// A dict's value by str key (a status dict)
#[optimize(size)]
pub fn status_get<'a>(d: &'a PyVal, key: &str) -> Option<&'a PyVal> {
    match d {
        PyVal::Dict(d) => dict_get(d, key),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[optimize(size)]
    fn mats(m: [(&str, Option<&str>); 4]) -> [Material; 4] {
        m.map(|(t, c)| Material { mtype: Some(t.to_string()), color: c.map(str::to_string), ..Default::default() })
    }

    #[optimize(size)]
    fn backups(materials: &[Material; 4], refill_match: &str, present: &[i64]) -> Vec<Vec<i64>> {
        (1..=4).map(|c| if present.contains(&c) { refill_candidates(materials, 4, refill_match, 40., c, present) } else { Vec::new() }).collect()
    }

    // test_ifs.py 18c's match_case (black #1A1A1A and #000000 are 45 apart)
    #[test]
    #[optimize(size)]
    fn refill_matches() {
        let (black, black2, red) = (Some("#1A1A1A"), Some("#000000"), Some("#FF0000"));
        // "refill match exact: only the same colour code"
        let m = mats([("PLA", black), ("PLA", Some("#FF9800")), ("PLA", black2), ("PLA", black)]);
        assert_eq!(backups(&m, "exact", &[1, 2, 3, 4]), vec![vec![4], vec![], vec![], vec![1]]);
        // "refill match similar: close shades pair up"
        let m = mats([("PLA", black), ("PLA", Some("#FF9800")), ("PLA", Some("#101010")), ("PLA", red)]);
        assert_eq!(backups(&m, "similar", &[1, 2, 3, 4]), vec![vec![3], vec![], vec![1], vec![]]);
        // "refill match any: same material, nearest first; empty slot left out"
        let m = mats([("PLA", black), ("PLA", Some("#FF9800")), ("PETG", red), ("PLA", None)]);
        assert_eq!(backups(&m, "any", &[1, 2, 3]), vec![vec![2], vec![1], vec![], vec![]]);
        // "refill: no colours on either side: material decides"
        let m = mats([("PLA", None), ("PLA", None), ("PLA", red), ("PLA", None)]);
        assert_eq!(refill_candidates(&m, 4, "similar", 40., 1, &[2, 3, 4]), vec![2, 4]);
        // the nearest colour first, then the slot
        let m = mats([("PLA", Some("#202020")), ("PLA", Some("#101010")), ("PLA", Some("#1F1F1F")), ("PLA", Some("#212121"))]);
        assert_eq!(refill_candidates(&m, 4, "similar", 40., 1, &[1, 2, 3, 4]), vec![3, 4, 2]);
        // an untyped slot has none
        let mut m = mats([("PLA", black); 4]);
        m[0].mtype = None;
        assert_eq!(refill_candidates(&m, 4, "any", 40., 1, &[1, 2, 3, 4]), Vec::<i64>::new());
    }
}
