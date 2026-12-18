//! S68ad5x-update-agent's requests (buildroot/package/ad5x-system/init.d),
//! one function per shell function, the same order, texts and files.
//! Request data never reaches a shell: names are checked against fixed
//! lists, programs run by absolute path with argument vectors.

use crate::sys;
use crate::text::*;
use std::fs;
use std::io::Write;
use std::os::unix::fs::PermissionsExt;
use std::process::{Child, Command, Stdio};
use std::time::Duration;

/// The programs the shell agent runs from PATH, here by absolute path
/// (the image's places: ad5x-system.mk, BusyBox)
#[derive(Clone, Copy)]
pub enum Prog {
    Wget,
    Sh,
    Reboot,
    Poweroff,
    Memory,
    Webui,
    Kernel,
    BootRecovery,
    Update,
    Mcu,
}

impl Prog {
    fn path(self) -> &'static str {
        match self {
            Prog::Wget => "/usr/bin/wget",
            Prog::Sh => "/bin/sh",
            Prog::Reboot => "/sbin/reboot",
            Prog::Poweroff => "/sbin/poweroff",
            Prog::Memory => "/usr/sbin/ad5x-memory",
            Prog::Webui => "/usr/sbin/ad5x-webui",
            Prog::Kernel => "/usr/bin/ad5x-kernel",
            Prog::BootRecovery => "/usr/bin/ad5x-boot-recovery",
            Prog::Update => "/usr/bin/ad5x-update",
            Prog::Mcu => "/usr/bin/ad5x-mcu",
        }
    }
}

/// Where a program's output goes
#[derive(Clone, Copy, PartialEq)]
enum Io {
    /// `< /dev/null > /dev/null 2>&1`
    Null,
    /// `>> $LOG 2>&1`
    Log,
    /// `$(... 2>&1)`
    Capture,
    /// `$(... 2>/dev/null)`
    CaptureOut,
}

struct Ran {
    code: i32,
    out: Vec<u8>,
}

/// S68's `exit 0` after a reboot or power-off
pub struct Exit;

pub struct Agent {
    d: String,
    logp: String,
    stage: String,
    lib: String,
    initd: String,
    ifsd: String,
    ifs_status: String,
    ifs_pid: String,
    ifs_optin: String,
    ifs_klipper: String,
    kinit: String,
    ifs_hex: String,
    khost: String,
    wlock: String,
    /// written right before a power-off this runs (power_request), so the
    /// shutdown scripts can tell it from a reboot (the shell's POWEROFF_MARK)
    poweroff_mark: String,
    script: String,
    /// tests only (KILN_AGENT_TEST_PATH, set by the script's "once"):
    /// programs looked up in these folders as the shell does
    test_path: Option<String>,
    no_sleep: bool,
    ifs_child: Option<Child>,
}

const POWER_GRACE: i64 = 600;
const MOONRAKER: &str = "http://127.0.0.1:7125";
/// S68's slot.sh sourcing and started_up: without a readable slot.sh
/// (the platform layer's) no slot, so no boot flag is needed
const STARTED_UP: &str = "SLOT=''; [ -r \"$1/slot.sh\" ] && . \"$1/slot.sh\"; [ -z \"$SLOT\" ] || start_done";
const REFUSE_DURING_IFS: &[&str] = &[
    "kernel-retry",
    "boot-recovery",
    "return-stock",
    "reboot",
    "shutdown",
    "service",
    "install",
    "kiln-host",
];
const IFS_BUSY: &str = "refused: the IFS firmware is being switched, try again in a few minutes";
const NOT_STARTED: &str = "refused: start-up has not finished yet, try again in a minute";
const WRITING: &str = "refused: the recovery OS is being written into slot A, try again in a few minutes";

fn env_or(name: &str, def: &str) -> Result<String, String> {
    match std::env::var_os(name) {
        None => Ok(def.to_string()),
        Some(v) if v.is_empty() => Ok(def.to_string()),
        Some(v) => v.into_string().map_err(|_| format!("{name} is not UTF-8")),
    }
}

fn cat_bytes(parts: &[&[u8]]) -> Vec<u8> {
    parts.concat()
}

impl Agent {
    /// The shell's variables, from the same environment overrides
    pub fn from_env(script: String) -> Result<Agent, String> {
        let data = env_or("AD5X_DATA", "/data")?;
        let lib = env_or("AD5X_LIB", "/usr/lib/ad5x")?;
        let initd = env_or("AD5X_INITD", "/etc/init.d")?;
        let d = format!("{data}/ad5x/kiln-update");
        let logd = format!("{data}/ad5x/kiln-log");
        let ifsd = format!("{data}/ad5x/kiln-status");
        let test_path = match std::env::var_os("KILN_AGENT_TEST_PATH") {
            Some(v) if !v.is_empty() => {
                Some(v.into_string().map_err(|_| "KILN_AGENT_TEST_PATH is not UTF-8".to_string())?)
            }
            _ => None,
        };
        Ok(Agent {
            logp: format!("{logd}/agent.log"),
            stage: format!("{data}/ad5x/kiln-stage"),
            ifs_status: format!("{ifsd}/ifs-firmware"),
            ifs_pid: env_or("AD5X_IFS_PID", "/run/ad5x-ifs-switch.pid")?,
            ifs_optin: format!("{data}/ad5x/ifs-switch.enable"),
            ifs_klipper: format!("{data}/ad5x/ifs-klipper.enable"),
            kinit: format!("{initd}/S61klipper"),
            ifs_hex: format!("{}/ifs.hex", env_or("AD5X_MCU_FW", "/usr/share/ad5x/mcu")?),
            khost: format!("{data}/ad5x/kiln-host.enable"),
            wlock: env_or("AD5X_RECOVERY_WLOCK", "/run/ad5x-recovery-write.pid")?,
            poweroff_mark: env_or("AD5X_POWEROFF_MARK", "/run/ad5x-poweroff")?,
            no_sleep: std::env::var_os("KILN_AGENT_TEST_NOSLEEP").is_some_and(|v| v == "1"),
            d,
            ifsd,
            lib,
            initd,
            script,
            test_path,
            ifs_child: None,
        })
    }

    pub fn log_path(&self) -> String {
        self.logp.clone()
    }

    // ---- the shell's helpers ----

    /// log
    pub fn log(&self, msg: impl AsRef<[u8]>) {
        let mut line = sys::now_stamp().into_bytes();
        line.push(b' ');
        line.extend_from_slice(msg.as_ref());
        line.push(b'\n');
        match sys::append_nofollow(&self.logp) {
            Ok(mut f) => {
                let _ = f.write_all(&line);
            }
            Err(e) => eprintln!("kiln-agent: {}: {}", self.logp, e),
        }
    }

    fn sleep(&self, s: u64) {
        if !self.no_sleep {
            std::thread::sleep(Duration::from_secs(s));
        }
    }

    fn mkdir_stage(&self) -> bool {
        fs::create_dir_all(&self.stage).is_ok()
            && fs::set_permissions(&self.stage, fs::Permissions::from_mode(0o700)).is_ok()
    }

    /// say (ANSWER=status)
    fn say(&self, text: impl AsRef<[u8]>) -> bool {
        self.say_to("status", text.as_ref())
    }

    /// say with ANSWER: renamed into place from $STAGE
    fn say_to(&self, answer: &str, text: &[u8]) -> bool {
        if !self.mkdir_stage() {
            return false;
        }
        let (mut f, t) = match sys::mkstemp(&format!("{}/s.XXXXXX", self.stage)) {
            Ok(x) => x,
            Err(_) => return false,
        };
        let ans = format!("{}/{}", self.d, answer);
        if sys::is_dir(&ans) && !sys::is_link(&ans) {
            drop(f);
            sys::rm_f(&t);
            self.log(format!("no status written: {ans} is a folder"));
            return false;
        }
        sys::rm_f(&ans);
        let mut body = text.to_vec();
        body.push(b'\n');
        let ok = f.write_all(&body).is_ok()
            && f.set_permissions(fs::Permissions::from_mode(0o644)).is_ok();
        drop(f);
        if ok && fs::rename(&t, &ans).is_ok() {
            return true;
        }
        sys::rm_f(&t);
        self.log(format!("no status written: {ans} is not a file"));
        false
    }

    /// stage NAME: $D/NAME moved into a new root-only folder; its path when
    /// it is a plain file there
    fn stage(&self, name: &str) -> Option<String> {
        if !self.mkdir_stage() {
            return None;
        }
        let t = sys::mkdtemp(&format!("{}/r.XXXXXX", self.stage)).ok()?;
        let p = format!("{t}/{name}");
        if fs::rename(format!("{}/{}", self.d, name), &p).is_ok() && sys::plain(&p) {
            return Some(p);
        }
        // an empty folder goes; one with something in it stays in $STAGE
        // (root never removes klipper's folders recursively)
        if sys::is_dir(&p) && !sys::is_link(&p) {
            let _ = fs::remove_dir(&p);
        }
        if !(sys::is_dir(&p) && !sys::is_link(&p)) {
            sys::rm_f(&p);
            let _ = fs::remove_dir(&t);
        }
        None
    }

    /// discard NAME: whatever is at $D/NAME taken out of klipper's folder
    fn discard(&self, name: &str) {
        if let Some(req) = self.stage(name) {
            self.unstage(&req);
        }
    }

    /// unstage
    fn unstage(&self, p: &str) {
        sys::rm_f(p);
        if let Some(i) = p.rfind('/') {
            let _ = fs::remove_dir(&p[..i]);
        }
    }

    /// The staged request's first line (`head -c N | head -n 1`), unstaged
    fn read_line(&self, req: &str, n: usize) -> Vec<u8> {
        let v = sys::read_nofollow(req, n).unwrap_or_default();
        self.unstage(req);
        first_line(&v, n)
    }

    fn prog(&self, p: Prog) -> String {
        let abs = p.path();
        if let Some(tp) = &self.test_path {
            let base = &abs[abs.rfind('/').unwrap() + 1..];
            for dir in tp.split(':').filter(|d| !d.is_empty()) {
                let c = format!("{dir}/{base}");
                if fs::metadata(&c).map(|m| m.is_file() && m.permissions().mode() & 0o111 != 0).unwrap_or(false) {
                    return c;
                }
            }
        }
        abs.to_string()
    }

    /// Run PATH with ARGS (and ENV), stdin /dev/null
    fn run(&self, path: &str, args: &[&str], env: &[(&str, &str)], io: Io) -> Ran {
        let mut cmd = Command::new(path);
        cmd.args(args).stdin(Stdio::null());
        for (k, v) in env {
            cmd.env(k, v);
        }
        let mut reader = None;
        match io {
            Io::Null => {
                cmd.stdout(Stdio::null()).stderr(Stdio::null());
            }
            Io::Log => match sys::append_nofollow(&self.logp) {
                Ok(f) => {
                    let f2 = f.try_clone();
                    cmd.stdout(f);
                    match f2 {
                        Ok(f2) => cmd.stderr(f2),
                        Err(_) => cmd.stderr(Stdio::null()),
                    };
                }
                Err(_) => {
                    cmd.stdout(Stdio::null()).stderr(Stdio::null());
                }
            },
            Io::Capture | Io::CaptureOut => match std::io::pipe() {
                Ok((r, w)) => {
                    if io == Io::Capture {
                        match w.try_clone() {
                            Ok(w2) => cmd.stderr(w2),
                            Err(_) => cmd.stderr(Stdio::null()),
                        };
                    } else {
                        cmd.stderr(Stdio::null());
                    }
                    cmd.stdout(w);
                    reader = Some(r);
                }
                Err(_) => {
                    cmd.stdout(Stdio::null()).stderr(Stdio::null());
                }
            },
        }
        // a missing program is found before the spawn: posix_spawn can't
        // report it under qemu-user (its vfork is a fork there)
        let child = if fs::metadata(path).is_err() {
            Err(std::io::Error::from(std::io::ErrorKind::NotFound))
        } else {
            cmd.spawn()
        };
        // the pipe's write ends close with the Command
        drop(cmd);
        let mut child = match child {
            Ok(c) => c,
            Err(e) => {
                let msg = format!("kiln-agent: {path}: {}\n", if e.kind() == std::io::ErrorKind::NotFound { "not found".to_string() } else { e.to_string() });
                match io {
                    Io::Log => {
                        if let Ok(mut f) = sys::append_nofollow(&self.logp) {
                            let _ = f.write_all(msg.as_bytes());
                        }
                    }
                    Io::Capture => return Ran { code: 127, out: cmdsubst(msg.as_bytes()) },
                    _ => {}
                }
                return Ran { code: 127, out: Vec::new() };
            }
        };
        let mut out = Vec::new();
        if let Some(mut r) = reader {
            use std::io::Read;
            let _ = r.read_to_end(&mut out);
        }
        let code = match child.wait() {
            Ok(st) => {
                use std::os::unix::process::ExitStatusExt;
                st.code().unwrap_or_else(|| 128 + st.signal().unwrap_or(0))
            }
            Err(_) => 127,
        };
        Ran { code, out: cmdsubst(&out) }
    }

    fn runp(&self, p: Prog, args: &[&str], env: &[(&str, &str)], io: Io) -> Ran {
        let path = self.prog(p);
        self.run(&path, args, env, io)
    }

    /// The query of Moonraker the shell does with
    /// `wget -q -T T -O- URL 2>/dev/null | sed -n ... | head -n 1`
    fn moonraker(&self, what: &str, t: &str, key: &[u8], upper: bool) -> Vec<u8> {
        let url = format!("{MOONRAKER}{what}");
        let r = self.runp(Prog::Wget, &["-q", "-T", t, "-O-", &url], &[], Io::CaptureOut);
        json_state(&r.out, key, upper)
    }

    fn print_state(&self) -> Vec<u8> {
        self.moonraker("/printer/objects/query?print_stats=state", "5", b"state", false)
    }

    fn printing(&self) -> bool {
        matches!(self.print_state().as_slice(), b"printing" | b"paused")
    }

    fn idle_state(&self) -> Vec<u8> {
        self.moonraker("/printer/objects/query?idle_timeout=state", "5", b"state", true)
    }

    fn klippy_state(&self) -> Vec<u8> {
        self.moonraker("/server/info", "5", b"klippy_state", false)
    }

    /// busy WHAT: true (and the refusal said) while a print may run
    fn busy(&self, what: &str) -> bool {
        let ks = self.klippy_state();
        match ks.as_slice() {
            b"" => {
                self.log(format!("{what} refused: no answer from Moonraker"));
                self.say("refused: no answer from Moonraker");
                return true;
            }
            b"ready" => {}
            _ => return false,
        }
        let st = self.print_state();
        match st.as_slice() {
            b"standby" | b"complete" | b"cancelled" | b"error" => return false,
            b"printing" | b"paused" => {
                self.log(format!("{what} refused: printing"));
                self.say("refused: a print is running");
            }
            _ => {
                let s: &[u8] = if st.is_empty() { b"no answer" } else { &st };
                self.log(cat_bytes(&[what.as_bytes(), b" refused: print state unknown (", s, b")"]));
                self.say("refused: the print state is unknown, try again");
            }
        }
        true
    }

    /// started_up: lib/slot.sh's own check (SLOT empty, or start_done), run
    /// as a fixed script with the library's folder as its argument
    fn started_up(&self) -> bool {
        let sh = self.prog(Prog::Sh);
        self.run(&sh, &["-c", STARTED_UP, "kiln-agent", &self.lib], &[], Io::Null).code == 0
    }

    /// S68's pid_alive FILE
    fn pid_file_alive(&self, f: &str) -> bool {
        sys::is_file(f) && sys::pid_alive(&cmdsubst(&sys::cat(f, 32)))
    }

    fn writing(&self) -> bool {
        self.pid_file_alive(&self.wlock)
    }

    /// ifs_switching (a pid file left by an ended job, or garbled, removed)
    fn ifs_switching(&self) -> bool {
        if self.pid_file_alive(&self.ifs_pid) {
            return true;
        }
        if sys::exists_or_link(&self.ifs_pid) {
            sys::rm_f(&self.ifs_pid);
        }
        false
    }

    /// ifs_pid PID: written to $IFS_PID.$$ and renamed into place
    fn ifs_pid_write(&self, pid: u32) {
        let t = format!("{}.{}", self.ifs_pid, std::process::id());
        let ok = match sys::create_nofollow(&t, 0o644) {
            Ok(mut f) => writeln!(f, "{pid}").is_ok(),
            Err(_) => false,
        };
        if ok {
            let _ = fs::rename(&t, &self.ifs_pid);
        }
    }

    fn uptime_s(&self) -> Option<i64> {
        let v = sys::cat("/proc/uptime", 256);
        let line = v.split(|&b| b == b'\n').next().unwrap_or(b"");
        let f = line.split(|&b| b == b'.').next().unwrap_or(b"");
        std::str::from_utf8(f).ok()?.parse().ok()
    }

    /// `grep -qx 'state=running' FILE`
    fn ifs_running_recorded(&self) -> bool {
        sys::cat(&self.ifs_status, 1 << 20).split(|&b| b == b'\n').any(|l| l == b"state=running")
    }

    fn mcu_status(&self, args: &[&str]) {
        let mut a = vec!["ifs-status"];
        a.extend_from_slice(args);
        self.runp(Prog::Mcu, &a, &[("IFS_FW_STATUS", &self.ifs_status)], Io::Log);
    }

    fn reboot(&self, p: Prog) -> Exit {
        self.runp(p, &[], &[], Io::Null);
        Exit
    }

    /// The shell's fallback for what this doesn't do itself
    fn step(&self, args: &[&str]) {
        let sh = self.prog(Prog::Sh);
        let mut a = vec![self.script.as_str(), "step"];
        a.extend_from_slice(args);
        self.run(&sh, &a, &[], Io::Null);
    }

    /// The IFS job this started, reaped once it has ended
    pub fn reap(&mut self) {
        if let Some(c) = &mut self.ifs_child {
            if !matches!(c.try_wait(), Ok(None)) {
                self.ifs_child = None;
            }
        }
    }

    // ---- the requests ----

    /// service_request
    fn service_request(&self) {
        let req = match self.stage("service") {
            Some(r) => r,
            None => {
                self.log("ignored a service request that is not a plain file");
                self.say("failed: bad request");
                return;
            }
        };
        let r = self.read_line(&req, 64);
        let sp = r.iter().position(|&b| b == b' ');
        let (act, name): (&[u8], &[u8]) = match sp {
            Some(i) => (&r[..i], &r[i + 1..]),
            None => (&r, &r),
        };
        let sc = match name {
            b"klipper" => "S61klipper",
            b"moonraker" => "S62moonraker",
            b"nginx" => "S63nginx",
            b"ad5x-camera" => "S64ad5x-camera",
            b"helixscreen" => "S70helixscreen",
            _ => "",
        };
        let sc = match (act, name) {
            (b"restart", _) => sc,
            (b"start" | b"stop", b"moonraker" | b"nginx") => "",
            (b"start" | b"stop", _) => sc,
            _ => "",
        };
        if sc.is_empty() {
            self.log("ignored a service request without a known service and action");
            self.say("failed: bad request");
            return;
        }
        // both are names from the lists above now
        let act = std::str::from_utf8(act).unwrap();
        let name = std::str::from_utf8(name).unwrap();
        if self.busy(&format!("{name} {act}")) {
            return;
        }
        let sc = format!("{}/{}", self.initd, sc);
        match name {
            "moonraker" | "nginx" => {
                self.log(format!("restarting {name}"));
                self.say(format!("done: restarting {name}"));
                self.sleep(3);
                self.run(&sc, &["restart"], &[], Io::Log);
            }
            _ => {
                self.log(format!("{act} {name}"));
                if self.run(&sc, &[act], &[], Io::Log).code == 0 {
                    match act {
                        "stop" => self.say(format!("done: stopped {name}")),
                        _ => self.say(format!("done: {act}ed {name}")),
                    };
                } else {
                    self.say(format!("failed: {act} {name}, see {}", self.logp));
                }
            }
        }
    }

    /// memory_request
    fn memory_request(&self) {
        let req = match self.stage("memory-mode") {
            Some(r) => r,
            None => {
                self.log("ignored a memory mode request that is not a plain file");
                self.say("failed: bad request");
                return;
            }
        };
        let r = match self.read_line(&req, 64).as_slice() {
            b"on" => "on",
            b"off" => "off",
            _ => {
                self.log("ignored a memory mode request without on or off");
                self.say("failed: bad request");
                return;
            }
        };
        let ran = self.runp(Prog::Memory, &["extended", r], &[], Io::Capture);
        if ran.code == 0 {
            self.log(cat_bytes(&[format!("extended memory {r}: ").as_bytes(), &ran.out]));
            let d = last_done(&ran.out);
            if d.is_empty() {
                self.say(format!("done: extended memory {r}, takes effect at the next start"));
            } else {
                self.say(cat_bytes(&[b"done: ", &d]));
            }
            return;
        }
        let out = one_line(&ran.out);
        let shown: &[u8] = if out.is_empty() { b"no output" } else { &out };
        self.log(cat_bytes(&[format!("extended memory {r} failed: ").as_bytes(), shown]));
        if contains(&out, b"refused: this printer has 256 MiB") {
            self.say("refused: this printer has 256 MiB");
        } else if contains(&out, b"refused: ") {
            self.say(cat_bytes(&[b"refused: ", after_last(&out, b"refused: ")]));
        } else {
            self.say(cat_bytes(&[format!("failed: ad5x-memory extended {r}: ").as_bytes(), shown]));
        }
    }

    /// webui_request
    fn webui_request(&self) {
        let req = match self.stage("webui") {
            Some(r) => r,
            None => {
                self.log("ignored a web interface request that is not a plain file");
                self.say("failed: bad request");
                return;
            }
        };
        let r = match self.read_line(&req, 64).as_slice() {
            b"fluidd" => "fluidd",
            b"mainsail" => "mainsail",
            _ => {
                self.log("ignored a web interface request without fluidd or mainsail");
                self.say("failed: bad request");
                return;
            }
        };
        let ran = self.runp(Prog::Webui, &["--no-sync", r], &[], Io::Capture);
        let out = webui_line(&ran.out);
        let shown: &[u8] = if out.is_empty() { b"no output" } else { &out };
        self.log(cat_bytes(&[format!("web interface {r}: ").as_bytes(), shown]));
        if out.starts_with(b"done:") || out.starts_with(b"refused:") || out.starts_with(b"failed:") {
            self.say(&out);
        } else {
            self.say(cat_bytes(&[format!("failed: ad5x-webui {r}: ").as_bytes(), shown]));
        }
    }

    /// kiln_host_request
    fn kiln_host_request(&self) {
        let req = match self.stage("kiln-host") {
            Some(r) => r,
            None => {
                self.log("ignored a kiln-host request that is not a plain file");
                self.say("failed: bad request");
                return;
            }
        };
        let r = match self.read_line(&req, 64).as_slice() {
            b"on" => "on",
            b"off" => "off",
            _ => {
                self.log("ignored a kiln-host request without on or off");
                self.say("failed: bad request");
                return;
            }
        };
        if self.busy(&format!("kiln-host {r}")) {
            return;
        }
        if self.idle_state() == b"Printing" {
            self.log(format!("kiln-host {r} refused: the printer is busy (idle_timeout Printing)"));
            self.say("refused: the printer is busy, try again when it is idle");
            return;
        }
        let kh = &self.khost;
        let off = format!("{kh}.off");
        let exists = |p: &str| fs::metadata(p).is_ok();
        let ok = if r == "on" {
            if !exists(kh) && sys::is_file(&off) {
                self.rename_logged(&off, kh);
            } else if !exists(kh) {
                // never through a link (the shell's redirection follows one)
                let _ = sys::create_nofollow(kh, 0o644);
            }
            sys::is_file(kh)
        } else {
            if exists(kh) {
                self.rename_logged(kh, &off);
            }
            // neither file: an empty .off, the owner's off over the
            // device's default (the shell's `printf '' > $KHOST.off`, its
            // error dropped); a new file only, never through a link
            if !exists(&off) && !exists(kh) {
                let _ = sys::create_new_nofollow(&off, 0o644);
            }
            !exists(kh) && sys::is_file(&off)
        };
        if !ok {
            self.log(format!("kiln-host {r} failed: {kh} could not be changed"));
            self.say(format!("failed: the kiln-host switch ({kh}) could not be changed"));
            return;
        }
        self.log(format!("kiln-host switched {r}; restarting Klipper"));
        self.say(format!("done: kiln-host switched {r}, Klipper restarts"));
        self.sleep(2);
        if self.run(&self.kinit, &["restart"], &[], Io::Log).code != 0 {
            self.log(format!("kiln-host {r}: S61klipper restart failed"));
        }
    }

    /// `mv -T -f A B 2>> $LOG`: a rename; its error in the log as
    /// BusyBox's mv says it
    fn rename_logged(&self, a: &str, b: &str) {
        if let Err(e) = fs::rename(a, b) {
            if let Ok(mut f) = sys::append_nofollow(&self.logp) {
                let msg = e.to_string();
                let msg = msg.split(" (os error").next().unwrap_or(&msg);
                let _ = writeln!(f, "mv: can't rename '{a}': {msg}");
            }
        }
    }

    /// ifs_request
    fn ifs_request(&mut self) {
        let req = match self.stage("ifs-firmware") {
            Some(r) => r,
            None => {
                self.log("ignored an IFS firmware request that is not a plain file");
                self.say("failed: bad request");
                return;
            }
        };
        let t = match self.read_line(&req, 64).as_slice() {
            b"stock" => "stock",
            b"klipper" => "klipper",
            _ => {
                self.log("ignored an IFS firmware request without stock or klipper");
                self.say("failed: bad request");
                return;
            }
        };
        if self.ifs_switching() {
            self.log(format!("IFS firmware {t} refused: a switch is running"));
            self.say(IFS_BUSY);
            return;
        }
        if t == "klipper" && !(sys::is_file(&self.ifs_optin) || sys::is_file(&self.ifs_klipper)) {
            self.log("IFS firmware klipper refused: the owner hasn't turned the switch on");
            self.say(format!(
                "refused: the IFS firmware switch is off (the owner turns it on over SSH: touch {})",
                self.ifs_optin
            ));
            return;
        }
        if t == "klipper" && !sys::is_file(&self.ifs_hex) {
            self.log(format!("IFS firmware klipper refused: no {}", self.ifs_hex));
            self.say("refused: this image has no Klipper firmware for the IFS");
            return;
        }
        if self.busy(&format!("IFS firmware {t}")) {
            return;
        }
        if self.idle_state() == b"Printing" {
            self.log(format!("IFS firmware {t} refused: the printer is busy (idle_timeout Printing)"));
            self.say("refused: the printer is busy, try again when it is idle");
            return;
        }
        if fs::create_dir_all(&self.ifsd).is_ok() {
            let _ = fs::set_permissions(&self.ifsd, fs::Permissions::from_mode(0o755));
        }
        let target = format!("target={t}");
        self.mcu_status(&[&target, "state=running", "phase=stopping", "reason=", "message=", "version="]);
        self.log(format!("IFS firmware: switching to {t}"));
        self.say(format!("done: switching the IFS to {t} firmware"));
        // the job stays the shell's: "S68ad5x-update-agent ifs-job TARGET",
        // a process of its own that this loop's end doesn't stop
        let sh = self.prog(Prog::Sh);
        let mut cmd = Command::new(&sh);
        cmd.args([self.script.as_str(), "ifs-job", t]).stdin(Stdio::null());
        match sys::append_nofollow(&self.logp) {
            Ok(f) => {
                if let Ok(f2) = f.try_clone() {
                    cmd.stderr(f2);
                }
                cmd.stdout(f);
            }
            Err(_) => {
                cmd.stdout(Stdio::null()).stderr(Stdio::null());
            }
        }
        match cmd.spawn() {
            Ok(c) => {
                self.ifs_pid_write(c.id());
                self.ifs_child = Some(c);
            }
            Err(e) => self.log(format!("kiln-agent: {sh}: {e}")),
        }
    }

    /// ifs_refuse_others
    fn ifs_refuse_others(&self) {
        for r in REFUSE_DURING_IFS {
            let p = format!("{}/{}", self.d, r);
            if sys::exists_or_link(&p) {
                self.discard(r);
                self.log(format!("{r} refused: the IFS firmware is being switched"));
                self.say(IFS_BUSY);
            }
        }
        let p = format!("{}/plugin-request", self.d);
        if sys::exists_or_link(&p) {
            self.discard("plugin-request");
            self.log("plugin request refused: the IFS firmware is being switched");
            self.say_to("plugin-status", IFS_BUSY.as_bytes());
        }
    }

    /// power_request reboot|shutdown
    fn power_request(&self, what: &str) -> Option<Exit> {
        let (cmd, ans) = if what == "shutdown" { (Prog::Poweroff, "shutting down") } else { (Prog::Reboot, "rebooting") };
        if self.busy(what) {
            return None;
        }
        if self.writing() {
            self.log(format!("{what} refused: the recovery OS is being written"));
            self.say(WRITING);
        } else if !self.started_up() && self.uptime_s().is_some_and(|u| u < POWER_GRACE) {
            self.log(format!("{what} refused: start-up not finished"));
            self.say(NOT_STARTED);
        } else {
            if !self.started_up() {
                self.log(format!("{what}: start-up not finished after {POWER_GRACE} s, going ahead"));
            }
            self.log(format!("{what}: {ans}"));
            self.say(ans);
            if what == "shutdown" {
                // the shell's ": > $POWEROFF_MARK": follows a link, truncates,
                // the umask's mode; a failure doesn't stop the power-off
                let _ = std::fs::File::create(&self.poweroff_mark);
            }
            sys::sync();
            self.sleep(2);
            return Some(self.reboot(cmd));
        }
        None
    }

    /// kernel-retry, boot-recovery and return-stock: a program, then a
    /// reboot. LABEL is the log's name, ARGS the program's, PFX the prefix
    /// removed from a refusal (none: "failed: OUT")
    fn reboot_request(&self, name: &str, label: &str, p: Prog, args: &[&str], refusal: bool) -> Option<Exit> {
        let f = format!("{}/{}", self.d, name);
        if !sys::is_file(&f) {
            return None;
        }
        sys::rm_f(&f);
        if self.busy(label) {
            return None;
        }
        if !self.started_up() {
            self.log(format!("{label} refused: start-up not finished"));
            self.say(NOT_STARTED);
            return None;
        }
        let ran = self.runp(p, args, &[], Io::Capture);
        if ran.code == 0 {
            self.log(cat_bytes(&[label.as_bytes(), b": ", &ran.out, b"; rebooting"]));
            self.say("rebooting");
            sys::sync();
            self.sleep(2);
            return Some(self.reboot(Prog::Reboot));
        }
        if refusal {
            self.log(cat_bytes(&[label.as_bytes(), b" refused: ", &ran.out]));
            self.say(cat_bytes(&[b"refused: ", strip_prefix(&ran.out, b"ad5x-boot-recovery: ")]));
        } else {
            self.log(cat_bytes(&[label.as_bytes(), b" failed: ", &ran.out]));
            self.say(cat_bytes(&[b"failed: ", &ran.out]));
        }
        None
    }

    /// install_request
    fn install_request(&self) -> Option<Exit> {
        let req = match self.stage("install") {
            Some(r) => r,
            None => {
                self.log("ignored an install request that is not a plain file");
                self.say("failed: bad request");
                return None;
            }
        };
        let v = sys::read_nofollow(&req, 512).unwrap_or_default();
        self.unstage(&req);
        let r = cmdsubst(&v);
        let mut f = line_n(&r, 1);
        let sum = line_n(&r, 2);
        let zip = glob_ps(&f, b"kiln-os-", b"-update.zip");
        let app = glob_ps(&f, b"klipper-", b".tar.gz") || glob_ps(&f, b"moonraker-", b".tar.gz");
        if !zip && !app {
            f.clear();
        }
        if !good_name(&f) || !good_sum(&sum) {
            self.log("ignored an install request without an update's file name and sha256");
            self.say("failed: bad request");
            return None;
        }
        // checked: ASCII letters, digits and . _ + - only
        let f = String::from_utf8(f).unwrap();
        let sum = String::from_utf8(sum).unwrap();
        if app {
            // a daily package: unpacked and checked by the shell's install_app
            self.step(&["install-app", &f, &sum]);
            return None;
        }
        if self.busy(&f) {
        } else if !self.started_up() {
            self.log(format!("{f} refused: start-up not finished"));
            self.say(NOT_STARTED);
        } else if self.writing() {
            self.log(format!("{f} refused: the recovery OS is being written"));
            self.say(WRITING);
        } else {
            let pkg = match self.stage(&f) {
                Some(p) => p,
                None => {
                    self.log(format!("{f}: missing or not a plain file"));
                    self.say("failed: the download is missing or not a plain file");
                    return None;
                }
            };
            self.log(format!("staging {f}"));
            let urc = self.runp(Prog::Update, &["--no-wait", &pkg, &sum], &[], Io::Log).code;
            self.unstage(&pkg);
            match urc {
                0 => {
                    self.log("staged, rebooting");
                    self.say("rebooting");
                    sys::sync();
                    self.sleep(2);
                    return Some(self.reboot(Prog::Reboot));
                }
                3 => {
                    self.log(format!("{f} refused: the recovery OS is being written"));
                    self.say(WRITING);
                }
                4 => {
                    let why = self.log_last_line();
                    let why = strip_prefix(&why, b"ad5x-update: ");
                    self.log(cat_bytes(&[f.as_bytes(), b" refused: ", why]));
                    self.say(cat_bytes(&[b"refused: ", why]));
                }
                _ => {
                    self.log("ad5x-update failed");
                    self.say(format!("failed: ad5x-update, see {}", self.logp));
                }
            }
        }
        None
    }

    /// `tail -n 1 $LOG` (as `$(...)`)
    fn log_last_line(&self) -> Vec<u8> {
        use std::io::{Read, Seek, SeekFrom};
        let mut f = match fs::File::open(&self.logp) {
            Ok(f) => f,
            Err(_) => return Vec::new(),
        };
        let len = f.metadata().map(|m| m.len()).unwrap_or(0);
        let start = len.saturating_sub(65536);
        let _ = f.seek(SeekFrom::Start(start));
        let mut v = Vec::new();
        let _ = f.read_to_end(&mut v);
        if v.last() == Some(&b'\n') {
            v.pop();
        }
        let i = v.iter().rposition(|&b| b == b'\n').map(|i| i + 1).unwrap_or(0);
        cmdsubst(&v[i..])
    }

    /// agent_once: one round, the shell's order
    pub fn agent_once(&mut self) -> Option<Exit> {
        let d = self.d.clone();
        let at = |n: &str| format!("{d}/{n}");
        if sys::exists_or_link(&at("ifs-firmware")) {
            self.ifs_request();
        }
        if self.ifs_switching() {
            self.ifs_refuse_others();
        } else if self.ifs_running_recorded() {
            // the job ended without its result (killed)
            self.log("IFS firmware: the switch stopped without a result");
            let msg = format!("message=the switch stopped without a result, see {}", self.logp);
            self.mcu_status(&["state=failed", "phase=", "reason=failed", &msg]);
        }
        let rm = at("restart-moonraker");
        if sys::is_file(&rm) {
            sys::rm_f(&rm);
            if self.printing() {
                self.log("Moonraker restart for plugins refused: printing");
            } else {
                self.log("restarting Moonraker (plugins changed)");
                // the shell's fixed path here (not AD5X_INITD)
                self.run("/etc/init.d/S62moonraker", &["restart"], &[], Io::Log);
            }
        }
        if let Some(e) = self.reboot_request("kernel-retry", "kernel retry", Prog::Kernel, &["retry"], false) {
            return Some(e);
        }
        if let Some(e) =
            self.reboot_request("boot-recovery", "boot into recovery", Prog::BootRecovery, &["--no-reboot"], true)
        {
            return Some(e);
        }
        if let Some(e) = self.reboot_request(
            "return-stock",
            "return to Flashforge firmware",
            Prog::BootRecovery,
            &["--no-reboot", "--return-stock"],
            true,
        ) {
            return Some(e);
        }
        // before a reboot or shutdown asked at the same time
        if sys::exists_or_link(&at("memory-mode")) {
            self.memory_request();
        }
        if sys::exists_or_link(&at("webui")) {
            self.webui_request();
        }
        if sys::exists_or_link(&at("kiln-host")) {
            self.kiln_host_request();
        }
        for p in ["reboot", "shutdown"] {
            let f = at(p);
            if sys::exists_or_link(&f) {
                // a plain file only; a folder, link or FIFO is taken away
                // and answered, never a reboot or power-off
                match self.stage(p) {
                    Some(req) => {
                        self.unstage(&req);
                        if let Some(e) = self.power_request(p) {
                            return Some(e);
                        }
                    }
                    None => {
                        self.log(format!("ignored a {p} request that is not a plain file"));
                        self.say("failed: bad request");
                    }
                }
            }
        }
        if sys::exists_or_link(&at("service")) {
            self.service_request();
        }
        if sys::exists_or_link(&at("install")) {
            if let Some(e) = self.install_request() {
                return Some(e);
            }
        }
        if sys::exists_or_link(&at("plugin-request")) {
            // the plugins' root scripts stay the shell's (lib/plugin-root.sh)
            self.step(&["plugin-request"]);
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tmpdir(tag: &str) -> String {
        let base = std::env::temp_dir().join(format!("kiln-agent-ut-{tag}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&base);
        fs::create_dir_all(&base).unwrap();
        base.to_str().unwrap().to_string()
    }

    fn started(lib: &str) -> bool {
        let r = Command::new("/bin/sh")
            .args(["-c", STARTED_UP, "kiln-agent", lib])
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .status()
            .unwrap();
        r.success()
    }

    // S68: no slot.sh (5a58e6a2) means no slot, so started up
    #[test]
    fn started_up_without_slot_sh() {
        let d = tmpdir("noslot");
        assert!(started(&d));
        fs::write(format!("{d}/slot.sh"), "SLOT=B; start_done() { return 1; }\n").unwrap();
        assert!(!started(&d));
        fs::write(format!("{d}/slot.sh"), "SLOT=B; start_done() { return 0; }\n").unwrap();
        assert!(started(&d));
        fs::write(format!("{d}/slot.sh"), "SLOT=; start_done() { return 1; }\n").unwrap();
        assert!(started(&d));
        let _ = fs::remove_dir_all(&d);
    }

    // the empty kiln-host.enable.off: new only, 0644 under S68's umask,
    // never through a link
    #[test]
    fn create_new_nofollow_rules() {
        let d = tmpdir("excl");
        let p = format!("{d}/kiln-host.enable.off");
        let old = sys_umask(0o022);
        assert!(sys::create_new_nofollow(&p, 0o644).is_ok());
        sys_umask(old);
        let m = fs::symlink_metadata(&p).unwrap();
        assert!(m.is_file() && m.len() == 0 && m.permissions().mode() & 0o777 == 0o644);
        assert!(sys::create_new_nofollow(&p, 0o644).is_err());
        fs::remove_file(&p).unwrap();
        std::os::unix::fs::symlink(format!("{d}/target"), &p).unwrap();
        assert!(sys::create_new_nofollow(&p, 0o644).is_err());
        assert!(fs::metadata(format!("{d}/target")).is_err());
        let _ = fs::remove_dir_all(&d);
    }

    fn sys_umask(m: u32) -> u32 {
        unsafe { libc::umask(m as libc::mode_t) as u32 }
    }
}
