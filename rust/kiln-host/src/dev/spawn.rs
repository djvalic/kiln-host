//! The processes Kiln's extras start (stage 7): ad5x_sound.py's player
//! (`subprocess.Popen([player, ...], stdin/stdout/stderr DEVNULL,
//! close_fds=True)`, then poll, terminate, wait(.5), kill) and
//! ad5x_plugins.py's git jobs (`Popen(argv, stdin=DEVNULL, stdout=PIPE,
//! stderr=STDOUT, env=env, start_new_session=True)`, poll, os.killpg,
//! wait, stdout.read(); and `subprocess.run(..., timeout=)`).
//! DEVNULL is Popen's: /dev/null opened O_RDWR before the program is
//! looked up, its error naming /dev/null (std's Stdio::null opened it
//! inside spawn, and its error was logged as the program's).
//!
//! A `Child` is a real process or a script (the live replay's: a
//! `Spawner` set with `set_spawner` answers each spawn it serves).
//!
//! Real processes go through std's `Command`, which uses posix_spawn
//! (glibc: clone with CLONE_VM | CLONE_VFORK) and not fork when nothing
//! forces fork: no `pre_exec` closure, no uid/gid/groups, and a program
//! given as a path when the environment is replaced (std falls back to
//! fork when the env has PATH and the program is a bare name). So the
//! program is looked up here first, in the PATH of the environment the
//! child gets (Python's `os.get_exec_path(env)`). A fork from klippy with
//! mlockall on would copy-on-write fault the locked pages; posix_spawn
//! doesn't. `start_new_session` is std's `setsid`, which glibc's
//! posix_spawn does with POSIX_SPAWN_SETSID (glibc 2.26 on; the image has
//! 2.4x). tools: rust/kiln-host/check-spawn.sh shows the clone flags
//! (strace on x86-64, qemu's -strace for the MIPS build).

use std::cell::RefCell;
use std::ffi::OsString;
use std::io::{self, Read};
use std::os::unix::process::{CommandExt, ExitStatusExt};
use std::process::{Command, Stdio};

/// Where a child's stdout or stderr goes
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Out {
    /// subprocess.DEVNULL
    Null,
    /// subprocess.PIPE (stdout only)
    Pipe,
    /// subprocess.STDOUT (stderr only: into stdout's pipe)
    Stdout,
}

/// A Popen call's arguments (stdin is always DEVNULL in Kiln's extras)
#[derive(Clone, Debug)]
pub struct Spec {
    pub argv: Vec<String>,
    /// env=: the child's whole environment (None: klippy's own)
    pub env: Option<Vec<(String, String)>>,
    pub stdout: Out,
    pub stderr: Out,
    /// start_new_session=True
    pub new_session: bool,
}

impl Spec {
    /// Popen(argv) with everything to DEVNULL (ad5x_sound)
    #[optimize(size)]
    pub fn quiet(argv: Vec<String>) -> Spec {
        Spec { argv, env: None, stdout: Out::Null, stderr: Out::Null, new_session: false }
    }
}

/// A scripted child (the live replay's process model)
pub trait ChildScript {
    fn pid(&self) -> u32;
    /// Popen.poll(): the returncode once it ended
    fn poll(&mut self) -> Option<i32>;
    /// a signal to the child (terminate, kill) or its group (killpg)
    fn signal(&mut self, sig: i32, group: bool);
    /// Popen.wait(timeout): None when it is still running after timeout
    fn wait(&mut self, timeout: Option<f64>) -> Option<i32>;
    /// stdout.read() (stdout=PIPE)
    fn read_output(&mut self) -> Vec<u8>;
}

/// The live replay's spawner: Some for the spawns it serves
pub type Spawner = Box<dyn Fn(&Spec) -> Option<io::Result<Box<dyn ChildScript>>>>;

thread_local! {
    static SPAWNER: RefCell<Option<Spawner>> = const { RefCell::new(None) };
}

#[optimize(size)]
pub fn set_spawner(f: Option<Spawner>) {
    SPAWNER.with(|s| *s.borrow_mut() = f);
}

pub enum Child {
    /// `out`: the read end of stdout's pipe (stdout=PIPE)
    Real { child: std::process::Child, out: Option<io::PipeReader>, returncode: Option<i32> },
    Scripted(Box<dyn ChildScript>),
}

/// Popen.returncode of an exit status: the code, or -signal
#[optimize(size)]
fn exit_code(st: std::process::ExitStatus) -> i32 {
    match st.code() {
        Some(c) => c,
        None => -st.signal().unwrap_or(0),
    }
}

/// os.get_exec_path(env): the PATH entries (Python's os.defpath when
/// there is no PATH)
#[optimize(size)]
fn exec_path(env: Option<&[(String, String)]>) -> Vec<String> {
    let path = match env {
        Some(e) => e.iter().rev().find(|(k, _)| k == "PATH").map(|(_, v)| v.clone()),
        None => std::env::var("PATH").ok(),
    };
    path.unwrap_or_else(|| "/bin:/usr/bin".into()).split(':').map(str::to_string).collect()
}

/// The program Popen would exec: argv[0] as it is when it has a '/' (if
/// it can be executed), else the first PATH entry where it is an executable file. Python
/// tries execve on each entry and keeps the first error that is not
/// ENOENT/ENOTDIR; here the same through access(2).
#[optimize(size)]
pub fn resolve(program: &str, env: Option<&[(String, String)]>) -> io::Result<String> {
    if program.contains('/') {
        // execve's ENOENT / EACCES here, not from posix_spawn: qemu-user
        // runs posix_spawn's CLONE_VM | CLONE_VFORK as a fork, so the
        // child's exec error never reaches the parent there
        let c = std::ffi::CString::new(program).map_err(|_| io::Error::from_raw_os_error(libc::ENOENT))?;
        // SAFETY: access(2) on a C string
        if unsafe { libc::access(c.as_ptr(), libc::X_OK) } != 0 {
            return Err(io::Error::last_os_error());
        }
        return Ok(program.to_string());
    }
    let mut first_err: Option<io::Error> = None;
    for dir in exec_path(env) {
        let dir = if dir.is_empty() { ".".to_string() } else { dir };
        let full = format!("{dir}/{program}");
        let Ok(c) = std::ffi::CString::new(full.clone()) else { continue };
        let is_file = std::fs::metadata(&full).map(|m| m.is_file()).unwrap_or(false);
        // SAFETY: access(2) on a C string
        if is_file && unsafe { libc::access(c.as_ptr(), libc::X_OK) } == 0 {
            return Ok(full);
        }
        if is_file && first_err.is_none() {
            first_err = Some(io::Error::from_raw_os_error(libc::EACCES));
        }
    }
    Err(first_err.unwrap_or_else(|| io::Error::from_raw_os_error(libc::ENOENT)))
}

/// An OSError about another file than the program: Popen's
/// `os.open(os.devnull, os.O_RDWR)` for stdin/stdout/stderr=DEVNULL
/// ("[Errno 13] Permission denied: '/dev/null'")
#[derive(Debug)]
struct FileError {
    errno: i32,
    filename: String,
}

impl std::fmt::Display for FileError {
    #[optimize(size)]
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&kiln_serial::sys::py_oserror(&io::Error::from_raw_os_error(self.errno), &self.filename))
    }
}

impl std::error::Error for FileError {}

/// str() of the OSError Popen raises: for a program it can't run "[Errno
/// 2] No such file or directory: 'git'", for /dev/null its own name
#[optimize(size)]
pub fn py_error(e: &io::Error, program: &str) -> String {
    if let Some(fe) = e.get_ref().and_then(|x| x.downcast_ref::<FileError>()) {
        return fe.to_string();
    }
    kiln_serial::sys::py_oserror(e, program)
}

/// os.devnull (a test points it elsewhere)
#[optimize(size)]
fn devnull_path() -> String {
    DEVNULL.with(|d| d.borrow().clone()).unwrap_or_else(|| "/dev/null".into())
}

thread_local! {
    static DEVNULL: RefCell<Option<String>> = const { RefCell::new(None) };
}

/// Popen._get_devnull: os.open(os.devnull, os.O_RDWR), once per Popen,
/// before the program is looked up and run (subprocess._get_handles comes
/// before _execute_child); its error names /dev/null
#[optimize(size)]
fn open_devnull() -> io::Result<std::fs::File> {
    let path = devnull_path();
    std::fs::OpenOptions::new().read(true).write(true).open(&path).map_err(|e| match e.raw_os_error() {
        Some(errno) => io::Error::new(e.kind(), FileError { errno, filename: path }),
        None => e,
    })
}

/// subprocess.Popen(spec.argv, stdin=DEVNULL, ...)
#[optimize(size)]
pub fn spawn(spec: &Spec) -> io::Result<Child> {
    spawn_stdin(spec, false).map(|(c, _)| c)
}

/// Popen with stdin=PIPE when `pipe` (subprocess.run's input=): the
/// write end of the child's stdin (None for a scripted child)
#[optimize(size)]
fn spawn_stdin(spec: &Spec, pipe: bool) -> io::Result<(Child, Option<std::process::ChildStdin>)> {
    if let Some(r) = SPAWNER.with(|s| s.borrow().as_ref().and_then(|f| f(spec))) {
        return r.map(|c| (Child::Scripted(c), None));
    }
    // stdin is DEVNULL unless piped; stdout/stderr DEVNULL as asked
    let null = if !pipe || spec.stdout == Out::Null || spec.stderr == Out::Null { Some(open_devnull()?) } else { None };
    let program = resolve(&spec.argv[0], spec.env.as_deref())?;
    let mut cmd = Command::new(&program);
    let null_stdio = || -> io::Result<Stdio> { Ok(Stdio::from(null.as_ref().expect("devnull").try_clone()?)) };
    // argv[0] as given (Python's args[0])
    cmd.arg0(&spec.argv[0]).args(&spec.argv[1..]).stdin(if pipe { Stdio::piped() } else { null_stdio()? });
    if let Some(env) = &spec.env {
        cmd.env_clear().envs(env.iter().map(|(k, v)| (OsString::from(k), OsString::from(v))));
    }
    let mut out = None;
    if spec.stdout == Out::Pipe {
        // one pipe for both when stderr=STDOUT (the child's 1 and 2)
        let (r, w) = io::pipe()?;
        let e = if spec.stderr == Out::Stdout { Stdio::from(w.try_clone()?) } else { null_stdio()? };
        cmd.stdout(w).stderr(e);
        out = Some(r);
    } else {
        // Out::Stdout without a stdout pipe is not a Popen form; DEVNULL
        cmd.stdout(null_stdio()?).stderr(null_stdio()?);
    }
    let child = spawn_cmd(&mut cmd, spec.new_session);
    // the parent's write ends close with cmd: EOF once the child ends
    drop(cmd);
    let mut child = child?;
    let stdin = child.stdin.take();
    Ok((Child::Real { child, out, returncode: None }, stdin))
}

#[optimize(size)]
fn spawn_cmd(cmd: &mut Command, new_session: bool) -> io::Result<std::process::Child> {
    if new_session {
        cmd.setsid(true);
    }
    cmd.spawn()
}


impl Child {
    /// Popen.pid
    #[optimize(size)]
    pub fn pid(&self) -> u32 {
        match self {
            Child::Real { child, .. } => child.id(),
            Child::Scripted(s) => s.pid(),
        }
    }

    /// Popen.poll()
    #[optimize(size)]
    pub fn poll(&mut self) -> Option<i32> {
        match self {
            Child::Real { child, returncode, .. } => {
                if returncode.is_none()
                    && let Ok(Some(st)) = child.try_wait()
                {
                    *returncode = Some(exit_code(st));
                }
                *returncode
            }
            Child::Scripted(s) => s.poll(),
        }
    }

    #[optimize(size)]
    fn signal(&mut self, sig: i32, group: bool) -> io::Result<()> {
        match self {
            Child::Real { child, returncode, .. } => {
                if returncode.is_some() {
                    // Popen.send_signal: nothing once the returncode is known
                    return Ok(());
                }
                let pid = child.id() as libc::pid_t;
                // SAFETY: kill(2) / killpg(2) on our child's pid
                let r = unsafe { if group { libc::killpg(pid, sig) } else { libc::kill(pid, sig) } };
                if r != 0 { Err(io::Error::last_os_error()) } else { Ok(()) }
            }
            Child::Scripted(s) => {
                s.signal(sig, group);
                Ok(())
            }
        }
    }

    /// Popen.terminate() (SIGTERM)
    #[optimize(size)]
    pub fn terminate(&mut self) -> io::Result<()> {
        self.signal(libc::SIGTERM, false)
    }

    /// Popen.kill() (SIGKILL)
    #[optimize(size)]
    pub fn kill(&mut self) -> io::Result<()> {
        self.signal(libc::SIGKILL, false)
    }

    /// os.killpg(proc.pid, sig)
    #[optimize(size)]
    pub fn killpg(&mut self, sig: i32) -> io::Result<()> {
        self.signal(sig, true)
    }

    /// Popen.wait(timeout): None is subprocess.TimeoutExpired. Python
    /// polls with sleeps of 0.5 ms doubling up to 50 ms; so does this.
    #[optimize(size)]
    pub fn wait_timeout(&mut self, timeout: f64) -> Option<i32> {
        if let Child::Scripted(s) = self {
            return s.wait(Some(timeout));
        }
        let end = std::time::Instant::now() + std::time::Duration::from_secs_f64(timeout);
        let mut delay = 0.0005f64;
        loop {
            if let Some(rc) = self.poll() {
                return Some(rc);
            }
            let now = std::time::Instant::now();
            if now >= end {
                return None;
            }
            let remaining = (end - now).as_secs_f64();
            delay = (delay * 2.).min(remaining).min(0.05);
            std::thread::sleep(std::time::Duration::from_secs_f64(delay));
        }
    }

    /// Popen.wait()
    #[optimize(size)]
    pub fn wait(&mut self) -> i32 {
        match self {
            Child::Real { child, returncode, .. } => {
                if let Some(rc) = *returncode {
                    return rc;
                }
                let rc = child.wait().map(exit_code).unwrap_or(-1);
                *returncode = Some(rc);
                rc
            }
            Child::Scripted(s) => s.wait(None).unwrap_or(-1),
        }
    }

    /// proc.stdout.read(): everything until EOF (stdout=PIPE)
    #[optimize(size)]
    pub fn read_output(&mut self) -> Vec<u8> {
        match self {
            Child::Real { out, .. } => {
                let mut data = Vec::new();
                if let Some(r) = out.as_mut() {
                    let _ = r.read_to_end(&mut data);
                }
                data
            }
            Child::Scripted(s) => s.read_output(),
        }
    }
}

/// subprocess.run(argv, stdout=PIPE, ..., timeout=): (returncode, stdout);
/// Err(TimedOut) is subprocess.TimeoutExpired (the child killed, as run
/// does).
#[optimize(size)]
pub fn run(spec: &Spec, timeout: f64) -> io::Result<(i32, Vec<u8>)> {
    run_input(spec, timeout, None)
}

/// subprocess.run(..., input=data): stdin a pipe the data is written to
/// (from a thread, then closed, as communicate does), else DEVNULL
/// (ad5x_plugins.py read_gitmodules: `git config -f -` reads stdin)
#[optimize(size)]
pub fn run_input(spec: &Spec, timeout: f64, input: Option<&[u8]>) -> io::Result<(i32, Vec<u8>)> {
    let (mut c, stdin) = spawn_stdin(spec, input.is_some())?;
    let writer = match (stdin, input) {
        (Some(mut w), Some(data)) => {
            let data = data.to_vec();
            Some(std::thread::spawn(move || {
                use std::io::Write;
                // a child that exits without reading: EPIPE, as
                // communicate ignores BrokenPipeError
                let _ = w.write_all(&data);
            }))
        }
        _ => None,
    };
    // read while it runs (a full pipe would block the child)
    let (tx, rx) = std::sync::mpsc::channel();
    let reader = match &mut c {
        Child::Real { out, .. } => {
            let r = out.take();
            Some(std::thread::spawn(move || {
                let mut data = Vec::new();
                if let Some(mut r) = r {
                    let _ = r.read_to_end(&mut data);
                }
                let _ = tx.send(data);
            }))
        }
        Child::Scripted(_) => None,
    };
    let rc = c.wait_timeout(timeout);
    let Some(rc) = rc else {
        let _ = c.kill();
        c.wait();
        if let Some(t) = reader {
            let _ = t.join();
        }
        if let Some(t) = writer {
            let _ = t.join();
        }
        return Err(io::Error::from(io::ErrorKind::TimedOut));
    };
    if let Some(t) = writer {
        let _ = t.join();
    }
    let out = match reader {
        Some(t) => {
            let _ = t.join();
            rx.recv().unwrap_or_default()
        }
        None => c.read_output(),
    };
    Ok((rc, out))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[optimize(size)]
    fn sh(script: &str) -> Vec<String> {
        vec!["sh".into(), "-c".into(), script.into()]
    }

    /// git's job: stdout and stderr in one pipe, a new session (the
    /// child leads its own session and group), the env replaced, the
    /// program found in the env's PATH
    #[test]
    #[optimize(size)]
    fn job_session_pipe_env() {
        let env = vec![("PATH".to_string(), "/usr/bin:/bin".to_string()), ("GIT_TERMINAL_PROMPT".into(), "0".into())];
        let spec = Spec {
            argv: sh("echo out; echo err >&2; echo \"$GIT_TERMINAL_PROMPT\"; ps -o sid=,pgid= -p $$ 2>/dev/null || cat /proc/self/stat"),
            env: Some(env),
            stdout: Out::Pipe,
            stderr: Out::Stdout,
            new_session: true,
        };
        let mut c = spawn(&spec).unwrap();
        let pid = c.pid() as libc::pid_t;
        // SAFETY: getsid(2) of our child (may have exited: then ESRCH)
        let sid = unsafe { libc::getsid(pid) };
        assert!(sid == pid || sid == -1, "sid {sid} pid {pid}");
        assert_eq!(c.wait(), 0);
        let out = String::from_utf8(c.read_output()).unwrap();
        let lines: Vec<&str> = out.lines().collect();
        assert_eq!(&lines[..3], &["out", "err", "0"], "{out}");
        assert!(c.poll() == Some(0));
    }

    /// the session leader check without the race: the child reports its
    /// own sid and pid
    #[test]
    #[optimize(size)]
    fn setsid_in_child() {
        let script = "read -r a b c d e f rest < /proc/self/stat; echo $a $f; s=$(cut -d' ' -f6 /proc/$$/stat); echo $$ $s";
        let spec = Spec { argv: sh(script), env: None, stdout: Out::Pipe, stderr: Out::Null, new_session: true };
        let mut c = spawn(&spec).unwrap();
        assert_eq!(c.wait(), 0);
        let out = String::from_utf8(c.read_output()).unwrap();
        let last: Vec<&str> = out.lines().last().unwrap().split(' ').collect();
        // the shell: its session id is its pid
        assert_eq!(last[0], last[1], "{out}");
        // without new_session: the session is ours
        let spec = Spec { new_session: false, ..spec };
        let mut c = spawn(&spec).unwrap();
        c.wait();
        let out = String::from_utf8(c.read_output()).unwrap();
        let last: Vec<&str> = out.lines().last().unwrap().split(' ').collect();
        assert_ne!(last[0], last[1], "{out}");
    }

    /// the player: terminate, wait(.5), returncode -15; kill -9
    #[test]
    #[optimize(size)]
    fn terminate_kill_returncode() {
        let mut c = spawn(&Spec::quiet(sh("sleep 5"))).unwrap();
        assert_eq!(c.poll(), None);
        assert_eq!(c.wait_timeout(0.05), None);
        c.terminate().unwrap();
        assert_eq!(c.wait_timeout(2.), Some(-libc::SIGTERM));
        // a second terminate after the end: nothing (no ESRCH)
        c.terminate().unwrap();
        let mut c = spawn(&Spec::quiet(sh("trap '' TERM; sleep 5"))).unwrap();
        std::thread::sleep(std::time::Duration::from_millis(50));
        c.terminate().unwrap();
        assert_eq!(c.wait_timeout(0.1), None);
        c.kill().unwrap();
        assert_eq!(c.wait(), -libc::SIGKILL);
        let mut c = spawn(&Spec::quiet(sh("exit 3"))).unwrap();
        assert_eq!(c.wait(), 3);
    }

    #[test]
    #[optimize(size)]
    fn errors_and_run() {
        let e = spawn(&Spec::quiet(vec!["kiln-no-such-player".into()])).err().unwrap();
        assert_eq!(py_error(&e, "kiln-no-such-player"), "[Errno 2] No such file or directory: 'kiln-no-such-player'");
        let e = spawn(&Spec::quiet(vec!["/nonexistent/ad5x-sound".into()])).err().unwrap();
        assert_eq!(py_error(&e, "/nonexistent/ad5x-sound"), "[Errno 2] No such file or directory: '/nonexistent/ad5x-sound'");
        let spec = Spec { argv: sh("echo a; echo b >&2; exit 1"), env: None, stdout: Out::Pipe, stderr: Out::Stdout, new_session: false };
        assert_eq!(run(&spec, 5.).unwrap(), (1, b"a\nb\n".to_vec()));
        let spec = Spec { argv: sh("sleep 5"), ..spec };
        assert_eq!(run(&spec, 0.1).unwrap_err().kind(), io::ErrorKind::TimedOut);
        assert_eq!(resolve("sh", Some(&[("PATH".into(), "/nonexistent:/usr/bin:/bin".into())])).unwrap(), "/usr/bin/sh");
        // a large output does not block the child (read while it runs)
        let spec = Spec { argv: sh("head -c 200000 /dev/zero"), env: None, stdout: Out::Pipe, stderr: Out::Stdout, new_session: false };
        assert_eq!(run(&spec, 5.).unwrap().1.len(), 200000);
    }

    /// subprocess.run(..., input=): the data on the child's stdin, closed
    /// after it (git config -f - reads to EOF)
    #[test]
    #[optimize(size)]
    fn run_with_input() {
        let spec = Spec { argv: sh("cat; echo end"), env: None, stdout: Out::Pipe, stderr: Out::Stdout, new_session: false };
        assert_eq!(run_input(&spec, 5., Some(b"a\nb\n")).unwrap(), (0, b"a\nb\nend\n".to_vec()));
        // without input: stdin is /dev/null (EOF at once)
        assert_eq!(run(&spec, 5.).unwrap(), (0, b"end\n".to_vec()));
        // a child that doesn't read a large input: no hang
        let spec = Spec { argv: sh("exit 4"), ..spec };
        assert_eq!(run_input(&spec, 5., Some(&vec![b'x'; 1 << 20])).unwrap().0, 4);
    }

    /// Popen with DEVNULL opens /dev/null (O_RDWR) before it looks for the
    /// program: when that fails the OSError names /dev/null, not the
    /// player, and nothing runs (os.devnull pointed at an unreadable file)
    #[test]
    #[optimize(size)]
    fn devnull_error_names_devnull() {
        let d = std::env::temp_dir().join(format!("kiln-devnull-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        let null = d.join("null");
        std::fs::write(&null, b"").unwrap();
        std::fs::set_permissions(&null, std::os::unix::fs::PermissionsExt::from_mode(0o000)).unwrap();
        let ran = d.join("ran");
        let unreadable = std::fs::File::open(&null).is_err();
        DEVNULL.with(|n| *n.borrow_mut() = Some(null.to_string_lossy().into_owned()));
        let spec = Spec::quiet(sh(&format!("touch {}", ran.display())));
        let r = spawn(&spec);
        DEVNULL.with(|n| *n.borrow_mut() = None);
        if unreadable {
            // (as root the file opens anyway)
            let e = r.err().expect("spawn with an unopenable devnull");
            assert_eq!(py_error(&e, "sh"), format!("[Errno 13] Permission denied: '{}'", null.display()));
            std::thread::sleep(std::time::Duration::from_millis(100));
            assert!(!ran.exists(), "the program ran");
        }
        // a missing program with a good devnull: the program's error
        let e = spawn(&Spec::quiet(vec!["/nonexistent/ad5x-sound".into()])).err().unwrap();
        assert_eq!(py_error(&e, "/nonexistent/ad5x-sound"), "[Errno 2] No such file or directory: '/nonexistent/ad5x-sound'");
        let _ = std::fs::remove_dir_all(&d);
    }

    /// The same with the real /dev/null unreadable (bwrap binds an
    /// unreadable file over it): the printer's symptom, a /dev/null error
    /// logged as the player's ("[Errno 13] Permission denied:
    /// '/usr/bin/ad5x-sound'"), must name /dev/null as Python does
    ///
    /// Not run without bwrap, as root or without user namespaces: said on
    /// stderr, or a failure with KILN_TEST_NO_SKIP=1 (cross-test.sh sets it
    /// where bwrap works, so a skip can't pass for a check). In a cross
    /// build the child is a MIPS binary started by the kernel (binfmt), so
    /// qemu needs its sysroot from QEMU_LD_PREFIX, which cross-test.sh sets
    #[test]
    #[optimize(size)]
    fn real_devnull_unreadable() {
        let skip = |why: &str| {
            assert!(std::env::var_os("KILN_TEST_NO_SKIP").is_none(), "real_devnull_unreadable not run: {why}");
            eprintln!("real_devnull_unreadable: {why}, skipped");
        };
        if std::env::var_os("KILN_SPAWN_DEVNULL_INNER").is_some() {
            let e = spawn(&Spec::quiet(sh("true"))).err().expect("spawn with /dev/null unreadable");
            println!("ERROR: {}", py_error(&e, "/usr/bin/ad5x-sound"));
            return;
        }
        let Ok(bwrap) = resolve("bwrap", None) else {
            return skip("no bwrap");
        };
        let d = std::env::temp_dir().join(format!("kiln-devnull2-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        let null = d.join("null");
        std::fs::write(&null, b"").unwrap();
        std::fs::set_permissions(&null, std::os::unix::fs::PermissionsExt::from_mode(0o000)).unwrap();
        if std::fs::File::open(&null).is_ok() {
            return skip("root");
        }
        let exe = std::env::current_exe().unwrap();
        let out = Command::new(bwrap)
            .args(["--dev-bind", "/", "/", "--bind"])
            .arg(&null)
            .args(["/dev/null", "--setenv", "KILN_SPAWN_DEVNULL_INNER", "1", "--"])
            .arg(&exe)
            .args(["--exact", "dev::spawn::tests::real_devnull_unreadable", "--nocapture", "--test-threads=1"])
            .output()
            .unwrap();
        let _ = std::fs::remove_dir_all(&d);
        let text = String::from_utf8_lossy(&out.stdout);
        if text.contains("Creating new namespace failed") || String::from_utf8_lossy(&out.stderr).contains("bwrap:") {
            return skip(&format!("bwrap can't run here: {}", String::from_utf8_lossy(&out.stderr)));
        }
        assert!(text.contains("ERROR: [Errno 13] Permission denied: '/dev/null'"), "{text}\n{}", String::from_utf8_lossy(&out.stderr));
    }

    struct Fake(Option<i32>);
    impl ChildScript for Fake {
        #[optimize(size)]
        fn pid(&self) -> u32 {
            4242
        }
        #[optimize(size)]
        fn poll(&mut self) -> Option<i32> {
            self.0
        }
        #[optimize(size)]
        fn signal(&mut self, sig: i32, _group: bool) {
            self.0 = Some(-sig);
        }
        #[optimize(size)]
        fn wait(&mut self, _timeout: Option<f64>) -> Option<i32> {
            self.0
        }
        #[optimize(size)]
        fn read_output(&mut self) -> Vec<u8> {
            b"done".to_vec()
        }
    }

    #[test]
    #[optimize(size)]
    fn scripted() {
        set_spawner(Some(Box::new(|spec: &Spec| (spec.argv[0] == "/usr/bin/ad5x-sound").then(|| Ok(Box::new(Fake(None)) as Box<dyn ChildScript>)))));
        let mut c = spawn(&Spec::quiet(vec!["/usr/bin/ad5x-sound".into(), "beep".into()])).unwrap();
        assert_eq!((c.pid(), c.poll()), (4242, None));
        c.terminate().unwrap();
        assert_eq!(c.wait_timeout(0.5), Some(-libc::SIGTERM));
        assert_eq!(c.read_output(), b"done");
        set_spawner(None);
    }
}
