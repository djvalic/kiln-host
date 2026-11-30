//! Kiln's klipper/extras/ad5x_mlock.py (ported from Kiln v1.0.1-next
//! c783e3df): mlockall(MCL_CURRENT | MCL_ONFAULT, plus MCL_FUTURE with an
//! unlimited RLIMIT_MEMLOCK) once per process at the first config load,
//! the result kept for RESTART ("since klippy started"), and
//! printer.ad5x_mlock. Not in batch mode. Loaded by ad5x_log (no section
//! of its own). The config read is kiln-config's shape (modules/kiln.rs).

use std::cell::RefCell;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::kiln as shape;
use kiln_config::printer::{Object, Printer};
use kiln_serial::log;

use crate::pyval::PyVal;

// The same values on MIPS (arch/mips/include/uapi/asm/mman.h) as in
// asm-generic
pub const MCL_CURRENT: i32 = 1;
pub const MCL_FUTURE: i32 = 2;
pub const MCL_ONFAULT: i32 = 4;
pub const DISABLE_FILE: &str = "/data/ad5x/klipper-mlock.disable";

/// lock()'s result dict
#[derive(Clone, Debug, PartialEq)]
pub struct LockResult {
    pub locked: bool,
    pub flags: String,
    /// RLIMIT_MEMLOCK in bytes; None: unlimited
    pub limit: Option<u64>,
    pub error: Option<String>,
}

thread_local! {
    // Per process (the module stays imported across RESTART): None until
    // tried (the reactor thread only)
    static RESULT: RefCell<Option<LockResult>> = const { RefCell::new(None) };
}

// ad5x_mlock.flag_names
#[optimize(size)]
pub fn flag_names(flags: i32) -> String {
    let names: Vec<&str> = [(MCL_CURRENT, "current"), (MCL_FUTURE, "future"), (MCL_ONFAULT, "onfault")]
        .iter()
        .filter(|(b, _)| flags & b != 0)
        .map(|(_, n)| *n)
        .collect();
    names.join(",")
}

/// errno.errorcode's name of the errors mlockall gives (and a few more);
/// str(err) for others, as errno.errorcode.get(err, str(err))
#[optimize(size)]
fn errno_name(err: i32) -> String {
    let t: &[(i32, &str)] = &[
        (libc::EPERM, "EPERM"),
        (libc::ENOMEM, "ENOMEM"),
        (libc::EAGAIN, "EAGAIN"),
        (libc::EINVAL, "EINVAL"),
        (libc::ENOSYS, "ENOSYS"),
        (libc::EFAULT, "EFAULT"),
        (libc::EACCES, "EACCES"),
    ];
    match t.iter().find(|(n, _)| *n == err) {
        Some((_, name)) => name.to_string(),
        None => err.to_string(),
    }
}

/// What lock() asks of the system (the tests give fakes)
pub struct Sys<'a> {
    /// resource.getrlimit(RLIMIT_MEMLOCK)[0]; Err: OSError/ValueError
    pub getrlimit: &'a dyn Fn() -> Result<u64, ()>,
    /// resource.RLIM_INFINITY
    pub infinity: u64,
    pub exists: &'a dyn Fn(&str) -> bool,
    /// libc.mlockall(flags): Ok(()) or Err(errno); Err(None): ctypes
    /// couldn't call it ("mlockall unavailable: TEXT")
    pub mlockall: &'a dyn Fn(i32) -> Result<(), Result<i32, String>>,
}

// ad5x_mlock.lock
#[optimize(size)]
pub fn lock(sys: &Sys, disable_file: &str) -> LockResult {
    let limit = (sys.getrlimit)().unwrap_or(0);
    let mut res = LockResult { locked: false, flags: String::new(), limit: if limit == sys.infinity { None } else { Some(limit) }, error: None };
    if (sys.exists)(disable_file) {
        res.error = Some(format!("off ({disable_file})"));
        return res;
    }
    let mut flags = MCL_CURRENT | MCL_ONFAULT;
    if limit == sys.infinity {
        flags |= MCL_FUTURE;
    }
    res.flags = flag_names(flags);
    match (sys.mlockall)(flags) {
        Ok(()) => res.locked = true,
        Err(Err(e)) => res.error = Some(format!("mlockall unavailable: {e}")),
        Err(Ok(err)) => res.error = Some(format!("{} ({})", errno_name(err), kiln_serial::sys::py_strerror(err))),
    }
    res
}

/// lock() on this process: getrlimit, os.path.exists, mlockall (the libc
/// crate's constants for the target: RLIM_INFINITY differs on MIPS)
#[optimize(size)]
pub fn lock_process() -> LockResult {
    let getrlimit = || {
        // SAFETY: getrlimit into a zeroed struct
        let mut r: libc::rlimit = unsafe { std::mem::zeroed() };
        if unsafe { libc::getrlimit(libc::RLIMIT_MEMLOCK, &mut r) } != 0 {
            return Err(());
        }
        Ok(r.rlim_cur as u64)
    };
    let exists = |p: &str| std::path::Path::new(p).exists();
    let mlockall = |flags: i32| {
        // SAFETY: mlockall has no pointer arguments
        if unsafe { libc::mlockall(flags) } == 0 {
            Ok(())
        } else {
            Err(Ok(std::io::Error::last_os_error().raw_os_error().unwrap_or(0)))
        }
    };
    let sys = Sys { getrlimit: &getrlimit, infinity: libc::RLIM_INFINITY as u64, exists: &exists, mlockall: &mlockall };
    lock(&sys, DISABLE_FILE)
}

// ad5x_mlock.describe
#[optimize(size)]
pub fn describe(res: &LockResult) -> String {
    if res.locked {
        let lim = match res.limit {
            None => "unlimited".to_string(),
            Some(l) => format!("{} KiB", l / 1024),
        };
        return format!("memory locked ({}; RLIMIT_MEMLOCK {lim})", res.flags);
    }
    format!("memory not locked: {}", res.error.as_deref().unwrap_or("None"))
}

/// MemoryLock.__init__ without the printer: the result (once per process)
/// and the log line
#[optimize(size)]
pub fn first_or_again(batch: bool, locker: impl FnOnce() -> LockResult) -> LockResult {
    let (again, res) = RESULT.with(|r| {
        let mut r = r.borrow_mut();
        let again = r.is_some();
        if !again {
            *r = Some(if batch {
                LockResult { locked: false, flags: String::new(), limit: None, error: Some("batch mode".into()) }
            } else {
                locker()
            });
        }
        (again, r.clone().unwrap())
    });
    log::info(&format!("ad5x_mlock: {}{}", describe(&res), if again { " (since klippy started)" } else { "" }));
    res
}

/// The process's result back to "not tried" (tests)
#[optimize(size)]
pub fn reset_for_test() {
    RESULT.with(|r| *r.borrow_mut() = None);
}

// ad5x_mlock.load_config (MemoryLock.__init__)
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = shape::ad5x_mlock_load_config(p, config)?;
    let batch = p.get_start_args().contains_key("debugoutput");
    let res = first_or_again(batch, lock_process);
    super::modules(p).borrow_mut().x.pkg_km1.mlock = Some(res);
    Ok(o)
}

// MemoryLock.get_status
#[optimize(size)]
pub fn get_status(res: &LockResult) -> PyVal {
    PyVal::dict(vec![
        ("locked", PyVal::Bool(res.locked)),
        ("flags", PyVal::str(&res.flags)),
        ("limit", res.limit.map_or(PyVal::None, |l| PyVal::Int(l as i128))),
        ("error", PyVal::opt_str(&res.error)),
    ])
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::RefCell;

    const INF: u64 = u64::MAX;

    #[optimize(size)]
    fn run(limit: u64, disabled: bool, answer: Result<(), Result<i32, String>>) -> (LockResult, Vec<i32>) {
        let calls = RefCell::new(Vec::new());
        let gl = move || Ok(limit);
        let ex = move |_: &str| disabled;
        let ml = |f: i32| {
            calls.borrow_mut().push(f);
            answer.clone()
        };
        let sys = Sys { getrlimit: &gl, infinity: INF, exists: &ex, mlockall: &ml };
        let r = lock(&sys, "/x/klipper-mlock.disable");
        (r, calls.into_inner())
    }

    // test_ad5x_mlock.py test_constants_are_mips_and_generic_values
    #[test]
    #[optimize(size)]
    fn mlock_constants() {
        assert_eq!((MCL_CURRENT, MCL_FUTURE, MCL_ONFAULT), (1, 2, 4));
        assert_eq!((libc::MCL_CURRENT, libc::MCL_FUTURE, libc::MCL_ONFAULT), (1, 2, 4));
    }

    // test_unlimited_locks_current_future_onfault, test_bounded_limit_no_future
    #[test]
    #[optimize(size)]
    fn mlock_flags_from_rlimit() {
        let (r, calls) = run(INF, false, Ok(()));
        assert_eq!(calls, vec![7]);
        assert_eq!(r, LockResult { locked: true, flags: "current,future,onfault".into(), limit: None, error: None });
        assert_eq!(describe(&r), "memory locked (current,future,onfault; RLIMIT_MEMLOCK unlimited)");
        let (r, calls) = run(64 << 20, false, Ok(()));
        assert_eq!(calls, vec![5]);
        assert!(r.locked);
        assert_eq!(r.limit, Some(64 << 20));
        assert_eq!(describe(&r), "memory locked (current,onfault; RLIMIT_MEMLOCK 65536 KiB)");
        // getrlimit failing: limit 0 (a bound, no MCL_FUTURE)
        let gl = || Err(());
        let ex = |_: &str| false;
        let ml = |f: i32| if f == 5 { Ok(()) } else { Err(Ok(libc::EINVAL)) };
        let r = lock(&Sys { getrlimit: &gl, infinity: INF, exists: &ex, mlockall: &ml }, "/x");
        assert_eq!((r.locked, r.limit), (true, Some(0)));
    }

    // test_refusals_logged_not_raised, test_no_mlockall, test_disable_file
    #[test]
    #[optimize(size)]
    fn mlock_refusals_and_disable_file() {
        for (err, name) in [(libc::EPERM, "EPERM"), (libc::ENOMEM, "ENOMEM"), (libc::EAGAIN, "EAGAIN")] {
            let (r, _) = run(8 << 20, false, Err(Ok(err)));
            assert!(!r.locked);
            let want = format!("{name} ({})", kiln_serial::sys::py_strerror(err));
            assert_eq!(r.error.as_deref(), Some(want.as_str()));
            assert!(describe(&r).starts_with(&format!("memory not locked: {name}")));
        }
        assert_eq!(run(8 << 20, false, Err(Ok(libc::EPERM))).0.error.as_deref(), Some("EPERM (Operation not permitted)"));
        let (r, _) = run(INF, false, Err(Err("no libc".into())));
        assert_eq!(r.error.as_deref(), Some("mlockall unavailable: no libc"));
        let (r, calls) = run(INF, true, Ok(()));
        assert!(calls.is_empty());
        assert_eq!(r.error.as_deref(), Some("off (/x/klipper-mlock.disable)"));
        assert_eq!(r.flags, "");
    }

    // test_klippy_start_restart_and_status, test_batch_mode_not_locked
    #[test]
    #[optimize(size)]
    fn mlock_once_per_process_and_batch() {
        reset_for_test();
        let n = RefCell::new(0);
        let lk = || {
            *n.borrow_mut() += 1;
            LockResult { locked: true, flags: "current,future,onfault".into(), limit: None, error: None }
        };
        let a = first_or_again(false, lk);
        let b = first_or_again(false, || unreachable!());
        assert_eq!(*n.borrow(), 1);
        assert_eq!(a, b);
        assert_eq!(repr(&get_status(&a)), "{'locked': True, 'flags': 'current,future,onfault', 'limit': None, 'error': None}");
        reset_for_test();
        let c = first_or_again(true, || unreachable!());
        assert_eq!(repr(&get_status(&c)), "{'locked': False, 'flags': '', 'limit': None, 'error': 'batch mode'}");
        assert_eq!(describe(&c), "memory not locked: batch mode");
        reset_for_test();
    }

    #[optimize(size)]
    fn repr(v: &PyVal) -> String {
        crate::pyval::repr(v)
    }

    // test_lock_not_inherited_and_limit_fails_mappings (the real call):
    // RLIMIT_MEMLOCK at 64 KiB for a moment, below this process's size, so
    // the kernel refuses mlockall(current, onfault) before it locks
    // anything (ENOMEM; root's CAP_IPC_LOCK would lock: undone). In the
    // test process, not a child: under qemu-user a spawned MIPS binary
    // needs binfmt_misc
    #[test]
    #[optimize(size)]
    fn mlock_real_call() {
        // SAFETY: getrlimit/setrlimit on a zeroed struct, munlockall
        let mut old: libc::rlimit = unsafe { std::mem::zeroed() };
        unsafe { libc::getrlimit(libc::RLIMIT_MEMLOCK, &mut old) };
        let mut low = old;
        low.rlim_cur = 64 << 10;
        unsafe { libc::setrlimit(libc::RLIMIT_MEMLOCK, &low) };
        let r = lock_process();
        unsafe { libc::setrlimit(libc::RLIMIT_MEMLOCK, &old) };
        if r.locked {
            unsafe { libc::munlockall() };
            assert_eq!(unsafe { libc::geteuid() }, 0, "{r:?}");
            return;
        }
        assert_eq!(r.limit, Some(64 << 10));
        assert_eq!(r.flags, "current,onfault");
        assert_eq!(describe(&r), "memory not locked: ENOMEM (Cannot allocate memory)");
    }
}
