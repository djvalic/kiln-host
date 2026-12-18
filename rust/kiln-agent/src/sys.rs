//! The few system calls std doesn't wrap: mkdtemp/mkstemp, kill(pid, 0),
//! umask, the parent-death signal and local time for the log.

use std::ffi::CString;
use std::fs::{self, File, OpenOptions};
use std::io::{self, Read};
use std::os::unix::fs::{MetadataExt, OpenOptionsExt};
use std::os::unix::io::FromRawFd;

fn cstring(p: &str) -> io::Result<CString> {
    CString::new(p).map_err(|_| io::Error::from(io::ErrorKind::InvalidInput))
}

/// mkdtemp(TEMPLATE): a new 0700 folder, its path
pub fn mkdtemp(template: &str) -> io::Result<String> {
    let mut b = cstring(template)?.into_bytes_with_nul();
    let r = unsafe { libc::mkdtemp(b.as_mut_ptr() as *mut libc::c_char) };
    if r.is_null() {
        return Err(io::Error::last_os_error());
    }
    b.pop();
    String::from_utf8(b).map_err(|_| io::Error::from(io::ErrorKind::InvalidData))
}

/// mkstemp(TEMPLATE): a new 0600 file (O_EXCL), open, and its path
pub fn mkstemp(template: &str) -> io::Result<(File, String)> {
    let mut b = cstring(template)?.into_bytes_with_nul();
    let fd = unsafe { libc::mkostemp(b.as_mut_ptr() as *mut libc::c_char, libc::O_CLOEXEC) };
    if fd < 0 {
        return Err(io::Error::last_os_error());
    }
    b.pop();
    let f = unsafe { File::from_raw_fd(fd) };
    let p = String::from_utf8(b).map_err(|_| io::Error::from(io::ErrorKind::InvalidData))?;
    Ok((f, p))
}

/// S68's pid_alive on the file's text (`head -c 32`, as `$(...)`): a
/// positive whole number (no sign, no leading zero, at most 10 digits)
/// of a running process. Empty or anything else: no process (BusyBox's
/// kill -0 "" succeeds, which S68 no longer relies on).
pub fn pid_alive(text: &[u8]) -> bool {
    if text.is_empty() || text[0] == b'0' || text.len() > 10 || !text.iter().all(|b| b.is_ascii_digit()) {
        return false;
    }
    match std::str::from_utf8(text).ok().and_then(|s| s.parse::<i32>().ok()) {
        Some(pid) => unsafe { libc::kill(pid, 0) == 0 },
        None => false,
    }
}

pub fn umask(m: u32) {
    unsafe {
        libc::umask(m as libc::mode_t);
    }
}

/// End with SIGTERM when the parent (the init script's loop) goes
pub fn die_with_parent() {
    unsafe {
        libc::prctl(libc::PR_SET_PDEATHSIG, libc::SIGTERM as libc::c_ulong, 0, 0, 0);
    }
}

pub fn getppid() -> i32 {
    unsafe { libc::getppid() }
}

pub fn sync() {
    unsafe { libc::sync() }
}

/// `date '+%F %T'`
pub fn now_stamp() -> String {
    unsafe {
        let t = libc::time(std::ptr::null_mut());
        let mut tm: libc::tm = std::mem::zeroed();
        if libc::localtime_r(&t, &mut tm).is_null() {
            return String::from("1970-01-01 00:00:00");
        }
        format!(
            "{:04}-{:02}-{:02} {:02}:{:02}:{:02}",
            tm.tm_year + 1900,
            tm.tm_mon + 1,
            tm.tm_mday,
            tm.tm_hour,
            tm.tm_min,
            tm.tm_sec
        )
    }
}

pub fn tzset() {
    unsafe extern "C" {
        fn tzset();
    }
    unsafe { tzset() }
}

/// `[ -e P ] || [ -L P ]`
pub fn exists_or_link(p: &str) -> bool {
    fs::symlink_metadata(p).is_ok()
}

/// `[ -f P ]` (follows a link)
pub fn is_file(p: &str) -> bool {
    fs::metadata(p).map(|m| m.is_file()).unwrap_or(false)
}

/// `[ -d P ]` (follows a link)
pub fn is_dir(p: &str) -> bool {
    fs::metadata(p).map(|m| m.is_dir()).unwrap_or(false)
}

/// `[ -L P ]`
pub fn is_link(p: &str) -> bool {
    fs::symlink_metadata(p).map(|m| m.file_type().is_symlink()).unwrap_or(false)
}

/// S68's plain: a regular file, not a link, one name
pub fn plain(p: &str) -> bool {
    match fs::symlink_metadata(p) {
        Ok(m) => m.file_type().is_file() && m.nlink() == 1,
        Err(_) => false,
    }
}

/// `rm -f P` (unlink: never follows a link, a folder stays)
pub fn rm_f(p: &str) {
    let _ = fs::remove_file(p);
}

/// Up to MAX bytes of a file, opened without following a link and without
/// waiting on a FIFO (for staged files, already known to be plain)
pub fn read_nofollow(p: &str, max: usize) -> io::Result<Vec<u8>> {
    let f = OpenOptions::new()
        .read(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK)
        .open(p)?;
    let mut v = Vec::new();
    f.take(max as u64).read_to_end(&mut v)?;
    Ok(v)
}

/// `cat P 2>/dev/null` for root's own files (follows a link, as cat)
pub fn cat(p: &str, max: usize) -> Vec<u8> {
    let f = match OpenOptions::new().read(true).custom_flags(libc::O_NONBLOCK).open(p) {
        Ok(f) => f,
        Err(_) => return Vec::new(),
    };
    let mut v = Vec::new();
    let _ = f.take(max as u64).read_to_end(&mut v);
    v
}

/// A new or truncated file, never through a link (O_NOFOLLOW)
pub fn create_nofollow(p: &str, mode: u32) -> io::Result<File> {
    OpenOptions::new()
        .write(true)
        .create(true)
        .truncate(true)
        .mode(mode)
        .custom_flags(libc::O_NOFOLLOW)
        .open(p)
}

/// A new file (O_EXCL: nothing there before, not even a link)
pub fn create_new_nofollow(p: &str, mode: u32) -> io::Result<File> {
    OpenOptions::new()
        .write(true)
        .create_new(true)
        .mode(mode)
        .custom_flags(libc::O_NOFOLLOW)
        .open(p)
}

/// The log, appended, never through a link
pub fn append_nofollow(p: &str) -> io::Result<File> {
    OpenOptions::new()
        .append(true)
        .create(true)
        .mode(0o644)
        .custom_flags(libc::O_NOFOLLOW)
        .open(p)
}
