//! util.py `create_pty` (the G-code tty, `-I`), and kiln-host's own
//! guards for live mode: the API socket path and the serial devices.

use std::ffi::{CStr, CString};
use std::os::fd::RawFd;
use std::sync::Mutex;

/// util.create_pty(ptyname): a pseudo-tty whose slave `ptyname` links to;
/// returns the master fd (non-blocking, echo off). The slave stays open
/// for the process's life (Python never closes it), so reads never see
/// EIO when no client has the tty open.
pub fn create_pty(ptyname: &str) -> std::io::Result<RawFd> {
    let err = std::io::Error::last_os_error;
    // SAFETY: posix_openpt/grantpt/unlockpt/ptsname_r on our own fd
    unsafe {
        let mfd = libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY | libc::O_CLOEXEC);
        if mfd < 0 {
            return Err(err());
        }
        if libc::grantpt(mfd) != 0 || libc::unlockpt(mfd) != 0 {
            let e = err();
            libc::close(mfd);
            return Err(e);
        }
        let mut name = [0 as libc::c_char; 128];
        if libc::ptsname_r(mfd, name.as_mut_ptr(), name.len()) != 0 {
            let e = err();
            libc::close(mfd);
            return Err(e);
        }
        let filename = CStr::from_ptr(name.as_ptr()).to_owned();
        let sfd = libc::open(filename.as_ptr(), libc::O_RDWR | libc::O_NOCTTY | libc::O_CLOEXEC);
        if sfd < 0 {
            let e = err();
            libc::close(mfd);
            return Err(e);
        }
        // (os.openpty leaves the default line discipline: a client's "\n"
        // arrives as "\r\n", which the G-code layer strips)
        SLAVES.lock().unwrap().push(sfd);
        let cname = CString::new(ptyname).map_err(|_| std::io::Error::from(std::io::ErrorKind::InvalidInput))?;
        // os.unlink(ptyname), errors ignored
        libc::unlink(cname.as_ptr());
        libc::chmod(filename.as_ptr(), 0o660);
        if libc::symlink(filename.as_ptr(), cname.as_ptr()) != 0 {
            return Err(err());
        }
        // set_nonblock(mfd)
        let fl = libc::fcntl(mfd, libc::F_GETFL);
        libc::fcntl(mfd, libc::F_SETFL, fl | libc::O_NONBLOCK);
        // old[3] &= ~termios.ECHO; tcsetattr(mfd, TCSADRAIN, old)
        let mut t: libc::termios = std::mem::zeroed();
        if libc::tcgetattr(mfd, &mut t) == 0 {
            t.c_lflag &= !libc::ECHO;
            libc::tcsetattr(mfd, libc::TCSADRAIN, &t);
        }
        Ok(mfd)
    }
}

static SLAVES: Mutex<Vec<RawFd>> = Mutex::new(Vec::new());

/// The API socket paths this process made (webhooks may remove only these)
static CREATED: Mutex<Vec<String>> = Mutex::new(Vec::new());

/// Python klippy's own socket on the printer: never served by kiln-host
pub const PRINTER_UDS: &str = "/tmp/klippy_uds";

/// kiln-host's check of `-a SOCKET` before it starts: not klippy's own
/// path, nobody serving it (connect() works), and no file there (a socket
/// file kiln-host did not make is never removed)
pub fn check_api_socket(path: &str) -> Result<(), String> {
    let norm = path.trim_end_matches('/');
    if norm == PRINTER_UDS || std::fs::canonicalize(norm).ok().as_deref() == Some(std::path::Path::new(PRINTER_UDS)) {
        return Err(format!("{path}: Python klippy's API socket; kiln-host refuses it (use a private path)"));
    }
    if std::os::unix::net::UnixStream::connect(path).is_ok() {
        return Err(format!("{path}: a server answers on this socket; kiln-host refuses it"));
    }
    if std::fs::symlink_metadata(path).is_ok() && !was_created(path) {
        return Err(format!("{path}: exists; kiln-host never removes a socket file it did not create"));
    }
    Ok(())
}

/// The webhooks server made this socket file (it may remove it later)
pub fn note_created(path: &str) {
    let mut c = CREATED.lock().unwrap();
    if !c.iter().any(|p| p == path) {
        c.push(path.to_string());
    }
}

/// Whether this process made the socket file at `path`
pub fn was_created(path: &str) -> bool {
    CREATED.lock().unwrap().iter().any(|p| p == path)
}

/// Serial devices under /dev/tty* (the printer's real boards) are refused
/// unless --allow-device (stage 9); a symlink to one counts. /dev/pts/N
/// (the bench's ptys) is not refused.
pub fn check_serial_device(path: &str, allow_device: bool) -> Result<(), String> {
    if allow_device {
        return Ok(());
    }
    let real = std::fs::canonicalize(path).ok().map(|p| p.to_string_lossy().into_owned());
    for p in std::iter::once(path.to_string()).chain(real) {
        if p.starts_with("/dev/tty") {
            return Err(format!(
                "kiln-host: serial device {path} refused: devices under /dev/tty* need --allow-device (stage 9)"
            ));
        }
    }
    Ok(())
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    #[test]
    fn device_guard() {
        assert!(check_serial_device("/dev/ttyS2", false).is_err());
        assert!(check_serial_device("/dev/ttyS2", true).is_ok());
        assert!(check_serial_device("/dev/ttyUSB0", false).is_err());
        assert!(check_serial_device("/dev/pts/7", false).is_ok());
        assert!(check_serial_device("/tmp/kiln-edge-api.x/nope", false).is_ok());
        // a symlink to /dev/tty
        let d = std::env::temp_dir().join(format!("kiln-guard-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        let l = d.join("board");
        std::os::unix::fs::symlink("/dev/tty", &l).unwrap();
        assert!(check_serial_device(l.to_str().unwrap(), false).is_err());
        let _ = std::fs::remove_dir_all(&d);
    }

    /// A socket file nobody serves: socket() and bind() without listen(),
    /// so connect() is refused even while a child spawned by another test
    /// still has a copy of the fd (posix_spawn's child holds the parent's
    /// fds until its exec closes the CLOEXEC ones)
    pub(crate) fn stale_socket_file(path: &std::path::Path) {
        use std::os::unix::ffi::OsStrExt;
        let b = path.as_os_str().as_bytes();
        // SAFETY: a socket of our own, closed here; sun_path is NUL-filled
        unsafe {
            let fd = libc::socket(libc::AF_UNIX, libc::SOCK_STREAM | libc::SOCK_CLOEXEC, 0);
            assert!(fd >= 0);
            let mut a: libc::sockaddr_un = std::mem::zeroed();
            a.sun_family = libc::AF_UNIX as libc::sa_family_t;
            assert!(b.len() < a.sun_path.len(), "socket path too long");
            for (d, s) in a.sun_path.iter_mut().zip(b) {
                *d = *s as libc::c_char;
            }
            let r = libc::bind(fd, &a as *const _ as *const libc::sockaddr, std::mem::size_of::<libc::sockaddr_un>() as libc::socklen_t);
            libc::close(fd);
            assert_eq!(r, 0, "bind {path:?}");
        }
    }

    #[test]
    fn api_socket_guard() {
        assert!(check_api_socket("/tmp/klippy_uds").is_err());
        let d = std::env::temp_dir().join(format!("kiln-sock-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        let p = d.join("s");
        let ps = p.to_str().unwrap().to_string();
        assert!(check_api_socket(&ps).is_ok());
        // a live server: refused
        let l = std::os::unix::net::UnixListener::bind(&p).unwrap();
        let r = check_api_socket(&ps);
        assert!(matches!(&r, Err(e) if e.contains("answers")), "{r:?}");
        drop(l);
        // a stale file not ours: refused (and left alone). Its own path: a
        // listener once bound at `s` may still answer through a spawned
        // child's copy of the fd (other tests spawn in parallel)
        let q = d.join("stale");
        let qs = q.to_str().unwrap().to_string();
        stale_socket_file(&q);
        let r = check_api_socket(&qs);
        assert!(matches!(&r, Err(e) if e.contains("never removes")), "{r:?}");
        assert!(q.exists());
        // ours: fine
        note_created(&qs);
        assert!(check_api_socket(&qs).is_ok());
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn pty_link() {
        let d = std::env::temp_dir().join(format!("kiln-pty-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        let link = d.join("printer");
        let mfd = create_pty(link.to_str().unwrap()).unwrap();
        let target = std::fs::read_link(&link).unwrap();
        assert!(target.to_string_lossy().starts_with("/dev/pts/"));
        // a client writes a line, the master reads it (no echo back)
        use std::io::{Read, Write};
        let mut c = std::fs::OpenOptions::new().read(true).write(true).open(&link).unwrap();
        c.write_all(b"M105\n").unwrap();
        std::thread::sleep(std::time::Duration::from_millis(50));
        let mut buf = [0u8; 64];
        let n = unsafe { libc::read(mfd, buf.as_mut_ptr() as *mut _, buf.len()) };
        assert!(buf[..n as usize].starts_with(b"M105"), "{:?}", &buf[..n as usize]);
        unsafe { libc::write(mfd, b"ok\n".as_ptr() as *const _, 3) };
        std::thread::sleep(std::time::Duration::from_millis(50));
        let mut out = [0u8; 16];
        let n = c.read(&mut out).unwrap();
        assert!(out[..n].starts_with(b"ok"));
        unsafe { libc::close(mfd) };
        let _ = std::fs::remove_dir_all(&d);
    }
}
