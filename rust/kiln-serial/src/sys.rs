//! Thin libc wrappers: the system calls serialqueue.c (poll, pipe, read,
//! write, tcflush), pyhelper.c (`get_monotonic`) and pyserial (open,
//! termios, flock) make.

use std::ffi::CString;
use std::io;
use std::os::fd::RawFd;

/// pyhelper.c `get_monotonic`: CLOCK_MONOTONIC_RAW as a double (the clock
/// klippy's reactor and serialqueue stamp every time with).
pub fn monotonic() -> f64 {
    let mut ts = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    let ret = unsafe { libc::clock_gettime(libc::CLOCK_MONOTONIC_RAW, &mut ts) };
    if ret != 0 {
        crate::log::error(&format!("clock_gettime: {}", io::Error::last_os_error()));
        return 0.;
    }
    ts.tv_sec as f64 + ts.tv_nsec as f64 * 0.000000001
}

pub fn errno_str(ret: isize) -> String {
    let e = io::Error::last_os_error();
    format!("ret={ret} errno={} ({e})", e.raw_os_error().unwrap_or(0))
}

/// pollreactor.c `fd_set_non_blocking`
pub fn set_non_blocking(fd: RawFd) -> io::Result<()> {
    unsafe {
        let flags = libc::fcntl(fd, libc::F_GETFL);
        if flags < 0 {
            return Err(io::Error::last_os_error());
        }
        if libc::fcntl(fd, libc::F_SETFL, flags | libc::O_NONBLOCK) < 0 {
            return Err(io::Error::last_os_error());
        }
    }
    Ok(())
}

pub fn pipe() -> io::Result<(RawFd, RawFd)> {
    let mut fds = [0 as RawFd; 2];
    if unsafe { libc::pipe2(fds.as_mut_ptr(), libc::O_CLOEXEC) } != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok((fds[0], fds[1]))
}

pub fn read(fd: RawFd, buf: &mut [u8]) -> isize {
    unsafe { libc::read(fd, buf.as_mut_ptr() as *mut libc::c_void, buf.len()) }
}

pub fn write(fd: RawFd, buf: &[u8]) -> isize {
    unsafe { libc::write(fd, buf.as_ptr() as *const libc::c_void, buf.len()) }
}

pub fn close(fd: RawFd) {
    unsafe {
        libc::close(fd);
    }
}

pub fn tcflush(fd: RawFd, queue: libc::c_int) -> libc::c_int {
    unsafe { libc::tcflush(fd, queue) }
}

/// poll() on (fd, events) pairs; returns (ret, revents).
pub fn poll(fds: &mut [libc::pollfd], timeout_ms: i32) -> i32 {
    unsafe { libc::poll(fds.as_mut_ptr(), fds.len() as libc::nfds_t, timeout_ms) }
}

fn baud_const(baud: u32) -> Option<libc::speed_t> {
    Some(match baud {
        2400 => libc::B2400,
        9600 => libc::B9600,
        19200 => libc::B19200,
        38400 => libc::B38400,
        57600 => libc::B57600,
        115200 => libc::B115200,
        230400 => libc::B230400,
        250000 => return None,
        460800 => libc::B460800,
        500000 => libc::B500000,
        576000 => libc::B576000,
        921600 => libc::B921600,
        1000000 => libc::B1000000,
        _ => return None,
    })
}

/// pyserial `Serial._reconfigure_port` for a raw 8N1 port with timeout=0
/// (VMIN=0, VTIME=0) at `baud`. Baud rates without a Bxxx constant are
/// not supported here (pyserial uses termios2/BOTHER for those).
pub fn configure_raw(fd: RawFd, baud: u32) -> io::Result<()> {
    unsafe {
        let mut t: libc::termios = std::mem::zeroed();
        if libc::tcgetattr(fd, &mut t) != 0 {
            return Err(io::Error::last_os_error());
        }
        // pyserial: cflag |= CLOCAL|CREAD; lflag, oflag cleared; iflag
        // without INLCR/IGNCR/ICRNL/IGNBRK/PARMRK/INPCK/ISTRIP/IXON/IXOFF
        t.c_cflag |= libc::CLOCAL | libc::CREAD;
        t.c_lflag &= !(libc::ICANON | libc::ECHO | libc::ECHOE | libc::ECHOK | libc::ECHONL
            | libc::ISIG | libc::IEXTEN | libc::ECHOCTL | libc::ECHOKE);
        t.c_oflag &= !(libc::OPOST | libc::ONLCR | libc::OCRNL);
        t.c_iflag &= !(libc::INLCR | libc::IGNCR | libc::ICRNL | libc::IGNBRK
            | libc::PARMRK | libc::INPCK | libc::ISTRIP | libc::IXON | libc::IXOFF
            | libc::IXANY);
        // 8N1, no hardware flow control
        t.c_cflag &= !(libc::CSIZE | libc::PARENB | libc::PARODD | libc::CSTOPB | libc::CRTSCTS);
        t.c_cflag |= libc::CS8;
        t.c_cc[libc::VMIN] = 0;
        t.c_cc[libc::VTIME] = 0;
        if let Some(b) = baud_const(baud) {
            libc::cfsetispeed(&mut t, b);
            libc::cfsetospeed(&mut t, b);
        } else {
            return Err(io::Error::new(io::ErrorKind::InvalidInput,
                format!("baud {baud} not supported")));
        }
        if libc::tcsetattr(fd, libc::TCSANOW, &t) != 0 {
            return Err(io::Error::last_os_error());
        }
    }
    Ok(())
}

/// util.py `clear_hupcl`: keep DTR up when the port is closed. Errors are
/// ignored as in klippy (a pty has no modem lines).
pub fn clear_hupcl(fd: RawFd) {
    unsafe {
        let mut t: libc::termios = std::mem::zeroed();
        if libc::tcgetattr(fd, &mut t) == 0 {
            t.c_cflag &= !libc::HUPCL;
            libc::tcsetattr(fd, libc::TCSANOW, &t);
        }
    }
}

/// pyserial `Serial.open()` with baudrate=baud, timeout=0, exclusive=True,
/// rts as given: open O_RDWR|O_NOCTTY|O_NONBLOCK, flock(LOCK_EX|LOCK_NB),
/// raw termios, DTR and RTS set (ENOTTY/EINVAL ignored, as on a pty), input
/// flushed.
pub fn open_serial(path: &str, baud: u32, rts: bool) -> io::Result<RawFd> {
    let c = CString::new(path).map_err(|_| io::Error::from(io::ErrorKind::InvalidInput))?;
    let fd = unsafe {
        libc::open(c.as_ptr(), libc::O_RDWR | libc::O_NOCTTY | libc::O_NONBLOCK | libc::O_CLOEXEC)
    };
    if fd < 0 {
        return Err(io::Error::last_os_error());
    }
    let fail = |e: io::Error| {
        close(fd);
        Err(e)
    };
    if unsafe { libc::flock(fd, libc::LOCK_EX | libc::LOCK_NB) } != 0 {
        // pyserial's SerialException text
        let e = io::Error::last_os_error();
        let n = e.raw_os_error().unwrap_or(0);
        return fail(io::Error::new(e.kind(),
            format!("[Errno {n}] Could not exclusively lock port {path}: [Errno {n}] {}", py_strerror(n))));
    }
    if let Err(e) = configure_raw(fd, baud) {
        return fail(e);
    }
    set_modem_line(fd, libc::TIOCM_DTR, true);
    set_modem_line(fd, libc::TIOCM_RTS, rts);
    tcflush(fd, libc::TCIFLUSH);
    Ok(fd)
}

/// pyserial `_update_dtr_state`/`_update_rts_state` (TIOCMBIS/TIOCMBIC);
/// errors ignored as pyserial does for ENOTTY/EINVAL.
fn set_modem_line(fd: RawFd, line: libc::c_int, on: bool) {
    let req = if on { libc::TIOCMBIS } else { libc::TIOCMBIC };
    unsafe {
        libc::ioctl(fd, req as _, &line as *const libc::c_int);
    }
}

/// os.open(filename, O_RDWR | O_NOCTTY) as serialhdl.py `connect_pipe`.
pub fn open_pipe(path: &str) -> io::Result<RawFd> {
    let c = CString::new(path).map_err(|_| io::Error::from(io::ErrorKind::InvalidInput))?;
    let fd = unsafe { libc::open(c.as_ptr(), libc::O_RDWR | libc::O_NOCTTY | libc::O_CLOEXEC) };
    if fd < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(fd)
}

/// Python's `os.strerror(n)` (the C library's text)
pub fn py_strerror(n: i32) -> String {
    let t = io::Error::from_raw_os_error(n).to_string();
    match t.rfind(" (os error ") {
        Some(i) => t[..i].to_string(),
        None => t,
    }
}

/// str() of the OSError an `os.open(path)` raised: "[Errno 2] No such
/// file or directory: 'path'"
pub fn py_oserror(e: &io::Error, path: &str) -> String {
    match e.raw_os_error() {
        Some(n) => format!("[Errno {n}] {}: {}", py_strerror(n), kiln_py::repr_str(path)),
        None => e.to_string(),
    }
}

/// str() of pyserial's SerialException from `Serial.open()` (open_serial)
pub fn py_serial_error(path: &str, e: &io::Error) -> String {
    match e.raw_os_error() {
        Some(n) => format!("[Errno {n}] could not open port {path}: {}", py_oserror(e, path)),
        // (the lock failure carries pyserial's text already)
        None => e.to_string(),
    }
}

/// Process CPU time (time.process_time()) in seconds.
pub fn process_time() -> f64 {
    let mut ts = libc::timespec { tv_sec: 0, tv_nsec: 0 };
    unsafe { libc::clock_gettime(libc::CLOCK_PROCESS_CPUTIME_ID, &mut ts) };
    ts.tv_sec as f64 + ts.tv_nsec as f64 * 1e-9
}

/// os.getloadavg()[0]
pub fn loadavg() -> f64 {
    let mut l = [0f64; 3];
    unsafe { libc::getloadavg(l.as_mut_ptr(), 3) };
    l[0]
}
