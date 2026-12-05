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

/// The kernel's Bxxx codes for the rates pyserial sets with
/// `termios.B<baud>` (serialposix.py `_reconfigure_port`). Python's
/// termios module on Linux has these 31 names, each also in pyserial's
/// own BAUDRATE_CONSTANTS. With glibc 2.42 it also has B7200, B14400,
/// B28800 and B76800, which have no code (see `glibc_only_baud`).
fn baud_const(baud: u32) -> Option<libc::speed_t> {
    Some(match baud {
        0 => libc::B0,
        50 => libc::B50,
        75 => libc::B75,
        110 => libc::B110,
        134 => libc::B134,
        150 => libc::B150,
        200 => libc::B200,
        300 => libc::B300,
        600 => libc::B600,
        1200 => libc::B1200,
        1800 => libc::B1800,
        2400 => libc::B2400,
        4800 => libc::B4800,
        9600 => libc::B9600,
        19200 => libc::B19200,
        38400 => libc::B38400,
        57600 => libc::B57600,
        115200 => libc::B115200,
        230400 => libc::B230400,
        460800 => libc::B460800,
        500000 => libc::B500000,
        576000 => libc::B576000,
        921600 => libc::B921600,
        1000000 => libc::B1000000,
        1152000 => libc::B1152000,
        1500000 => libc::B1500000,
        2000000 => libc::B2000000,
        2500000 => libc::B2500000,
        3000000 => libc::B3000000,
        3500000 => libc::B3500000,
        4000000 => libc::B4000000,
        _ => return None,
    })
}

/// Rates Python's termios has a name for only with glibc 2.42 or later
/// (the image's): termios.B7200 is 7200 there, and glibc's cfsetispeed
/// and tcsetattr give such a rate BOTHER with the speed, one TCSETS2.
fn glibc_only_baud(baud: u32) -> bool {
    matches!(baud, 7200 | 14400 | 28800 | 76800)
}

// struct termios2 and its ioctls: MIPS has NCCS 23 (48 bytes, speeds at
// 40/44) and the _IOC_READ 2 / _IOC_WRITE 4 encoding (kernel
// arch/mips/include/uapi/asm/termbits.h, ioctls.h, ioctl.h); x86 has
// NCCS 19 (44 bytes). libc's values, checked against the kernel's.
#[cfg(target_arch = "mips")]
const _: () = {
    assert!(std::mem::size_of::<libc::termios2>() == 48);
    assert!(std::mem::offset_of!(libc::termios2, c_ispeed) == 40);
    assert!(libc::TCGETS2 as u32 == 0x4030542a);
    assert!(libc::TCSETS2 as u32 == 0x8030542b);
};
#[cfg(target_arch = "x86_64")]
const _: () = {
    assert!(std::mem::size_of::<libc::termios2>() == 44);
    assert!(std::mem::offset_of!(libc::termios2, c_ispeed) == 36);
    assert!(libc::TCGETS2 as u32 == 0x802c542a);
    assert!(libc::TCSETS2 as u32 == 0x402c542b);
};

/// ioctl(fd, TCGETS2)
pub fn tcgets2(fd: RawFd) -> io::Result<libc::termios2> {
    // SAFETY: the kernel fills a termios2 of this arch's size
    unsafe {
        let mut t: libc::termios2 = std::mem::zeroed();
        if libc::ioctl(fd, libc::TCGETS2 as _, &mut t as *mut libc::termios2) != 0 {
            return Err(io::Error::last_os_error());
        }
        Ok(t)
    }
}

/// ioctl(fd, TCSETS2)
pub fn tcsets2(fd: RawFd, t: &libc::termios2) -> io::Result<()> {
    // SAFETY: the kernel reads a termios2 of this arch's size
    if unsafe { libc::ioctl(fd, libc::TCSETS2 as _, t as *const libc::termios2) } != 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

/// pyserial's ValueError (`_set_special_baudrate`), carried in an
/// io::Error: klippy's connect_uart doesn't catch it, so it ends the
/// connect ("Unhandled exception during connect").
#[derive(Debug)]
pub struct ValueError(pub String);

impl std::fmt::Display for ValueError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}
impl std::error::Error for ValueError {}

/// The ValueError text an open or reconfigure failed with, if any
pub fn value_error(e: &io::Error) -> Option<&str> {
    e.get_ref().and_then(|r| r.downcast_ref::<ValueError>()).map(|v| v.0.as_str())
}

/// pyserial's "Failed to set custom baud rate (250000): [Errno 25]
/// Inappropriate ioctl for device" as a ValueError
pub fn custom_baud_error(baud: u32, e: &io::Error) -> io::Error {
    let n = e.raw_os_error().unwrap_or(0);
    io::Error::other(ValueError(format!("{CUSTOM_BAUD_ERROR}{baud}): [Errno {n}] {}", py_strerror(n))))
}

/// The start of pyserial's custom baud rate error (serialhdl tells a
/// ValueError from its own errors by it)
pub const CUSTOM_BAUD_ERROR: &str = "Failed to set custom baud rate (";

/// pyserial `_reconfigure_port`'s raw mode on the flag words: cflag
/// CLOCAL|CREAD, no echo or canonical input, no output processing, no
/// input translation, 8N1, no flow control, VMIN=0, VTIME=0 (timeout=0).
fn raw_flags(iflag: &mut libc::tcflag_t, oflag: &mut libc::tcflag_t, cflag: &mut libc::tcflag_t,
             lflag: &mut libc::tcflag_t, cc: &mut [libc::cc_t]) {
    *cflag |= libc::CLOCAL | libc::CREAD;
    *lflag &= !(libc::ICANON | libc::ECHO | libc::ECHOE | libc::ECHOK | libc::ECHONL
        | libc::ISIG | libc::IEXTEN | libc::ECHOCTL | libc::ECHOKE);
    *oflag &= !(libc::OPOST | libc::ONLCR | libc::OCRNL);
    *iflag &= !(libc::INLCR | libc::IGNCR | libc::ICRNL | libc::IGNBRK | libc::IUCLC | libc::PARMRK);
    *cflag &= !libc::CSIZE;
    *cflag |= libc::CS8;
    *cflag &= !libc::CSTOPB;
    *iflag &= !(libc::INPCK | libc::ISTRIP);
    *cflag &= !(libc::PARENB | libc::PARODD | CMSPAR);
    *iflag &= !(libc::IXON | libc::IXOFF | libc::IXANY);
    *cflag &= !libc::CRTSCTS;
    cc[libc::VMIN] = 0;
    cc[libc::VTIME] = 0;
}

/// pyserial's SerialException for a failed termios.tcgetattr: "Could
/// not configure port: (25, 'Inappropriate ioctl for device')"
fn configure_error(e: io::Error) -> io::Error {
    let n = e.raw_os_error().unwrap_or(0);
    io::Error::new(e.kind(), format!("Could not configure port: ({n}, {})", kiln_py::repr_str(&py_strerror(n))))
}

/// serialposix.py CMSPAR on Linux
const CMSPAR: libc::tcflag_t = 0o10000000000;

/// glibc 2.42 cfsetispeed/cfsetospeed and tcsetattr's canonicalisation
/// for a speed with no Bxxx code: CBAUD and CIBAUD both BOTHER, the speed
/// in c_ispeed/c_ospeed (what Python's tcsetattr hands the kernel).
fn set_other_speed(t: &mut libc::termios2, speed: libc::speed_t) {
    t.c_cflag &= !(libc::CBAUD | libc::CIBAUD);
    t.c_cflag |= libc::BOTHER | (libc::BOTHER << libc::IBSHIFT);
    t.c_ispeed = speed;
    t.c_ospeed = speed;
}

/// pyserial `Serial._reconfigure_port` for a raw 8N1 port with timeout=0
/// at `baud`. A rate with a termios.Bxxx name takes one tcsetattr; any
/// other goes through BOTHER as pyserial does: tcsetattr with
/// ispeed = ospeed = BOTHER, then `_set_special_baudrate` (TCGETS2, CBAUD
/// cleared, BOTHER, c_ispeed = c_ospeed = baud, TCSETS2). Its failure is
/// pyserial's ValueError (see `value_error`).
pub fn configure_raw(fd: RawFd, baud: u32) -> io::Result<()> {
    if let Some(b) = baud_const(baud) {
        // SAFETY: tcgetattr/cfset*/tcsetattr on our fd and a zeroed struct
        unsafe {
            let mut t: libc::termios = std::mem::zeroed();
            if libc::tcgetattr(fd, &mut t) != 0 {
                return Err(configure_error(io::Error::last_os_error()));
            }
            raw_flags(&mut t.c_iflag, &mut t.c_oflag, &mut t.c_cflag, &mut t.c_lflag, &mut t.c_cc);
            libc::cfsetispeed(&mut t, b);
            libc::cfsetospeed(&mut t, b);
            if libc::tcsetattr(fd, libc::TCSANOW, &t) != 0 {
                return Err(io::Error::last_os_error());
            }
        }
        return Ok(());
    }
    // (libc's tcsetattr here is glibc's old one, without speed fields;
    // the termios2 ioctls give the kernel what Python's glibc 2.42 does)
    let mut t = tcgets2(fd).map_err(configure_error)?;
    raw_flags(&mut t.c_iflag, &mut t.c_oflag, &mut t.c_cflag, &mut t.c_lflag, &mut t.c_cc);
    let custom = !glibc_only_baud(baud);
    set_other_speed(&mut t, if custom { libc::BOTHER } else { baud });
    tcsets2(fd, &t)?;
    if custom {
        // serialposix.py `_set_special_baudrate`
        let special = || -> io::Result<()> {
            let mut t = tcgets2(fd)?;
            t.c_cflag &= !libc::CBAUD;
            t.c_cflag |= libc::BOTHER;
            t.c_ispeed = baud;
            t.c_ospeed = baud;
            tcsets2(fd, &t)
        };
        if let Err(e) = special() {
            return Err(custom_baud_error(baud, &e));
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
