//! The serial ports Kiln's extras open themselves (stage 7): the IFS on
//! stock firmware (ifs.py `_open`, /dev/ttyS4) and the weighing board
//! (ad5x_weight.py `_open`, /dev/ttyS7). Python opens the device with
//! `os.open(path, O_RDWR | O_NOCTTY | O_NONBLOCK)`, sets it raw 8N1 with
//! termios (iflag, oflag and lflag 0, cflag `CS8 | CREAD | CLOCAL`, both
//! speeds the baud's constant, c_cc as tcgetattr gave it), ignores a
//! termios.error, and registers the fd with the reactor; reads are
//! `os.read(fd, 4096)`, writes `os.write(fd, data)`, `tcflush` before a
//! request.
//!
//! A `Tty` is that fd, or a script (the live replay's: `TtyScript`, set
//! with `set_opener` for a path). The termios values are the libc crate's
//! for the target (MIPS has its own NCCS, c_cc positions and ioctl
//! numbers; nothing here is hard-coded). Devices under /dev/tty* are
//! refused unless kiln-host runs with --allow-device (live/pty.rs's
//! guard), but only when the path exists: a missing device fails with
//! the OSError Python gets (the oracle's sandbox has an empty /dev).

use std::cell::{Cell, RefCell};
use std::io;
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd, RawFd};

/// termios.tcflush's queue
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Flush {
    /// TCIFLUSH
    Input,
    /// TCIOFLUSH
    Both,
}

/// A scripted tty (the live replay's device model)
pub trait TtyScript {
    /// os.read(fd, n): Ok(0) is end of file (a hang-up), WouldBlock no
    /// data now
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize>;
    /// os.write(fd, data)
    fn write(&mut self, data: &[u8]) -> io::Result<usize>;
    /// termios.tcflush (the replay drops what is not read yet)
    fn flush(&mut self, queue: Flush);
    /// the fd the reactor polls for it (the replay's own end of a pipe or
    /// socketpair), if any
    fn poll_fd(&self) -> Option<RawFd> {
        None
    }
}

pub enum Tty {
    Real(OwnedFd),
    Scripted(Box<dyn TtyScript>),
}

/// Why `Tty::open` failed
#[derive(Debug)]
pub enum OpenError {
    /// Python's OSError from os.open
    Os(io::Error),
    /// kiln-host refused the device (--allow-device)
    Refused(String),
}

impl OpenError {
    /// str(e) of Python's OSError (`[Errno 2] No such file or directory:
    /// '/dev/ttyS7'`), or kiln-host's refusal
    pub fn py_str(&self, path: &str) -> String {
        match self {
            OpenError::Os(e) => kiln_serial::sys::py_oserror(e, path),
            OpenError::Refused(m) => m.clone(),
        }
    }
}

/// An opener for scripted ttys: Some for the paths it serves (Err: the
/// OSError os.open gives, e.g. ENOENT for a device that is not there)
pub type Opener = Box<dyn Fn(&str, u32) -> Option<io::Result<Box<dyn TtyScript>>>>;

thread_local! {
    static OPENER: RefCell<Option<Opener>> = const { RefCell::new(None) };
    static ALLOW_DEVICE: Cell<bool> = const { Cell::new(false) };
}

/// The live replay's scripted ttys (None: real devices only)
pub fn set_opener(f: Option<Opener>) {
    OPENER.with(|o| *o.borrow_mut() = f);
}

/// --allow-device (live mode's LiveStart)
pub fn set_allow_device(on: bool) {
    ALLOW_DEVICE.with(|a| a.set(on));
}

/// termios's Bnnn for the bauds ifs.py and ad5x_weight.py accept (their
/// BAUDS dicts: 9600, 19200, 57600, 115200, 230400)
pub fn baud_constant(baud: u32) -> Option<libc::speed_t> {
    Some(match baud {
        9600 => libc::B9600,
        19200 => libc::B19200,
        57600 => libc::B57600,
        115200 => libc::B115200,
        230400 => libc::B230400,
        _ => return None,
    })
}

/// The termios settings ifs.py and ad5x_weight.py give the port (on a
/// copy of tcgetattr's): raw 8N1, no flow control, c_cc untouched. The
/// cflag goes first, then the speeds (Python's tcsetattr: cfsetispeed,
/// cfsetospeed, so the CBAUD bits come from the speed).
pub fn raw_8n1(t: &mut libc::termios, speed: libc::speed_t) {
    t.c_iflag = 0;
    t.c_oflag = 0;
    t.c_cflag = libc::CS8 | libc::CREAD | libc::CLOCAL;
    t.c_lflag = 0;
    // SAFETY: plain struct updates
    unsafe {
        libc::cfsetispeed(t, speed);
        libc::cfsetospeed(t, speed);
    }
}

impl Tty {
    /// `_open()`: os.open, the termios settings (a termios.error is
    /// ignored, as Python does), tcflush when `flush` is Some (ifs.py:
    /// TCIOFLUSH; ad5x_weight.py: none at open). `baud` must be one of
    /// baud_constant's (Python: a KeyError, which the config's choices
    /// prevent).
    pub fn open(path: &str, baud: u32, flush: Option<Flush>) -> Result<Tty, OpenError> {
        if let Some(s) = OPENER.with(|o| o.borrow().as_ref().and_then(|f| f(path, baud))) {
            let mut t = Tty::Scripted(s.map_err(OpenError::Os)?);
            if let Some(q) = flush {
                t.flush(q);
            }
            return Ok(t);
        }
        if std::fs::symlink_metadata(path).is_ok() {
            crate::live::pty::check_serial_device(path, ALLOW_DEVICE.with(|a| a.get())).map_err(OpenError::Refused)?;
        }
        let cpath = std::ffi::CString::new(path).map_err(|_| OpenError::Os(io::Error::from_raw_os_error(libc::EINVAL)))?;
        // SAFETY: open(2) on a C string; the fd is owned below
        let fd = unsafe { libc::open(cpath.as_ptr(), libc::O_RDWR | libc::O_NOCTTY | libc::O_NONBLOCK | libc::O_CLOEXEC) };
        if fd < 0 {
            return Err(OpenError::Os(io::Error::last_os_error()));
        }
        // SAFETY: fd is a new descriptor of ours
        let fd = unsafe { OwnedFd::from_raw_fd(fd) };
        let speed = baud_constant(baud).expect("dev::tty: baud not in BAUDS");
        // SAFETY: tcgetattr/tcsetattr/tcflush on our fd and a zeroed struct
        unsafe {
            let mut t: libc::termios = std::mem::zeroed();
            if libc::tcgetattr(fd.as_raw_fd(), &mut t) == 0 {
                raw_8n1(&mut t, speed);
                if libc::tcsetattr(fd.as_raw_fd(), libc::TCSANOW, &t) == 0
                    && let Some(q) = flush
                {
                    libc::tcflush(fd.as_raw_fd(), queue(q));
                }
            }
        }
        Ok(Tty::Real(fd))
    }

    /// The fd to register with the reactor (register_fd), if any
    pub fn poll_fd(&self) -> Option<RawFd> {
        match self {
            Tty::Real(fd) => Some(fd.as_raw_fd()),
            Tty::Scripted(s) => s.poll_fd(),
        }
    }

    /// os.read(fd, buf.len())
    pub fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        match self {
            Tty::Real(fd) => {
                // SAFETY: read(2) into our buffer
                let n = unsafe { libc::read(fd.as_raw_fd(), buf.as_mut_ptr().cast(), buf.len()) };
                if n < 0 { Err(io::Error::last_os_error()) } else { Ok(n as usize) }
            }
            Tty::Scripted(s) => s.read(buf),
        }
    }

    /// os.write(fd, data): the bytes written (may be fewer, as os.write)
    pub fn write(&mut self, data: &[u8]) -> io::Result<usize> {
        match self {
            Tty::Real(fd) => {
                // SAFETY: write(2) from our buffer
                let n = unsafe { libc::write(fd.as_raw_fd(), data.as_ptr().cast(), data.len()) };
                if n < 0 { Err(io::Error::last_os_error()) } else { Ok(n as usize) }
            }
            Tty::Scripted(s) => s.write(data),
        }
    }

    /// termios.tcflush(fd, queue); a termios.error is ignored (both
    /// callers catch it)
    pub fn flush(&mut self, q: Flush) {
        match self {
            // SAFETY: tcflush on our fd
            Tty::Real(fd) => unsafe {
                libc::tcflush(fd.as_raw_fd(), queue(q));
            },
            Tty::Scripted(s) => s.flush(q),
        }
    }
}

fn queue(q: Flush) -> libc::c_int {
    match q {
        Flush::Input => libc::TCIFLUSH,
        Flush::Both => libc::TCIOFLUSH,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A pty pair: the master (the device side) and the slave's path
    fn pty() -> (OwnedFd, String) {
        // SAFETY: posix_openpt and friends on our own fd
        unsafe {
            let m = libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY);
            assert!(m >= 0);
            assert_eq!(libc::grantpt(m), 0);
            assert_eq!(libc::unlockpt(m), 0);
            let mut name = [0 as libc::c_char; 128];
            assert_eq!(libc::ptsname_r(m, name.as_mut_ptr(), name.len()), 0);
            let path = std::ffi::CStr::from_ptr(name.as_ptr()).to_string_lossy().into_owned();
            (OwnedFd::from_raw_fd(m), path)
        }
    }

    fn attrs(fd: RawFd) -> libc::termios {
        // SAFETY: tcgetattr into a zeroed struct
        unsafe {
            let mut t: libc::termios = std::mem::zeroed();
            assert_eq!(libc::tcgetattr(fd, &mut t), 0);
            t
        }
    }

    /// ifs.py's _open on a pty (as the fake IFS on the rig): the settings
    /// read back, c_cc as before, bytes both ways, EAGAIN when empty, the
    /// input flush
    #[test]
    fn open_pty_raw() {
        let (master, path) = pty();
        let before = {
            // the slave's c_cc before the open (Python leaves them)
            let c = std::ffi::CString::new(path.clone()).unwrap();
            // SAFETY: open/close of the slave to read its attributes
            unsafe {
                let fd = libc::open(c.as_ptr(), libc::O_RDWR | libc::O_NOCTTY);
                let t = attrs(fd);
                libc::close(fd);
                t
            }
        };
        set_allow_device(false);
        let mut t = Tty::open(&path, 115200, Some(Flush::Both)).unwrap();
        let fd = t.poll_fd().unwrap();
        let a = attrs(fd);
        assert_eq!((a.c_iflag, a.c_oflag, a.c_lflag), (0, 0, 0));
        // the speed bits apart (glibc's cfsetispeed also sets CIBAUD, as
        // for Python)
        assert_eq!(a.c_cflag & !(libc::CBAUD | libc::CIBAUD), libc::CS8 | libc::CREAD | libc::CLOCAL);
        // SAFETY: cfget*speed on a copy
        unsafe {
            assert_eq!(libc::cfgetospeed(&a), libc::B115200);
            assert_eq!(libc::cfgetispeed(&a), libc::B115200);
        }
        assert_eq!(a.c_cc, before.c_cc);
        // non-blocking: nothing to read yet
        let mut buf = [0u8; 4096];
        assert_eq!(t.read(&mut buf).unwrap_err().kind(), io::ErrorKind::WouldBlock);
        assert_eq!(t.write(b"F13\r\n").unwrap(), 5);
        let mut got = [0u8; 16];
        // SAFETY: read(2) on the master
        let n = unsafe { libc::read(master.as_raw_fd(), got.as_mut_ptr().cast(), got.len()) };
        // raw: no "\n" -> "\r\n" (oflag 0)
        assert_eq!(&got[..n as usize], b"F13\r\n");
        // SAFETY: write(2) on the master
        unsafe { libc::write(master.as_raw_fd(), b"ok\r\n".as_ptr().cast(), 4) };
        std::thread::sleep(std::time::Duration::from_millis(20));
        let n = t.read(&mut buf).unwrap();
        // raw: "\r" stays (iflag 0, no ICRNL)
        assert_eq!(&buf[..n], b"ok\r\n");
        // SAFETY: as above
        unsafe { libc::write(master.as_raw_fd(), b"stale".as_ptr().cast(), 5) };
        std::thread::sleep(std::time::Duration::from_millis(20));
        t.flush(Flush::Input);
        assert_eq!(t.read(&mut buf).unwrap_err().kind(), io::ErrorKind::WouldBlock);
    }

    #[test]
    fn open_errors() {
        set_allow_device(false);
        let e = Tty::open("/nonexistent/ttyS7", 9600, None).err().unwrap();
        assert_eq!(e.py_str("/nonexistent/ttyS7"), "[Errno 2] No such file or directory: '/nonexistent/ttyS7'");
        // an existing device under /dev/tty*: refused without --allow-device
        if std::path::Path::new("/dev/tty").exists() {
            let e = Tty::open("/dev/tty", 9600, None).err().unwrap();
            assert!(matches!(e, OpenError::Refused(_)), "{e:?}");
        }
        assert_eq!(baud_constant(250000), None);
    }

    struct Script {
        out: std::rc::Rc<RefCell<Vec<u8>>>,
        flushed: std::rc::Rc<Cell<u32>>,
    }

    impl TtyScript for Script {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            buf[..2].copy_from_slice(b"ok");
            Ok(2)
        }
        fn write(&mut self, data: &[u8]) -> io::Result<usize> {
            self.out.borrow_mut().extend_from_slice(data);
            Ok(data.len())
        }
        fn flush(&mut self, _q: Flush) {
            self.flushed.set(self.flushed.get() + 1);
        }
    }

    #[test]
    fn scripted() {
        let out = std::rc::Rc::new(RefCell::new(Vec::new()));
        let flushed = std::rc::Rc::new(Cell::new(0));
        let (o, f) = (out.clone(), flushed.clone());
        set_opener(Some(Box::new(move |path, baud| {
            match path {
                "/dev/ttyS4" if baud == 115200 => Some(Ok(Box::new(Script { out: o.clone(), flushed: f.clone() }) as Box<dyn TtyScript>)),
                "/dev/ttyS7" => Some(Err(io::Error::from_raw_os_error(libc::ENOENT))),
                _ => None,
            }
        })));
        let mut t = Tty::open("/dev/ttyS4", 115200, Some(Flush::Both)).unwrap();
        assert_eq!(flushed.get(), 1);
        t.write(b"F21\r\n").unwrap();
        let mut buf = [0u8; 8];
        assert_eq!(t.read(&mut buf).unwrap(), 2);
        assert_eq!(&out.borrow()[..], b"F21\r\n");
        assert!(t.poll_fd().is_none());
        // a scripted open that fails: Python's OSError
        let e = Tty::open("/dev/ttyS7", 9600, None).err().unwrap();
        assert_eq!(e.py_str("/dev/ttyS7"), "[Errno 2] No such file or directory: '/dev/ttyS7'");
        // other paths are real ones
        assert!(Tty::open("/nonexistent/x", 115200, None).is_err());
        set_opener(None);
    }
}
