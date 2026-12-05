//! sys::open_serial's baud rates against pyserial 3.5's (serialposix.py
//! `_reconfigure_port`, `_set_special_baudrate`) on a pty, read back with
//! TCGETS2.
//!
//! MIPS: the image's own Python 3.14, glibc 2.42 and pyserial with Kiln's
//! patch 0001 (Buildroot's per-package python-serial target) under
//! qemu-mipsel-static -cpu P5600, the same pty, read back with the MIPS
//! TCGETS2 (0x4030542A); every termios2 word and c_cc byte as below:
//!
//!   250000  cflag 0o2000014260 (BOTHER<<IBSHIFT|BOTHER|CLOCAL|CREAD|CS8)
//!   230400  cflag 0o2000614263 (CIBAUD BOTHER, B230400)
//!   7200    cflag 0o2000014260
//!   2400    cflag 0o2604273    (CIBAUD B2400, B2400)
//!   1234567 cflag 0o2000014260
//!   speeds = baud; iflag, oflag, lflag 0; c_cc[VMIN] = c_cc[VTIME] = 0
//!
//! x86-64: CPython 3.14 with pyserial 3.5 (glibc 2.44, native kernel):
//! the same with CIBAUD 0 (cflag 0o14260, 0o14263, 0o14260, 0o4273,
//! 0o14260); CIBAUD isn't compared there (B0 there means "as output").
//!
//! (issue #109: an [mcu] on USB-CDC with no baud: gets klippy's 250000)

use kiln_serial::sys;
use std::ffi::CStr;

/// A pty pair: (master fd, slave path)
fn pty() -> (i32, String) {
    // SAFETY: posix_openpt/grantpt/unlockpt/ptsname on our own fd
    unsafe {
        let m = libc::posix_openpt(libc::O_RDWR | libc::O_NOCTTY | libc::O_CLOEXEC);
        assert!(m >= 0, "posix_openpt");
        assert_eq!(libc::grantpt(m), 0);
        assert_eq!(libc::unlockpt(m), 0);
        let mut name = [0 as libc::c_char; 128];
        assert_eq!(libc::ptsname_r(m, name.as_mut_ptr(), name.len()), 0);
        (m, CStr::from_ptr(name.as_ptr()).to_str().unwrap().to_string())
    }
}

/// open_serial at `baud`, then the port's termios2
fn open_at(baud: u32) -> libc::termios2 {
    let (m, path) = pty();
    let fd = sys::open_serial(&path, baud, true).unwrap_or_else(|e| panic!("open at {baud}: {e}"));
    let t = sys::tcgets2(fd).expect("TCGETS2");
    sys::close(fd);
    sys::close(m);
    t
}

/// `x86` and `mips`: the cflag CPython left the pty with (header); on
/// x86-64 without CIBAUD, on MIPS the whole word
fn check(baud: u32, cbaud: libc::tcflag_t, x86: libc::tcflag_t, mips: libc::tcflag_t) {
    let t = open_at(baud);
    assert_eq!(t.c_cflag & libc::CBAUD, cbaud, "{baud}: CBAUD");
    assert_eq!(t.c_ispeed, baud, "{baud}: c_ispeed");
    assert_eq!(t.c_ospeed, baud, "{baud}: c_ospeed");
    // pyserial's raw mode, as CPython left the same pty
    assert_eq!(t.c_cflag & !libc::CIBAUD, cbaud | libc::CLOCAL | libc::CREAD | libc::CS8, "{baud}: cflag");
    assert_eq!((t.c_iflag, t.c_oflag, t.c_lflag), (0, 0, 0), "{baud}: iflag, oflag, lflag");
    assert_eq!((t.c_cc[libc::VMIN], t.c_cc[libc::VTIME]), (0, 0), "{baud}: VMIN, VTIME");
    #[cfg(target_arch = "x86_64")]
    assert_eq!(t.c_cflag & !libc::CIBAUD, x86, "{baud}: cflag as CPython's");
    #[cfg(target_arch = "mips")]
    assert_eq!(t.c_cflag, mips, "{baud}: cflag as the image's Python's");
    let _ = (x86, mips);
}

/// Klipper's default for an [mcu] with no baud: pyserial's custom path
#[test]
fn baud_250000_bother() {
    check(250000, libc::BOTHER, 0o14260, 0o2000014260);
}

/// any other rate without a termios name
#[test]
fn baud_custom_bother() {
    check(1234567, libc::BOTHER, 0o14260, 0o2000014260);
}

/// termios.B230400 (the AD5X boards' rate): the Bxxx code
#[test]
fn baud_230400_code() {
    check(230400, libc::B230400, 0o14263, 0o2000614263);
}

/// stk500v2_leave's 2400
#[test]
fn baud_2400_code() {
    check(2400, libc::B2400, 0o4273, 0o2604273);
}

/// termios.B7200 exists only with glibc 2.42 (the image's): no code,
/// glibc sets BOTHER itself
#[test]
fn baud_7200_glibc_name() {
    check(7200, libc::BOTHER, 0o14260, 0o2000014260);
}

/// stk500v2_leave goes 2400, 115200 and back to the custom rate: the
/// port ends at 250000 again (it stayed at 115200 before issue #109)
#[test]
fn custom_rate_after_code_rate() {
    let (m, path) = pty();
    let fd = sys::open_serial(&path, 250000, true).unwrap();
    sys::configure_raw(fd, 2400).unwrap();
    sys::configure_raw(fd, 115200).unwrap();
    assert_eq!(sys::tcgets2(fd).unwrap().c_cflag & libc::CBAUD, libc::B115200);
    sys::configure_raw(fd, 250000).unwrap();
    let t = sys::tcgets2(fd).unwrap();
    assert_eq!((t.c_cflag & libc::CBAUD, t.c_ispeed, t.c_ospeed), (libc::BOTHER, 250000, 250000));
    sys::close(fd);
    sys::close(m);
}

/// pyserial on a file that is no tty: SerialException from tcgetattr,
/// "Could not configure port: (25, 'Inappropriate ioctl for device')"
#[test]
fn not_a_tty() {
    let dir = std::env::temp_dir().join(format!("kiln-serial-baud-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("notatty");
    std::fs::write(&path, b"").unwrap();
    let p = path.to_str().unwrap();
    for baud in [250000, 230400] {
        let e = sys::open_serial(p, baud, true).unwrap_err();
        assert_eq!(sys::py_serial_error(p, &e), "Could not configure port: (25, 'Inappropriate ioctl for device')");
        assert!(sys::value_error(&e).is_none());
    }
    std::fs::remove_dir_all(&dir).unwrap();
}

/// pyserial's ValueError text for a failed TCGETS2/TCSETS2
#[test]
fn custom_baud_error_text() {
    let e = sys::custom_baud_error(250000, &std::io::Error::from_raw_os_error(libc::ENOTTY));
    assert_eq!(sys::value_error(&e), Some("Failed to set custom baud rate (250000): [Errno 25] Inappropriate ioctl for device"));
    assert_eq!(e.to_string(), "Failed to set custom baud rate (250000): [Errno 25] Inappropriate ioctl for device");
    let err = kiln_serial::serialhdl::Error(e.to_string());
    assert!(kiln_serial::serialhdl::is_value_error(&err));
}
