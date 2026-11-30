//! webhooks.py's ServerSocket on kiln-reactor (live mode's -a): the
//! listening socket and every client's fd on the reactor's poll
//! (_handle_accept, ClientConnection's register_fd with process_received
//! and _do_send, set_fd_wake), each request's _process_request as a
//! reactor callback (pkg_w::schedule_request), and klippy:disconnect.
//!
//! Guards (kiln-host runs next to Python klippy): the path
//! /tmp/klippy_uds (Python klippy's) is refused, so is any path where a
//! connect() succeeds (someone serves there), and a socket file kiln-host
//! didn't create is never removed (klippy's _remove_socket_file would): a
//! path that exists is refused. The file kiln-host made is removed at
//! klippy:disconnect.

use std::os::fd::AsRawFd;
use std::os::unix::net::{UnixListener, UnixStream};
use std::rc::Rc;

use kiln_serial::log;

use super::pkg_w::{self, Sock};
use crate::printer::Host;
use crate::webhooks::ConnId;

/// Python klippy's API socket: never kiln-host's
pub const KLIPPY_UDS: &str = "/tmp/klippy_uds";

pub struct Listener {
    pub sock: UnixListener,
    pub path: String,
    pub fd: kiln_reactor::FdHandle<Host>,
}

/// The guards: Err is why the path is refused
pub fn check_path(path: &str) -> Result<(), String> {
    let p = std::path::Path::new(path);
    if p == std::path::Path::new(KLIPPY_UDS) {
        return Err(format!("refusing the API socket {path}: it is Python klippy's"));
    }
    if UnixStream::connect(p).is_ok() {
        return Err(format!("refusing the API socket {path}: a server answers there"));
    }
    if std::fs::symlink_metadata(p).is_ok() {
        return Err(format!("refusing the API socket {path}: the file exists and kiln-host only removes the sockets it made"));
    }
    Ok(())
}

/// ServerSocket.__init__: with an api server and no file input, the
/// listening socket on the reactor
pub fn start(h: &mut Host) -> Result<(), String> {
    let args = h.printer.get_start_args();
    let Some(path) = args.get("apiserver").cloned() else { return Ok(()) };
    if path.is_empty() || args.contains_key("debuginput") {
        // Do not enable server
        return Ok(());
    }
    listen(h, &path)?;
    // the handlers ServerSocket registers
    crate::load::on(&mut h.printer, "klippy:disconnect", |h, _| {
        handle_disconnect(h);
        Ok(())
    });
    crate::load::on(&mut h.printer, "klippy:analyze_shutdown", |h, _| {
        pkg_w::with_api(h, |a, h| a.analyze_shutdown(h));
        Ok(())
    });
    Ok(())
}

/// The listening socket at `path` (the guards first) on the reactor
pub fn listen(h: &mut Host, path: &str) -> Result<(), String> {
    check_path(path)?;
    let sock = UnixListener::bind(path).map_err(|e| format!("{path}: {e}"))?;
    sock.set_nonblocking(true).map_err(|e| e.to_string())?;
    // ---- L ----
    // (the restart loop's next Printer may remove it: this process made it)
    crate::live::pty::note_created(path);
    // ---- L end ----
    let fd = h.reactor.register_fd("_handle_accept", sock.as_raw_fd(), Rc::new(handle_accept), None);
    h.pkg_w.server = Some(Listener { sock, path: path.to_string(), fd });
    Ok(())
}

/// The listener off the reactor and its socket file removed (the one
/// kiln-host made); the clients stay
pub fn stop_listening(h: &mut Host) {
    if let Some(l) = h.pkg_w.server.take() {
        h.reactor.unregister_fd(&l.fd);
        if crate::live::pty::was_created(&l.path) {
            let _ = std::fs::remove_file(&l.path);
        }
    }
}

// ServerSocket._handle_accept
fn handle_accept(h: &mut Host, _eventtime: f64) {
    let Some(l) = &h.pkg_w.server else { return };
    let stream = match l.sock.accept() {
        Ok((s, _)) => s,
        Err(_) => return,
    };
    if stream.set_nonblocking(true).is_err() {
        return;
    }
    add_client(h, stream);
}

/// ServerSocket._handle_accept's ClientConnection for an accepted
/// (non-blocking) stream (the live replay's API clients too)
pub fn add_client(h: &mut Host, stream: UnixStream) -> ConnId {
    let uid = pkg_w::new_uid(h);
    // ClientConnection.__init__: register_fd(fileno, process_received, _do_send)
    let read: kiln_reactor::FdFn<Host> = Rc::new(move |h: &mut Host, eventtime| process_received(h, uid, eventtime));
    let write: kiln_reactor::FdFn<Host> = Rc::new(move |h: &mut Host, _| pkg_w::with_api(h, |a, h| a.server.do_send(h, uid)));
    let fd = h.reactor.register_fd("process_received", stream.as_raw_fd(), read, Some(write));
    h.pkg_w.socks.push(Sock { uid, stream, fd: Some(fd) });
    pkg_w::with_api(h, |a, h| a.server.accept(h, uid));
    uid
}

// ClientConnection.process_received
fn process_received(h: &mut Host, uid: ConnId, eventtime: f64) {
    let reqs = pkg_w::with_api(h, |a, h| a.server.process_received(h, uid, eventtime));
    for wr in reqs {
        pkg_w::schedule_request(h, wr, None);
    }
}

// ServerSocket._handle_disconnect
fn handle_disconnect(h: &mut Host) {
    let uids: Vec<ConnId> = pkg_w::with_api(h, |a, _| a.server.clients.iter().map(|c| c.uid).collect());
    for uid in uids {
        pkg_w::with_api(h, |a, h| a.server.close(h, uid));
    }
    if let Some(l) = h.pkg_w.server.take() {
        h.reactor.unregister_fd(&l.fd);
        // the socket file kiln-host made
        if !crate::live::pty::was_created(&l.path) {
            return;
        }
        if let Err(e) = std::fs::remove_file(&l.path) {
            log::info(&format!("webhooks: Unable to delete socket file '{}': {e}", l.path));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn guards() {
        assert!(check_path(KLIPPY_UDS).unwrap_err().contains("Python klippy's"));
        let dir = std::env::temp_dir().join(format!("kiln-api-guard-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join("api.sock");
        let ps = p.to_str().unwrap().to_string();
        assert_eq!(check_path(&ps), Ok(()));
        // a server answers there
        let l = UnixListener::bind(&p).unwrap();
        let r = check_path(&ps);
        assert!(matches!(&r, Err(e) if e.contains("a server answers")), "{r:?}");
        drop(l);
        // a stale socket file (nobody listens): not removed, refused. Its
        // own path, never listened on (see live::pty's stale_socket_file)
        let q = dir.join("stale.sock");
        let qs = q.to_str().unwrap().to_string();
        crate::live::pty::tests::stale_socket_file(&q);
        let r = check_path(&qs);
        assert!(matches!(&r, Err(e) if e.contains("the file exists")), "{r:?}");
        assert!(q.exists());
        std::fs::remove_file(&q).unwrap();
        std::fs::write(&q, b"x").unwrap();
        assert!(check_path(&qs).unwrap_err().contains("the file exists"));
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
