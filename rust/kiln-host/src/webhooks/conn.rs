//! webhooks.py's ClientConnection and ServerSocket: the framing (4096-byte
//! reads split on \x03), the request log, client info, the send buffer
//! and partial sends. The socket, the fd registration and the reactor
//! callbacks are the WebHost's (part 2 puts them on kiln-reactor).

use std::collections::VecDeque;

use super::{ConnId, WebHost};
use crate::pyval::{self, PyVal};
use crate::webhooks::request::WebRequest;

/// webhooks.REQUEST_LOG_SIZE
pub const REQUEST_LOG_SIZE: usize = 20;

pub const EBADF: i32 = 9;
pub const EAGAIN: i32 = 11;
/// EWOULDBLOCK is EAGAIN on Linux (MIPS too)
pub const EWOULDBLOCK: i32 = EAGAIN;

/// ClientConnection.set_client_info (client_info None: the rollover
/// entry removed)
pub fn set_client_info(host: &mut dyn WebHost, uid: ConnId, client_info: Option<&PyVal>, state_msg: Option<&str>) {
    let state_msg = match state_msg {
        Some(m) => m.to_string(),
        None => format!("Client info {}", client_info.map_or("None".into(), pyval::repr)),
    };
    host.log_info(&format!("webhooks client {}: {}", uid, state_msg));
    let log_id = format!("webhooks {}", uid);
    match client_info {
        None => host.set_rollover_info(&log_id, None),
        Some(ci) => {
            let msg = format!("webhooks client {}: {}", uid, pyval::repr(ci));
            host.set_rollover_info(&log_id, Some(&msg));
        }
    }
}

/// webhooks.ClientConnection (one open connection)
#[derive(Debug)]
pub struct ClientConnection {
    pub uid: ConnId,
    partial_data: Vec<u8>,
    send_buffer: Vec<u8>,
    pub is_blocking: bool,
    pub blocking_count: i32,
    request_log: VecDeque<(f64, Vec<u8>)>,
}

impl ClientConnection {
    /// ClientConnection.__init__ (after register_fd)
    pub fn new(uid: ConnId, host: &mut dyn WebHost) -> ClientConnection {
        let c = ClientConnection {
            uid,
            partial_data: Vec::new(),
            send_buffer: Vec::new(),
            is_blocking: false,
            blocking_count: 0,
            request_log: VecDeque::with_capacity(REQUEST_LOG_SIZE),
        };
        set_client_info(host, uid, Some(&PyVal::str("?")), Some("New connection"));
        c
    }

    /// dump_request_log
    pub fn dump_request_log(&self, host: &mut dyn WebHost) {
        let mut out = vec![format!("Dumping {} requests for client {}", self.request_log.len(), self.uid)];
        for (eventtime, request) in &self.request_log {
            out.push(format!("Received {}: {}", kiln_py::fmt_f(*eventtime, 6), kiln_py::repr_bytes(request)));
        }
        host.log_info(&out.join("\n"));
    }

    /// process_received after the read: the complete requests (each
    /// logged) decoded; a request that doesn't decode is logged and
    /// skipped. The caller registers a callback per request
    /// (_process_request).
    pub fn received(&mut self, host: &mut dyn WebHost, data: &[u8], eventtime: f64) -> Vec<WebRequest> {
        let mut parts: Vec<&[u8]> = data.split(|&c| c == 0x03).collect();
        let last = parts.pop().unwrap_or(&[]);
        let mut first = Some(std::mem::take(&mut self.partial_data));
        let mut out = Vec::new();
        for part in parts {
            let req = match first.take() {
                Some(mut p) => {
                    p.extend_from_slice(part);
                    p
                }
                None => part.to_vec(),
            };
            self.log_request(eventtime, req.clone());
            match WebRequest::new(self.uid, &req) {
                Ok(wr) => out.push(wr),
                Err(e) => host.log_exception(
                    &format!("webhooks: Error decoding Server Request {}", kiln_py::repr_bytes(&req)),
                    &e,
                ),
            }
        }
        self.partial_data = match first {
            Some(mut p) => {
                p.extend_from_slice(last);
                p
            }
            None => last.to_vec(),
        };
        out
    }

    fn log_request(&mut self, eventtime: f64, req: Vec<u8>) {
        if self.request_log.len() == REQUEST_LOG_SIZE {
            self.request_log.pop_front();
        }
        self.request_log.push_back((eventtime, req));
    }

    /// send's buffer part: `send_buffer += jmsg + b"\x03"`; true if
    /// _do_send should run now (not blocking)
    pub fn queue(&mut self, jmsg: &[u8]) -> bool {
        self.send_buffer.extend_from_slice(jmsg);
        self.send_buffer.push(0x03);
        !self.is_blocking
    }

    pub fn send_buffer(&self) -> &[u8] {
        &self.send_buffer
    }

    /// _do_send after sock.send: `sent` bytes went out (0 for EAGAIN).
    /// Returns the fd wake change to make, if any: (readable, writable).
    pub fn sent(&mut self, sent: usize) -> Option<(bool, bool)> {
        let mut wake = None;
        if sent < self.send_buffer.len() {
            if !self.is_blocking {
                wake = Some((false, true));
                self.is_blocking = true;
                self.blocking_count = 5;
            }
        } else if self.is_blocking {
            wake = Some((true, false));
            self.is_blocking = false;
        }
        self.send_buffer.drain(..sent.min(self.send_buffer.len()));
        wake
    }
}

/// webhooks.ServerSocket's client table and ClientConnection's socket
/// side (the open connections in accept order; a closed one is gone)
#[derive(Debug, Default)]
pub struct Server {
    pub clients: Vec<ClientConnection>,
}

impl Server {
    pub fn get(&self, uid: ConnId) -> Option<&ClientConnection> {
        self.clients.iter().find(|c| c.uid == uid)
    }
    pub fn get_mut(&mut self, uid: ConnId) -> Option<&mut ClientConnection> {
        self.clients.iter_mut().find(|c| c.uid == uid)
    }
    /// ClientConnection.is_closed
    pub fn is_closed(&self, uid: ConnId) -> bool {
        self.get(uid).is_none()
    }

    /// _handle_accept: a new connection
    pub fn accept(&mut self, host: &mut dyn WebHost, uid: ConnId) {
        let c = ClientConnection::new(uid, host);
        self.clients.push(c);
    }

    /// ClientConnection.close (and ServerSocket.pop_client)
    pub fn close(&mut self, host: &mut dyn WebHost, uid: ConnId) {
        let Some(i) = self.clients.iter().position(|c| c.uid == uid) else { return };
        set_client_info(host, uid, None, Some("Disconnected"));
        host.unregister_fd(uid);
        host.sock_close(uid);
        self.clients.remove(i);
    }

    /// process_received: one read of up to 4096 bytes; EOF closes
    pub fn process_received(&mut self, host: &mut dyn WebHost, uid: ConnId, eventtime: f64) -> Vec<WebRequest> {
        if self.is_closed(uid) {
            return Vec::new();
        }
        let data = match host.sock_recv(uid, 4096) {
            Ok(d) => d,
            // a bad file descriptor: closed by the data check
            Err(EBADF) => Vec::new(),
            Err(_) => return Vec::new(),
        };
        if data.is_empty() {
            self.close(host, uid);
            return Vec::new();
        }
        self.get_mut(uid).unwrap().received(host, &data, eventtime)
    }

    /// _do_send
    pub fn do_send(&mut self, host: &mut dyn WebHost, uid: ConnId) {
        let Some(c) = self.get_mut(uid) else { return };
        let sent = match host.sock_send(uid, &c.send_buffer) {
            Ok(n) => n,
            Err(e) if e == EAGAIN || e == EWOULDBLOCK => 0,
            Err(_) => {
                host.log_info(&format!("webhooks: socket write error {}", uid));
                self.close(host, uid);
                return;
            }
        };
        if let Some((r, w)) = c.sent(sent) {
            host.set_fd_wake(uid, r, w);
        }
    }

    /// _handle_analyze_shutdown: every client's request log
    pub fn dump_request_logs(&self, host: &mut dyn WebHost) {
        for c in &self.clients {
            c.dump_request_log(host);
        }
    }

    /// ServerSocket.stats (once per second): unresponsive clients closed
    pub fn stats(&mut self, host: &mut dyn WebHost) -> (bool, String) {
        let uids: Vec<ConnId> = self.clients.iter().map(|c| c.uid).collect();
        for uid in uids {
            let Some(c) = self.get_mut(uid) else { continue };
            if c.is_blocking {
                c.blocking_count -= 1;
                if c.blocking_count < 0 {
                    host.log_info(&format!("Closing unresponsive client {}", uid));
                    self.close(host, uid);
                }
            }
        }
        (false, String::new())
    }
}
