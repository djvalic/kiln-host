//! webhooks.py's QueryStatusHelper: objects/list, objects/query and
//! objects/subscribe, over a `StatusSource`.
//!
//! _do_query as Klipper v0.14 runs it (c8d9a79e5 and the two before it):
//! one get_status per object per round (shared by every query and client
//! in the round), each object's changes against `last_query` (the previous
//! round's statuses) worked out once with Python's `!=` and `==` (the same
//! status object again is no change; 1 == 1.0 == True; a NaN of another
//! object always is one); a field gone from the status is sent as None. A
//! query gets the fields it asked for, all of them for None; a
//! subscription with None gets every changed field, also fields a status
//! gains later (the request's `objects` dict is no longer changed in
//! place).

use std::cell::RefCell;
use std::rc::Rc;

use super::request::{dict_get, dict_set, WebRequest};
use super::{ConnId, WebErr};
use crate::pyval::PyVal;

/// webhooks.SUBSCRIPTION_REFRESH_TIME
pub const SUBSCRIPTION_REFRESH_TIME: f64 = 0.25;
/// reactor.NEVER
pub const NEVER: f64 = 9999999999999999.;

/// The printer objects as webhooks sees them
pub trait StatusSource {
    /// `[n for n, o in printer.lookup_objects() if hasattr(o, 'get_status')]`
    fn status_objects(&self) -> Vec<String>;
    /// `po.get_status(eventtime)`, None for no object of that name or an
    /// object without get_status. The same `Rc` returned again is the same
    /// Python object (the identity shortcuts of `!=`).
    fn get_status(&mut self, name: &str, eventtime: f64) -> Option<Rc<PyVal>>;
}

/// The request's `objects` dict: (name, items or None), shared by the
/// pending query and the subscription made from it
pub type Objects = Rc<RefCell<Vec<(String, Option<Vec<PyVal>>)>>>;

/// A query waiting for _do_query (complete.wait())
pub type Ticket = u64;

struct Sub {
    conn: ConnId,
    objects: Objects,
    template: Rc<PyVal>,
}

struct PendingQuery {
    ticket: Ticket,
    objects: Objects,
}

/// What a _do_query round sends: to a subscribed client now
/// (cconn.send), or a waiting query's result (complete.complete)
#[derive(Debug)]
pub enum QueryOut {
    Send(ConnId, PyVal),
    Complete(Ticket, PyVal),
}

/// A query started by _handle_query, to finish after its round
pub struct Started {
    pub ticket: Ticket,
    /// the query timer must be registered now (reactor.NOW)
    pub register_timer: bool,
}

#[derive(Default)]
pub struct QueryStatusHelper {
    clients: Vec<Sub>,
    pending_queries: Vec<PendingQuery>,
    /// query_timer is not None
    pub timer_active: bool,
    last_query: Vec<(String, Rc<PyVal>)>,
    /// tickets waiting in _handle_query: (ticket, objects, template, subscribe)
    waiting: Vec<(Ticket, Objects, PyVal, bool)>,
    next_ticket: Ticket,
}

/// `res != lres`: dict_equal, each value by identity or == (the same
/// status object again is no change, even with a NaN in it)
fn changed(rd: &PyVal, prev: &PyVal) -> bool {
    #[cfg(feature = "wrong-api")]
    {
        if crate::pyval::wrong_api("is") {
            return !std::ptr::eq(rd, prev);
        }
        if crate::pyval::wrong_api("eq") {
            return format!("{rd:?}") != format!("{prev:?}");
        }
    }
    !rd.py_eq_bool(prev)
}

fn empty_dict() -> Rc<PyVal> {
    Rc::new(PyVal::Dict(Vec::new()))
}

/// `d.get(key)`, trying entry `at` first: a round asks an object's items
/// in the order of its status' keys, so that is nearly always the one.
/// The same answer as dict_get: a status' keys are unique (a dict).
fn dict_get_at<'a>(d: &'a [(PyVal, PyVal)], key: &PyVal, at: usize) -> Option<&'a PyVal> {
    if let Some((k, v)) = d.get(at)
        && k.py_eq_bool(key)
    {
        return Some(v);
    }
    dict_get(d, key)
}

/// The position of `key` in `d`, trying `at` first
fn dict_pos_at(d: &[(PyVal, PyVal)], key: &PyVal, at: usize) -> Option<usize> {
    if let Some((k, _)) = d.get(at)
        && k.py_eq_bool(key)
    {
        return Some(at);
    }
    d.iter().position(|(k, _)| k.py_eq_bool(key))
}

/// The entry named `name`, trying `at` first (each round queries the
/// objects in the order of the last one)
fn find_at<'a, T>(v: &'a [(String, T)], name: &str, at: usize) -> Option<&'a T> {
    if let Some((n, x)) = v.get(at)
        && n == name
    {
        return Some(x);
    }
    v.iter().find(|(n, _)| n == name).map(|(_, x)| x)
}

impl QueryStatusHelper {
    /// _handle_list
    pub fn handle_list(&self, src: &dyn StatusSource, wr: &mut WebRequest) -> Result<(), WebErr> {
        let objects = src.status_objects().into_iter().map(PyVal::Str).collect();
        wr.send(PyVal::dict(vec![("objects", PyVal::List(objects))]))
    }

    /// _handle_query up to complete.wait()
    pub fn handle_query(&mut self, wr: &WebRequest, is_subscribe: bool) -> Result<Started, WebErr> {
        let PyVal::Dict(objects) = wr.get_dict("objects", None)? else { unreachable!() };
        // Validate subscription format
        let invalid = || WebErr::Command("Invalid argument".into());
        let mut objs = Vec::with_capacity(objects.len());
        for (k, v) in &objects {
            let PyVal::Str(name) = k else { return Err(invalid()) };
            let items = match v {
                PyVal::None => None,
                PyVal::List(l) => {
                    if !l.iter().all(|ri| matches!(ri, PyVal::Str(_))) {
                        return Err(invalid());
                    }
                    Some(l.clone())
                }
                _ => return Err(invalid()),
            };
            objs.push((name.clone(), items));
        }
        let conn = wr.get_client_connection();
        let template = wr.get_dict("response_template", Some(PyVal::Dict(Vec::new())))?;
        if is_subscribe {
            self.clients.retain(|s| s.conn != conn);
        }
        let objects: Objects = Rc::new(RefCell::new(objs));
        self.next_ticket += 1;
        let ticket = self.next_ticket;
        self.pending_queries.push(PendingQuery { ticket, objects: objects.clone() });
        self.waiting.push((ticket, objects, template, is_subscribe));
        let register_timer = !self.timer_active;
        self.timer_active = true;
        Ok(Started { ticket, register_timer })
    }

    /// _handle_query after complete.wait(): the response, and the
    /// subscription made (`self.clients[cconn] = ...`)
    pub fn finish_query(&mut self, wr: &mut WebRequest, ticket: Ticket, msg: PyVal) -> Result<(), WebErr> {
        let i = self.waiting.iter().position(|w| w.0 == ticket).expect("query ticket");
        let (_, objects, template, is_subscribe) = self.waiting.remove(i);
        // web_request.send(msg): {'eventtime': ..., 'status': ...}
        wr.send(msg)?;
        if is_subscribe {
            let conn = wr.get_client_connection();
            let sub = Sub { conn, objects, template: Rc::new(template) };
            match self.clients.iter_mut().find(|s| s.conn == conn) {
                Some(s) => *s = sub,
                None => self.clients.push(sub),
            }
        }
        Ok(())
    }

    /// _do_query (Klipper v0.14, c8d9a79e5): one get_status per object
    /// of any pending query or subscription, the changes of each against
    /// `last_query` worked out once (a field gone from the status: None);
    /// the queries' results, then each subscription's share of the
    /// changes. The round's sends in order and the timer's next waketime
    /// (NEVER, the timer unregistered, when nothing was queried)
    pub fn do_query(
        &mut self,
        src: &mut dyn StatusSource,
        is_closed: &dyn Fn(ConnId) -> bool,
        eventtime: f64,
    ) -> (Vec<QueryOut>, f64) {
        let last_query = std::mem::take(&mut self.last_query);
        let pq_list = std::mem::take(&mut self.pending_queries);
        // cl_list = list(self.clients.values())
        let cl_list: Vec<(ConnId, Objects, Rc<PyVal>)> =
            self.clients.iter().map(|s| (s.conn, s.objects.clone(), s.template.clone())).collect();
        // Determine full list of printer objects to query (need_objs: the
        // queries' objects, then the clients', first place kept; a closed
        // client's too, as it is only dropped below)
        let mut need_objs: Vec<String> = Vec::new();
        for objects in pq_list.iter().map(|pq| &pq.objects).chain(cl_list.iter().map(|c| &c.1)) {
            for (name, _) in objects.borrow().iter() {
                if !need_objs.iter().any(|n| n == name) {
                    need_objs.push(name.clone());
                }
            }
        }
        // Query get_status() info for each requested printer object
        let mut query: Vec<(String, Rc<PyVal>)> = Vec::with_capacity(need_objs.len());
        let mut obj_changes: Vec<(String, Vec<(PyVal, PyVal)>)> = Vec::new();
        for (oi, obj_name) in need_objs.into_iter().enumerate() {
            let res = src.get_status(&obj_name, eventtime).unwrap_or_else(empty_dict);
            // Determine changes since last query (lres: {} when absent)
            let lres = find_at(&last_query, &obj_name, oi).cloned().unwrap_or_else(empty_dict);
            if changed(&res, &lres) {
                let (PyVal::Dict(res_d), PyVal::Dict(lres_d)) = (&*res, &*lres) else {
                    panic!("get_status of '{obj_name}' is not a dict")
                };
                let mut changes: Vec<(PyVal, PyVal)> = res_d.clone();
                for (j, (old_field, old_value)) in lres_d.iter().enumerate() {
                    match dict_get_at(res_d, old_field, j) {
                        None => dict_set(&mut changes, old_field.clone(), PyVal::None),
                        Some(v) if old_value.py_eq(v) => {
                            if let Some(k) = dict_pos_at(&changes, old_field, j) {
                                changes.remove(k);
                            }
                        }
                        Some(_) => {}
                    }
                }
                obj_changes.push((obj_name.clone(), changes));
            }
            query.push((obj_name, res));
        }
        let mut out = Vec::new();
        // Generate query responses
        for pq in pq_list {
            let mut cquery: Vec<(PyVal, PyVal)> = Vec::new();
            for (oi, (obj_name, req_items)) in pq.objects.borrow().iter().enumerate() {
                let res = find_at(&query, obj_name, oi).expect("queried");
                let v = match req_items {
                    None => (**res).clone(),
                    Some(items) => {
                        let PyVal::Dict(res_d) = &**res else { panic!("get_status of '{obj_name}' is not a dict") };
                        let mut d: Vec<(PyVal, PyVal)> = Vec::with_capacity(items.len());
                        for (j, ri) in items.iter().enumerate() {
                            let rd = dict_get_at(res_d, ri, j).cloned().unwrap_or(PyVal::None);
                            dict_set(&mut d, ri.clone(), rd);
                        }
                        PyVal::Dict(d)
                    }
                };
                dict_set(&mut cquery, PyVal::Str(obj_name.clone()), v);
            }
            let msg = PyVal::dict(vec![("eventtime", PyVal::Float(eventtime)), ("status", PyVal::Dict(cquery))]);
            out.push(QueryOut::Complete(pq.ticket, msg));
        }
        // Send updates on subscriptions
        for (cconn, subscription, template) in cl_list {
            if is_closed(cconn) {
                self.clients.retain(|s| s.conn != cconn);
                continue;
            }
            // Determine objs and fields to send to this client
            let sub = subscription.borrow();
            let mut cquery: Vec<(PyVal, PyVal)> = Vec::new();
            for (obj_name, changes) in &obj_changes {
                let req_items = sub.iter().find(|(n, _)| n == obj_name).map(|(_, r)| r.as_deref());
                let v = match req_items {
                    // subscription.get(obj_name, []): not subscribed
                    None | Some(Some([])) => continue,
                    Some(None) => changes.clone(),
                    Some(Some(items)) => {
                        let f: Vec<(PyVal, PyVal)> = changes.iter()
                            .filter(|(k, _)| items.iter().any(|ri| ri.py_eq_bool(k)))
                            .cloned().collect();
                        if f.is_empty() {
                            continue;
                        }
                        f
                    }
                };
                dict_set(&mut cquery, PyVal::Str(obj_name.clone()), PyVal::Dict(v));
            }
            // Send data
            if !cquery.is_empty() {
                let PyVal::Dict(mut tmp) = (*template).clone() else { unreachable!() };
                let params = PyVal::dict(vec![("eventtime", PyVal::Float(eventtime)), ("status", PyVal::Dict(cquery))]);
                dict_set(&mut tmp, PyVal::str("params"), params);
                out.push(QueryOut::Send(cconn, PyVal::Dict(tmp)));
            }
        }
        let empty = query.is_empty();
        self.last_query = query;
        if empty {
            // Unregister timer if there are no longer any subscriptions
            self.timer_active = false;
            return (out, NEVER);
        }
        (out, eventtime + SUBSCRIPTION_REFRESH_TIME)
    }
}
