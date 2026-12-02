//! webhooks.py's QueryStatusHelper: objects/list, objects/query and
//! objects/subscribe, over a `StatusSource`.
//!
//! _do_query as klippy runs it: one get_status per object per round
//! (shared by every client in the round), the changes of a subscription
//! against `last_query` (the previous round's statuses, shared by all
//! clients, so an object only a one-shot query asked for last round is
//! compared with that), Python's `!=` (1 == 1.0 == True is no change, a
//! NaN always is one; items of a container equal to themselves when the
//! status object is the same object again), and the request's `objects`
//! dict changed in place: an object asked with None gets the item list of
//! its first non-empty status, which a subscription then keeps.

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

/// `rd != lres.get(ri)`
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
    rd.py_ne(prev)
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
        let PyVal::Dict(msg) = msg else { unreachable!() };
        let params = dict_get(&msg, &PyVal::str("params")).cloned().unwrap_or(PyVal::None);
        wr.send(params)?;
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

    /// _do_query: the round's sends in order and the timer's next
    /// waketime (NEVER, the timer unregistered, when nothing was queried)
    pub fn do_query(
        &mut self,
        src: &mut dyn StatusSource,
        is_closed: &dyn Fn(ConnId) -> bool,
        eventtime: f64,
    ) -> (Vec<QueryOut>, f64) {
        let last_query = std::mem::take(&mut self.last_query);
        let mut query: Vec<(String, Rc<PyVal>)> = Vec::new();
        // msglist: the pending queries, then the subscribed clients
        let mut msglist: Vec<(Option<ConnId>, Ticket, Objects, Option<Rc<PyVal>>)> = Vec::new();
        for pq in std::mem::take(&mut self.pending_queries) {
            msglist.push((None, pq.ticket, pq.objects, None));
        }
        for s in &self.clients {
            msglist.push((Some(s.conn), 0, s.objects.clone(), Some(s.template.clone())));
        }
        let mut out = Vec::new();
        for (cconn, ticket, subscription, template) in msglist {
            let is_query = cconn.is_none();
            if let Some(c) = cconn
                && is_closed(c)
            {
                self.clients.retain(|s| s.conn != c);
                continue;
            }
            // Query each requested printer object
            let mut cquery: Vec<(PyVal, PyVal)> = Vec::new();
            let mut sub = subscription.borrow_mut();
            for (oi, (obj_name, req_items)) in sub.iter_mut().enumerate() {
                let res = match find_at(&query, obj_name, oi) {
                    Some(r) => r.clone(),
                    None => {
                        let r = src.get_status(obj_name, eventtime).unwrap_or_else(empty_dict);
                        query.push((obj_name.clone(), r.clone()));
                        r
                    }
                };
                let PyVal::Dict(res_d) = &*res else { panic!("get_status of '{obj_name}' is not a dict") };
                // req_items None: the status' keys, kept by the
                // subscription when there are any
                if req_items.is_none() {
                    let keys: Vec<PyVal> = res_d.iter().map(|(k, _)| k.clone()).collect();
                    if !keys.is_empty() {
                        *req_items = Some(keys);
                    }
                }
                let items: &[PyVal] = req_items.as_deref().unwrap_or(&[]);
                let lres_d: &[(PyVal, PyVal)] = match find_at(&last_query, obj_name, oi).map(|r| &**r) {
                    Some(PyVal::Dict(d)) => d,
                    _ => &[],
                };
                let mut cres: Vec<(PyVal, PyVal)> = Vec::new();
                for (j, ri) in items.iter().enumerate() {
                    let rd = dict_get_at(res_d, ri, j).unwrap_or(&PyVal::None);
                    let prev = dict_get_at(lres_d, ri, j).unwrap_or(&PyVal::None);
                    let changed = is_query || changed(rd, prev);
                    if changed {
                        dict_set(&mut cres, ri.clone(), rd.clone());
                    }
                }
                if !cres.is_empty() || is_query {
                    dict_set(&mut cquery, PyVal::Str(obj_name.clone()), PyVal::Dict(cres));
                }
            }
            drop(sub);
            // Send data
            if !cquery.is_empty() || is_query {
                let PyVal::Dict(mut tmp) = template.map_or(PyVal::Dict(Vec::new()), |t| (*t).clone()) else { unreachable!() };
                let params = PyVal::dict(vec![("eventtime", PyVal::Float(eventtime)), ("status", PyVal::Dict(cquery))]);
                dict_set(&mut tmp, PyVal::str("params"), params);
                out.push(match cconn {
                    None => QueryOut::Complete(ticket, PyVal::Dict(tmp)),
                    Some(c) => QueryOut::Send(c, PyVal::Dict(tmp)),
                });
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
