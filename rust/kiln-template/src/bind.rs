//! Python's argument binding for the functions a template calls (filters,
//! tests, klippy's action_* methods): positional-or-keyword parameters,
//! defaults, *args/**kwargs, and CPython 3.14's TypeError texts
//! ("do_int() takes from 1 to 3 positional arguments but 4 were given").

use crate::error::{PyErr, PyResult};
use crate::value::Value;

pub struct Sig {
    /// the function's __qualname__
    pub name: &'static str,
    /// parameter names in order, the bound ones (self, context) first
    pub params: &'static [&'static str],
    /// how many of the last params have defaults
    pub ndefaults: usize,
    pub varargs: bool,
    pub varkw: bool,
}

pub struct Bound {
    /// one slot per parameter (None: use the default)
    pub args: Vec<Option<Value>>,
    pub extra: Vec<Value>,
    pub extra_kw: Vec<(String, Value)>,
}

fn names_list(names: &[&str]) -> String {
    let q: Vec<String> = names.iter().map(|n| format!("'{n}'")).collect();
    match q.len() {
        1 => q[0].clone(),
        2 => format!("{} and {}", q[0], q[1]),
        _ => format!("{}, and {}", q[..q.len() - 1].join(", "), q[q.len() - 1]),
    }
}

/// Binds args (after `nbound` implicit leading params such as self or
/// context) to sig
pub fn bind(sig: &Sig, nbound: usize, args: &[Value], kwargs: &[(String, Value)]) -> PyResult<Bound> {
    let n = sig.params.len();
    let given = nbound + args.len();
    let mut slots: Vec<Option<Value>> = vec![None; n];
    let mut extra = Vec::new();
    if given > n {
        if !sig.varargs {
            let min = n - sig.ndefaults;
            let takes = if sig.ndefaults > 0 { format!("from {min} to {n}") } else { n.to_string() };
            return Err(PyErr::type_error(format!(
                "{}() takes {} positional argument{} but {} {} given",
                sig.name,
                takes,
                if n == 1 { "" } else { "s" },
                given,
                if given == 1 { "was" } else { "were" }
            )));
        }
        extra = args[n - nbound..].to_vec();
    }
    for (i, a) in args.iter().take(n.saturating_sub(nbound)).enumerate() {
        slots[nbound + i] = Some(a.clone());
    }
    let mut extra_kw = Vec::new();
    for (k, v) in kwargs {
        match sig.params.iter().position(|p| p == k) {
            Some(i) if i >= nbound => {
                if slots[i].is_some() {
                    return Err(PyErr::type_error(format!("{}() got multiple values for argument '{k}'", sig.name)));
                }
                slots[i] = Some(v.clone());
            }
            _ => {
                if !sig.varkw {
                    return Err(PyErr::type_error(format!(
                        "{}() got an unexpected keyword argument '{k}'",
                        sig.name
                    )));
                }
                extra_kw.push((k.clone(), v.clone()));
            }
        }
    }
    let required = n - sig.ndefaults;
    let missing: Vec<&str> = (nbound..required).filter(|&i| slots[i].is_none()).map(|i| sig.params[i]).collect();
    if !missing.is_empty() {
        return Err(PyErr::type_error(format!(
            "{}() missing {} required positional argument{}: {}",
            sig.name,
            missing.len(),
            if missing.len() == 1 { "" } else { "s" },
            names_list(&missing)
        )));
    }
    Ok(Bound { args: slots, extra, extra_kw })
}

impl Bound {
    pub fn get(&self, i: usize) -> Option<&Value> {
        self.args.get(i).and_then(|v| v.as_ref())
    }
}
