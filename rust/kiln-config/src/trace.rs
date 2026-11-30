//! The config load trace: what klippy's config layer did, in order, in
//! the JSON form tools/edge-oracle/config_trace.py writes for Python
//! klippy (getter calls with their arguments and result, module loads,
//! objects, pins, deprecations). tools/edge-oracle/compare_config.py
//! compares the two.

use serde_json::{Map, Value as Json};

#[derive(Default)]
pub struct Trace {
    pub ops: Vec<Json>,
    /// module load stack (config_trace.py's ctx)
    pub ctx: Vec<String>,
}

impl Trace {
    /// Append an op; `fields` are in order, ctx and depth are added.
    pub fn rec(&mut self, op: &str, fields: Vec<(&str, Json)>) -> usize {
        let mut m = Map::new();
        m.insert("op".into(), Json::from(op));
        for (k, v) in fields {
            m.insert(k.into(), v);
        }
        m.insert("ctx".into(), self.ctx.last().map(|s| Json::from(s.as_str())).unwrap_or(Json::Null));
        m.insert("depth".into(), Json::from(self.ctx.len()));
        self.ops.push(Json::Object(m));
        self.ops.len() - 1
    }

    /// Add fields to an op already recorded.
    pub fn set(&mut self, idx: usize, key: &str, v: Json) {
        if let Some(Json::Object(m)) = self.ops.get_mut(idx) {
            m.insert(key.into(), v);
        }
    }
}
