//! A small reader for the config sections the planner uses, with
//! configfile.py's getfloat checks and messages. The full config layer
//! (includes, autosave, every section) is stage 3.

use crate::error::ConfigError;
use crate::py;
use std::collections::HashMap;

#[derive(Clone, Debug, Default)]
pub struct Config {
    sections: Vec<(String, HashMap<String, String>)>,
}

impl Config {
    /// Parse `[section]` and `key: value` / `key = value` lines; `#` and
    /// `;` start comments (as Klipper's RawConfigParser setup). No
    /// multi-line values (none of the planner's options have them).
    pub fn parse(text: &str) -> Config {
        let mut cfg = Config::default();
        for raw in text.lines() {
            let line = match raw.find(['#', ';']) {
                Some(i) => &raw[..i],
                None => raw,
            };
            let line = line.trim();
            if line.is_empty() {
                continue;
            }
            if line.starts_with('[') && line.ends_with(']') {
                let name = line[1..line.len() - 1].trim().to_string();
                if !cfg.sections.iter().any(|(n, _)| *n == name) {
                    cfg.sections.push((name, HashMap::new()));
                }
                continue;
            }
            let Some(pos) = line.find([':', '=']) else { continue };
            let key = line[..pos].trim().to_lowercase();
            let val = line[pos + 1..].trim().to_string();
            if let Some((_, s)) = cfg.sections.last_mut() {
                s.insert(key, val);
            }
        }
        cfg
    }

    pub fn has_section(&self, name: &str) -> bool {
        self.sections.iter().any(|(n, _)| n == name)
    }

    pub fn section(&self, name: &str) -> Section<'_> {
        static EMPTY: std::sync::OnceLock<HashMap<String, String>> = std::sync::OnceLock::new();
        let opts = self
            .sections
            .iter()
            .find(|(n, _)| n == name)
            .map(|(_, s)| s)
            .unwrap_or_else(|| EMPTY.get_or_init(HashMap::new));
        Section { name: name.to_string(), opts }
    }

    /// Set an option (tests and callers that build a config in code).
    pub fn set(&mut self, section: &str, key: &str, value: &str) {
        if !self.has_section(section) {
            self.sections.push((section.to_string(), HashMap::new()));
        }
        let s = self.sections.iter_mut().find(|(n, _)| n == section).unwrap();
        s.1.insert(key.to_lowercase(), value.to_string());
    }
}

/// Checks as configfile.ConfigWrapper._get_wrapper.
#[derive(Clone, Copy, Default)]
pub struct Bounds {
    pub minval: Option<f64>,
    pub maxval: Option<f64>,
    pub above: Option<f64>,
    pub below: Option<f64>,
}

pub struct Section<'a> {
    name: String,
    opts: &'a HashMap<String, String>,
}

impl Section<'_> {
    pub fn get_name(&self) -> &str {
        &self.name
    }

    pub fn get(&self, option: &str, default: Option<&str>) -> Result<String, ConfigError> {
        match self.opts.get(option) {
            Some(v) => Ok(v.clone()),
            None => default.map(|d| d.to_string()).ok_or_else(|| self.missing(option)),
        }
    }

    pub fn get_opt(&self, option: &str) -> Option<&str> {
        self.opts.get(option).map(|s| s.as_str())
    }

    fn missing(&self, option: &str) -> ConfigError {
        ConfigError(format!(
            "Option '{}' in section '{}' must be specified",
            option, self.name
        ))
    }

    /// `config.getfloat(option, default, minval=, maxval=, above=, below=)`.
    /// A missing option with a default returns the default unchecked, as
    /// configfile.py.
    pub fn getfloat(&self, option: &str, default: Option<f64>, b: Bounds) -> Result<f64, ConfigError> {
        let Some(raw) = self.opts.get(option) else {
            return default.ok_or_else(|| self.missing(option));
        };
        let v = py::parse_float(raw).map_err(|_| {
            ConfigError(format!(
                "Unable to parse option '{}' in section '{}'",
                option, self.name
            ))
        })?;
        let n = &self.name;
        if let Some(m) = b.minval
            && v < m
        {
            return Err(ConfigError(format!(
                "Option '{option}' in section '{n}' must have minimum of {}",
                py::repr(m)
            )));
        }
        if let Some(m) = b.maxval
            && v > m
        {
            return Err(ConfigError(format!(
                "Option '{option}' in section '{n}' must have maximum of {}",
                py::repr(m)
            )));
        }
        if let Some(m) = b.above
            && v <= m
        {
            return Err(ConfigError(format!(
                "Option '{option}' in section '{n}' must be above {}",
                py::repr(m)
            )));
        }
        if let Some(m) = b.below
            && v >= m
        {
            return Err(ConfigError(format!(
                "Option '{option}' in section '{n}' must be below {}",
                py::repr(m)
            )));
        }
        Ok(v)
    }
}
