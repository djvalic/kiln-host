//! extras/save_variables.py: SAVE_VARIABLE and the variables file, written
//! with configparser (sorted names, `name = repr(value)`) and read back
//! with ast.literal_eval (pyval.rs). The file is read and written through
//! the aio executor, as in klippy (each call a reactor pause).
//!
//! The config path is the printer's; `--root DIR` (main.rs) maps absolute
//! paths under DIR, as the oracle's sandbox does.

use std::path::{Path, PathBuf};

use kiln_motion::gcode::GCodeCommand;
use kiln_serial::log;

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::misc;
use kiln_config::printer::{Object, Printer};

use crate::load;
use crate::gcode::{cerr, internal, CResult};
use crate::printer::Host;
use crate::pyval::{self, LitErr, PyVal};

/// `class SaveVariables`
pub struct SaveVariables {
    /// the file as klippy names it
    pub filename: String,
    /// where kiln-host reads and writes it
    pub path: PathBuf,
    /// allVariables (file order)
    pub all: Vec<(String, PyVal)>,
}

/// A config path under `root` (absolute paths only)
pub fn map_path(root: Option<&Path>, p: &str) -> PathBuf {
    match root {
        Some(r) if p.starts_with('/') => r.join(&p[1..]),
        _ => PathBuf::from(p),
    }
}

/// loadVariables(): Err is the logged reason ("Unable to parse existing
/// variable file" is the error)
fn load(path: &Path) -> Result<Vec<(String, PyVal)>, (String, bool)> {
    load_inner(path).map_err(|e| {
        let unsupported = e.starts_with("Unsupported(");
        (e, unsupported)
    })
}

fn load_inner(path: &Path) -> Result<Vec<(String, PyVal)>, String> {
    let text = std::fs::read(path).map_err(|e| e.to_string())?;
    let text = String::from_utf8(text).map_err(|e| e.to_string())?;
    let sections = pyval::configparser_read(&text)?;
    let mut all: Vec<(String, PyVal)> = Vec::new();
    if let Some((_, opts)) = sections.iter().find(|(n, _)| n == "Variables") {
        for (name, raw) in opts {
            let val = pyval::interpolate(opts, raw, 1)?;
            let v = pyval::literal_eval(&val).map_err(|e| format!("{e:?}"))?;
            match all.iter_mut().find(|(k, _)| k == name) {
                Some(e) => e.1 = v,
                None => all.push((name.clone(), v)),
            }
        }
    }
    Ok(all)
}

// save_variables.SaveVariables.__init__: the shape made the file and
// checked it; the values as Python's (pyval.rs)
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = misc::save_variables_config(p, config)?;
    load::ported(p, &["SAVE_VARIABLE"])?;
    let path = PathBuf::from(&c.filename);
    let all = match load(&path) {
        Ok(all) => all,
        // a literal klippy reads that pyval.rs doesn't model (a set): the
        // shape accepted the file, so kiln-host stops after the load
        Err((e, true)) => {
            load::build(p).borrow_mut().limits.push(format!("save_variables: {e} in {}", c.filename));
            Vec::new()
        }
        Err((e, false)) => {
            log::error(&format!("Unable to parse existing variable file ({e})"));
            return Err(kiln_config::Error::config("Unable to parse existing variable file"));
        }
    };
    super::modules(p).borrow_mut().x.savevars = Some(SaveVariables { filename: c.filename.clone(), path, all });
    // klippy reads the file through aio_executor here (a pause of
    // _connect): the live replay makes that pause (live::replay::load_aio)
    crate::live::replay::load_aio(p);
    Ok(Rc::new(c))
}

/// os.path.expanduser
pub fn expanduser(p: &str) -> String {
    if let Some(rest) = p.strip_prefix('~')
        && (rest.is_empty() || rest.starts_with('/'))
        && let Some(h) = std::env::var_os("HOME")
    {
        return format!("{}{rest}", h.to_string_lossy());
    }
    p.to_string()
}

impl Host {
    /// loadVariables() through the executor
    fn sv_load(&mut self) -> CResult {
        let path = self.savevars.as_ref().unwrap().path.clone();
        let r = load_inner(&path);
        self.executor_wait();
        match r {
            Ok(all) => {
                self.savevars.as_mut().unwrap().all = all;
                Ok(())
            }
            Err(e) => {
                log::error(&format!("Unable to parse existing variable file ({e})"));
                Err(cerr("Unable to parse existing variable file"))
            }
        }
    }

    /// cmd_SAVE_VARIABLE
    pub fn cmd_save_variable(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let varname = gcmd.get("VARIABLE", None)?.unwrap();
        if varname.to_lowercase() != varname {
            return Err(cerr("VARIABLE must not contain upper case"));
        }
        let value = gcmd.get("VALUE", None)?.unwrap();
        let value = match pyval::literal_eval(&value) {
            Ok(v) => v,
            Err(LitErr::Value(_)) => return Err(cerr(format!("Unable to parse '{value}' as a literal"))),
            // SyntaxError is not caught there: klippy's internal error
            Err(LitErr::Syntax(m)) => return Err(internal(format!("SyntaxError: {m}"))),
            Err(LitErr::Unsupported(m)) => return Err(cerr(format!("kiln-host: {m} in SAVE_VARIABLE not supported"))),
        };
        let mut newvars = self.savevars.as_ref().unwrap().all.clone();
        match newvars.iter_mut().find(|(k, _)| *k == varname) {
            Some(e) => e.1 = value,
            None => newvars.push((varname, value)),
        }
        // Write file
        newvars.sort_by(|a, b| a.0.cmp(&b.0));
        let mut opts = Vec::new();
        for (name, val) in &newvars {
            if !pyval::repr_exact(val) {
                return Err(internal(format!("kiln-host: repr() of variable {name} (a set of non-integers) is not ported yet")));
            }
            let r = pyval::repr(val);
            // configparser's BasicInterpolation.before_set (a ValueError)
            pyval::check_set(&r).map_err(|e| internal(format!("ValueError: {e}")))?;
            opts.push((name.clone(), r));
        }
        let text = pyval::configparser_write("Variables", &opts);
        let path = self.savevars.as_ref().unwrap().path.clone();
        let w = std::fs::write(&path, text);
        self.executor_wait();
        if let Err(e) = w {
            log::error(&format!("Unable to save variable ({e})"));
            return Err(cerr("Unable to save variable"));
        }
        self.sv_load()
    }
}
