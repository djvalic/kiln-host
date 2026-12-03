//! klippy's exceptions as one error type: what kind (klippy catches
//! config_error and pins.error the same way, anything else becomes
//! "Internal error during connect"; a ready handler's error is "Internal
//! error during ready callback") and `str(e)`.

#[derive(Clone, Debug, PartialEq)]
pub enum ErrorKind {
    /// configparser.Error (klippy's config_error)
    Config,
    /// pins.error
    Pins,
    /// gcode.CommandError
    Command,
    /// any other Python exception (its class name)
    Internal(String),
    /// a module klippy has that kiln-config doesn't port yet
    NotPorted,
    /// an exception in a "klippy:ready" handler (klippy shuts down)
    Ready,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Error {
    pub kind: ErrorKind,
    pub msg: String,
}

pub type Result<T> = std::result::Result<T, Error>;

/// The end of every refusal's text (the owner's rule, 2026-12-02: no
/// hardware judgement, one text for anything kiln-host can't run yet)
pub const NOT_PORTED: &str = "is not ported to kiln-host yet";

impl Error {
    pub fn config(msg: impl Into<String>) -> Error {
        Error { kind: ErrorKind::Config, msg: msg.into() }
    }
    pub fn pins(msg: impl Into<String>) -> Error {
        Error { kind: ErrorKind::Pins, msg: msg.into() }
    }
    pub fn command(msg: impl Into<String>) -> Error {
        Error { kind: ErrorKind::Command, msg: msg.into() }
    }
    pub fn internal(pytype: &str, msg: impl Into<String>) -> Error {
        Error { kind: ErrorKind::Internal(pytype.into()), msg: msg.into() }
    }
    pub fn not_ported(what: &str) -> Error {
        Error { kind: ErrorKind::NotPorted, msg: format!("kiln-config: {what} {NOT_PORTED}") }
    }
    /// A refusal with the section it came from (stage 17): "kiln-host:
    /// [SECTION] (FILE:LINE (included from FILE:LINE, ...)): WHAT is not
    /// ported to kiln-host yet", one line (S61klipper keeps the last line
    /// of kiln-host's stderr). Set once, by the innermost section loading;
    /// other errors are returned as they are.
    pub fn locate(self, section: &str, origin: Option<&str>) -> Error {
        if self.kind != ErrorKind::NotPorted || self.msg.starts_with("kiln-host: [") {
            return self;
        }
        let what = self.msg.strip_prefix("kiln-config: ").or_else(|| self.msg.strip_prefix("kiln-host: ")).unwrap_or(&self.msg);
        let what = what.strip_suffix(&format!(" {NOT_PORTED}")).unwrap_or(what);
        let loc = match origin {
            Some(o) => format!("[{section}] ({o})"),
            None => format!("[{section}]"),
        };
        Error { kind: ErrorKind::NotPorted, msg: format!("kiln-host: {loc}: {what} {NOT_PORTED}") }
    }
    /// klippy.py `_connect`: the first line of the state message
    pub fn state_text(&self) -> String {
        match &self.kind {
            ErrorKind::Config | ErrorKind::Pins => self.msg.clone(),
            ErrorKind::Internal(_) | ErrorKind::Command => {
                format!("Internal error during connect: {}", self.msg)
            }
            ErrorKind::NotPorted => self.msg.clone(),
            ErrorKind::Ready => format!("Internal error during ready callback: {}", self.msg),
        }
    }
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.msg)
    }
}

impl From<crate::pyconf::ParseError> for Error {
    fn from(e: crate::pyconf::ParseError) -> Error {
        Error::config(e.0)
    }
}
