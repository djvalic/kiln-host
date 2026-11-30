//! Klipper's G-code templates without Python: a port of the Jinja2 3.1.6
//! subset Klipper uses (extras/gcode_macro.py's
//! `jinja2.Environment('{%', '%}', '{', '}')`, no extensions, the default
//! Undefined), rendering byte for byte what klippy renders.
//!
//! - lexer.rs, parser.rs: jinja2/lexer.py and parser.py (the same
//!   TemplateSyntaxError texts and line numbers)
//! - compile.rs: idtracking.py and the compiler's scoping (which name a
//!   load sees), unknown filters/tests at load
//! - runtime.rs: the generated code's behaviour (frames, loops, macros,
//!   Context.call), value.rs/ops.rs/methods.rs/pyfmt.rs: Python's objects,
//!   operators, methods and formatting; filters.rs: filters and tests
//! - klipper.rs: gcode_macro.py's TemplateWrapper, GetStatusWrapper and
//!   template contexts
//!
//! Checked against klippy's own gcode_macro.py by
//! tools/edge-oracle/jinja/check.sh (every Kiln, plugin and zMod macro).

pub mod ast;
pub mod bind;
pub mod compile;
pub mod error;
pub mod filters;
pub mod fold;
pub mod klipper;
pub mod lexer;
pub mod methods;
pub mod mt;
pub mod ops;
pub mod parser;
pub mod pyfmt;
pub mod pyjson;
pub mod runtime;
pub mod value;

pub use error::{PyErr, SyntaxError};
pub use klipper::{
    create_template_context, macro_context, LoadError, PrinterState, Recorder, StatusSource, StatusWrapper,
    TemplateWrapper,
};
pub use runtime::Host;
pub use value::Value;
