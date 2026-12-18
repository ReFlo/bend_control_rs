//! `Settings.INI` handling, compatible with the Python version.
//!
//! The Python version read the file with `configparser.ConfigParser` and
//! rewrote it completely with `config.write()` on every change. This crate
//! reads and writes the same format (see the reading rules below),
//! so both versions can use the same file:
//!
//! * all keys (also unknown ones) and their order are kept; comments are
//!   dropped, as configparser does;
//! * keys are case-insensitive and stored lower case;
//! * unchanged keys are written back byte-identically (including the line
//!   terminator of the loaded file);
//! * `set_angle` is written like Python `f'{v:g}'`, `stop_offset` as
//!   integer 1..4, offsets like Python `str(float)` (`68.0`).
//!
//! [`ConfigFile::load`] interprets the `[DEFAULT]` section with
//! [`bend_core::Settings::load`]; invalid optional values become
//! [`Warning`]s and safe defaults. A missing file is created with
//! [`DEFAULT_ENTRIES`]. [`ConfigFile::save`] is atomic (temporary file,
//! fsync, rename). [`Persister`] saves changes from the GUI on a background
//! thread, debounced, without ever blocking the caller.
//!
//! ```no_run
//! use bend_config::{ConfigFile, Persister, Update};
//!
//! let loaded = ConfigFile::load("Settings.INI")?;
//! for w in &loaded.warnings {
//!     eprintln!("{w}");
//! }
//! let persister = Persister::spawn(loaded.file)?;
//! persister.set(Update::SetAngle(90.0));
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
//!
//! # Reading rules (configparser defaults)
//!
//! * Lines whose first non-blank character is `#` or `;` are comments.
//! * `key = value` or `key: value`, split at the first `=`/`:`, both sides
//!   stripped; deeper-indented lines continue a value.
//! * Interpolation (`%(name)s`) is not evaluated, values are kept raw.
//! * Duplicate keys/sections: configparser refuses the file, here the last
//!   value wins and a [`Warning`] is reported.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod file;
mod format;
mod ini;
mod persist;

pub use file::{ConfigFile, DEFAULT_ENTRIES, Error, Loaded, Update, UpdateError, Warning};
pub use format::{python_g, python_repr};
pub use ini::{DEFAULT_SECTION, Newline, SyntaxError, SyntaxErrorKind};
pub use persist::{DEFAULT_DEBOUNCE, PersistStatus, Persister, RETRY_DELAY};
