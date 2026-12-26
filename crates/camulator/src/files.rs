//! Reading and writing the user's files.

use std::fmt::Display;
use std::fs::OpenOptions;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};

use serde::de::DeserializeOwned;
use serde::Serialize;

use crate::geom::{Error, Result};

/// `what` names the kind of file, such as "job file".
pub(crate) fn file_error(action: &str, what: &str, path: &Path, cause: impl Display) -> Error {
    Error::new(format!("cannot {action} {what} {}: {cause}", path.display()))
}

/// Only parses: what the values must be is for the caller to check.
pub(crate) fn read_json<T: DeserializeOwned>(what: &str, path: &Path) -> Result<T> {
    let cannot_read = |e: &dyn Display| file_error("read", what, path, e);
    let text = std::fs::read_to_string(path).map_err(|e| cannot_read(&e))?;
    serde_json::from_str(&text).map_err(|e| cannot_read(&e))
}

pub(crate) fn write_json<T: Serialize>(what: &str, path: &Path, value: &T) -> Result<()> {
    let cannot_save = |e: &dyn Display| file_error("save", what, path, e);
    let text = serde_json::to_string_pretty(value).map_err(|e| cannot_save(&e))?;
    replace_file(path, text.as_bytes()).map_err(|e| cannot_save(&e))
}

/// Write beside the target and rename over it, so that the old file survives a
/// crash.
pub(crate) fn replace_file(path: &Path, bytes: &[u8]) -> std::io::Result<()> {
    static NEXT: AtomicUsize = AtomicUsize::new(0);
    let mut name = path.as_os_str().to_owned();
    let unique = NEXT.fetch_add(1, Ordering::Relaxed);
    name.push(format!(".{}-{unique}.tmp", std::process::id()));
    let temporary = PathBuf::from(name);

    let mut file = OpenOptions::new().write(true).create_new(true).open(&temporary)?;
    let written = file
        .write_all(bytes)
        .and_then(|()| file.sync_all())
        .and_then(|()| std::fs::rename(&temporary, path));
    if written.is_err() {
        // The first error is the one worth reporting.
        let _ = std::fs::remove_file(&temporary);
    }
    written
}
