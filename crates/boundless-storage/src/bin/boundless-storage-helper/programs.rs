use std::{
    io::{self, Read, Write},
    sync::atomic::{AtomicU64, Ordering},
    time::{SystemTime, UNIX_EPOCH},
};

use boundless_storage::MAX_SOURCE;
use cap_std::fs::Dir;
use serde::Serialize;
use sha2::{Digest, Sha256};

use super::{
    mounted_root::{open_directory, parent_directory},
    request::Failure,
};

const MAX_DIRECTORY_ENTRIES: usize = 2_000;
static TEMPORARY_FILE_SEQUENCE: AtomicU64 = AtomicU64::new(0);

#[derive(Debug, Serialize)]
pub(super) struct Entry {
    name: String,
    kind: &'static str,
}

#[derive(Serialize)]
pub(super) struct ProgramFile {
    source: String,
    revision: String,
}

/**
 * Enumerate at most the configured number of entries and expose only regular
 * `.bl` files and non-hidden directories.
 */
pub(super) fn list(root: &Dir, components: &[String]) -> Result<Vec<Entry>, Failure> {
    let directory = open_directory(root, components)?;
    let mut entries = Vec::new();
    let mut seen = 0;
    for entry in directory.entries().map_err(Failure::from)? {
        let entry = entry.map_err(Failure::from)?;
        seen += 1;
        if seen > MAX_DIRECTORY_ENTRIES {
            return Err(Failure("TOO_LARGE"));
        }
        let name = entry.file_name().to_string_lossy().into_owned();
        if name.starts_with('.') {
            continue;
        }
        let kind = entry.file_type().map_err(Failure::from)?;
        if kind.is_symlink() {
            continue;
        }
        if kind.is_dir() {
            entries.push(Entry {
                name,
                kind: "directory",
            });
        } else if kind.is_file() && name.ends_with(".bl") {
            entries.push(Entry { name, kind: "file" });
        }
    }
    entries.sort_by(|left, right| match (left.kind, right.kind) {
        ("directory", "file") => std::cmp::Ordering::Less,
        ("file", "directory") => std::cmp::Ordering::Greater,
        _ => left.name.cmp(&right.name),
    });
    Ok(entries)
}

/**
 * Read a bounded UTF-8 program through an opened file handle and hash the
 * exact returned bytes as its optimistic concurrency revision.
 */
pub(super) fn read_program(root: &Dir, components: &[String]) -> Result<ProgramFile, Failure> {
    let (parent, name) = parent_directory(root, components)?;
    read_at(&parent, &name)
}

/**
 * Check the revision through the same parent handle used for replacement.
 */
fn read_at(parent: &Dir, name: &str) -> Result<ProgramFile, Failure> {
    let metadata = parent.symlink_metadata(name).map_err(Failure::from)?;
    if metadata.is_symlink() || !metadata.is_file() {
        return Err(Failure("INVALID_PATH"));
    }
    let mut file = parent.open(name).map_err(Failure::from)?;
    let before = file.metadata().map_err(Failure::from)?;
    if !before.is_file() {
        return Err(Failure("INVALID_PATH"));
    }
    if before.len() > MAX_SOURCE as u64 {
        return Err(Failure("TOO_LARGE"));
    }
    let mut bytes = Vec::with_capacity(before.len() as usize);
    Read::by_ref(&mut file)
        .take((MAX_SOURCE + 1) as u64)
        .read_to_end(&mut bytes)
        .map_err(Failure::from)?;
    if bytes.len() > MAX_SOURCE {
        return Err(Failure("TOO_LARGE"));
    }
    let after = file.metadata().map_err(Failure::from)?;
    if bytes.len() as u64 != before.len()
        || before.len() != after.len()
        || before.modified().ok() != after.modified().ok()
    {
        return Err(Failure("IO_ERROR"));
    }
    let source = String::from_utf8(bytes).map_err(|_| Failure("INVALID_PATH"))?;
    let revision = digest(source.as_bytes());
    Ok(ProgramFile { source, revision })
}

/**
 * Request filesystem-level synchronization. Darwin's stronger F_FULLFSYNC
 * used by sync_all is unsupported on SMB volumes.
 */
fn flush_file(file: &cap_std::fs::File) -> io::Result<()> {
    #[cfg(target_os = "macos")]
    {
        rustix::fs::fsync(file).map_err(Into::into)
    }
    #[cfg(not(target_os = "macos"))]
    {
        file.sync_all()
    }
}

/**
 * Save only through the user-root capability, using exclusive creation or a
 * revision-checked temporary file and an atomic same-directory rename.
 */
pub(super) fn save_program(
    root: &Dir,
    components: &[String],
    source: &str,
    revision: Option<&str>,
) -> Result<ProgramFile, Failure> {
    if source.len() > MAX_SOURCE {
        return Err(Failure("TOO_LARGE"));
    }
    let (parent, name) = parent_directory(root, components)?;
    let next_revision = digest(source.as_bytes());
    match parent.symlink_metadata(&name) {
        Ok(metadata) if metadata.is_symlink() => return Err(Failure("INVALID_PATH")),
        Ok(_) => {}
        Err(error) if error.kind() == io::ErrorKind::NotFound => {}
        Err(error) => return Err(Failure::from(error)),
    }
    match revision {
        None => {
            let mut options = cap_std::fs::OpenOptions::new();
            options.write(true).create_new(true);
            let mut file = parent.open_with(&name, &options).map_err(Failure::from)?;
            if let Err(error) = file
                .write_all(source.as_bytes())
                .and_then(|_| flush_file(&file))
            {
                drop(file);
                let _ = parent.remove_file(&name);
                return Err(Failure::from(error));
            }
        }
        Some(expected) => {
            let current = read_at(&parent, &name)?;
            if current.revision != expected {
                return Err(Failure("CONFLICT"));
            }
            let temporary = temporary_name(&name);
            let mut options = cap_std::fs::OpenOptions::new();
            options.write(true).create_new(true);
            let mut file = parent
                .open_with(&temporary, &options)
                .map_err(Failure::from)?;
            if let Err(error) = file
                .write_all(source.as_bytes())
                .and_then(|_| flush_file(&file))
            {
                drop(file);
                let _ = parent.remove_file(&temporary);
                return Err(Failure::from(error));
            }
            drop(file);
            let replaced = read_at(&parent, &name).and_then(|latest| {
                if latest.revision != expected {
                    return Err(Failure("CONFLICT"));
                }
                parent
                    .rename(&temporary, &parent, &name)
                    .map_err(Failure::from)
            });
            if replaced.is_err() {
                let _ = parent.remove_file(&temporary);
            }
            replaced?;
        }
    }
    Ok(ProgramFile {
        source: source.to_owned(),
        revision: next_revision,
    })
}

/**
 * Generate a collision-resistant temporary basename without consulting an
 * ambient filesystem path.
 */
fn temporary_name(target: &str) -> String {
    let timestamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let sequence = TEMPORARY_FILE_SEQUENCE.fetch_add(1, Ordering::Relaxed);
    format!(".frame-{}-{timestamp}-{sequence}.tmp", target.len())
}

/**
 * Calculate a lowercase SHA-256 revision matching the existing renderer API.
 */
fn digest(bytes: &[u8]) -> String {
    Sha256::digest(bytes)
        .iter()
        .map(|byte| format!("{byte:02x}"))
        .collect()
}
