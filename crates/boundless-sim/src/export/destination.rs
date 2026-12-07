use std::fs;
use std::io;
use std::path::{Path, PathBuf};

use super::error::ExportError;

/// The two resolved paths written by a successful trace export.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ExportPaths {
    /// Path to the CSV trace.
    pub csv: PathBuf,
    /// Path to the companion JSON metadata.
    pub metadata: PathBuf,
}

impl ExportPaths {
    /**
     * Derive a sibling `.meta.json` path from the requested CSV path and
     * reject paths that cannot name two distinct files.
     */
    pub(super) fn from_csv_path(csv: &Path) -> Result<Self, ExportError> {
        let stem = csv
            .file_stem()
            .ok_or_else(|| ExportError::InvalidPath(csv.display().to_string()))?;
        let mut metadata_name = stem.to_os_string();
        metadata_name.push(".meta.json");
        let mut metadata = csv.to_path_buf();
        metadata.set_file_name(metadata_name);
        Ok(Self {
            csv: csv.to_path_buf(),
            metadata,
        })
    }
}

/**
 * Validate both destinations and acquire the per-directory export lock
 * before staging either output.
 */
pub(super) fn begin_pair(paths: &ExportPaths, overwrite: bool) -> Result<ExportLock, ExportError> {
    let parent = parent_directory(&paths.csv);
    if [paths.csv.file_name(), paths.metadata.file_name()]
        .into_iter()
        .flatten()
        .any(|name| {
            name.to_string_lossy()
                .eq_ignore_ascii_case(".boundless-export.lock")
        })
    {
        return Err(ExportError::InvalidPath(
            "output path is reserved for the export lock".into(),
        ));
    }
    if parent_directory(&paths.metadata) != parent {
        return Err(ExportError::InvalidPath(
            "CSV and metadata must be siblings".into(),
        ));
    }
    validate_target(&paths.csv, overwrite)?;
    validate_target(&paths.metadata, overwrite)?;
    let lock = ExportLock::acquire(parent)?;
    validate_target(&paths.csv, overwrite)?;
    validate_target(&paths.metadata, overwrite)?;
    Ok(lock)
}

/**
 * Return the path's containing directory, using the current directory when
 * the path has no explicit parent.
 */
pub(super) fn parent_directory(path: &Path) -> &Path {
    path.parent()
        .filter(|parent| !parent.as_os_str().is_empty())
        .unwrap_or(Path::new("."))
}

/**
 * Confirm that an output is absent or is an existing regular file permitted
 * by the selected overwrite policy; symlinks and directories are rejected.
 */
fn validate_target(path: &Path, overwrite: bool) -> Result<(), ExportError> {
    match fs::symlink_metadata(path) {
        Ok(info) if info.file_type().is_symlink() || !info.is_file() => {
            Err(ExportError::UnsafeTarget(path.to_path_buf()))
        }
        Ok(_) if !overwrite => Err(ExportError::AlreadyExists(path.to_path_buf())),
        Ok(_) => Ok(()),
        Err(error) if error.kind() == io::ErrorKind::NotFound => Ok(()),
        Err(error) => Err(error.into()),
    }
}

#[derive(Debug)]
pub(super) struct ExportLock(PathBuf);

impl ExportLock {
    /**
     * Acquire a create-new lock shared by Boundless exports in one directory.
     * A process interruption can leave this directory stale. Remove it only
     * after confirming that no export process is active.
     */
    fn acquire(parent: &Path) -> Result<Self, ExportError> {
        let path = parent.join(".boundless-export.lock");
        match fs::create_dir(&path) {
            Ok(()) => Ok(Self(path)),
            Err(error) if error.kind() == io::ErrorKind::AlreadyExists => {
                Err(ExportError::ExportInProgress(parent.to_path_buf()))
            }
            Err(error) => Err(error.into()),
        }
    }
}

impl Drop for ExportLock {
    /**
     * Remove the ephemeral directory lock after the export completes.
     */
    fn drop(&mut self) {
        let _ = fs::remove_dir(&self.0);
    }
}
