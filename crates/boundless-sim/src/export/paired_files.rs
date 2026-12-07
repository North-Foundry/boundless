use std::fs;
use std::io::{self, Write};
use std::path::{Path, PathBuf};

use tempfile::NamedTempFile;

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
 * Stage both payloads beside their destinations, then install the pair while
 * holding an ephemeral directory lock.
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
 * Install the already staged output pair while its directory lock is held.
 */
pub(super) fn commit_pair(
    paths: &ExportPaths,
    csv_stage: NamedTempFile,
    metadata: &[u8],
    overwrite: bool,
    _lock: ExportLock,
) -> Result<(), ExportError> {
    let metadata_stage = stage(parent_directory(&paths.csv), metadata)?;
    if overwrite {
        install_overwriting(paths, csv_stage, metadata_stage)
    } else {
        install_new(paths, csv_stage, metadata_stage)
    }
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

/**
 * Write and flush a temporary sibling so final installation stays on the
 * same filesystem as its destination.
 */
fn stage(parent: &Path, contents: &[u8]) -> Result<NamedTempFile, ExportError> {
    let mut file = NamedTempFile::new_in(parent)?;
    file.write_all(contents)?;
    file.as_file().sync_all()?;
    Ok(file)
}

/**
 * Install without replacement and remove the first installed file if the
 * second installation fails.
 */
fn install_new(
    paths: &ExportPaths,
    csv_stage: NamedTempFile,
    metadata_stage: NamedTempFile,
) -> Result<(), ExportError> {
    csv_stage
        .persist_noclobber(&paths.csv)
        .map_err(|error| error.error)?;
    if let Err(error) = metadata_stage.persist_noclobber(&paths.metadata) {
        let cleanup = fs::remove_file(&paths.csv);
        return match cleanup {
            Ok(()) => Err(error.error.into()),
            Err(rollback) => Err(ExportError::Rollback {
                install: error.error.to_string(),
                rollback: rollback.to_string(),
            }),
        };
    }
    Ok(())
}

/**
 * Back up any existing regular files, install staged files, and restore the
 * backups on a recoverable installation failure.
 */
fn install_overwriting(
    paths: &ExportPaths,
    csv_stage: NamedTempFile,
    metadata_stage: NamedTempFile,
) -> Result<(), ExportError> {
    let csv_backup = move_to_backup(&paths.csv)?;
    let metadata_backup = match move_to_backup(&paths.metadata) {
        Ok(backup) => backup,
        Err(error) => {
            restore_backup(csv_backup, &paths.csv)?;
            return Err(error);
        }
    };
    if let Err(error) = csv_stage.persist(&paths.csv) {
        restore_pair(csv_backup, metadata_backup, paths, &error.error.to_string())?;
        return Err(error.error.into());
    }
    if let Err(error) = metadata_stage.persist(&paths.metadata) {
        if let Err(remove_error) = fs::remove_file(&paths.csv) {
            return Err(ExportError::Rollback {
                install: error.error.to_string(),
                rollback: remove_error.to_string(),
            });
        }
        restore_pair(csv_backup, metadata_backup, paths, &error.error.to_string())?;
        return Err(error.error.into());
    }
    discard_backup(csv_backup);
    discard_backup(metadata_backup);
    Ok(())
}

/**
 * Move an existing output to a unique sibling backup path, returning no
 * backup when the destination did not exist.
 */
fn move_to_backup(path: &Path) -> Result<Option<PathBuf>, ExportError> {
    match fs::symlink_metadata(path) {
        Err(error) if error.kind() == io::ErrorKind::NotFound => Ok(None),
        Err(error) => Err(error.into()),
        Ok(info) if info.file_type().is_symlink() || !info.is_file() => {
            Err(ExportError::UnsafeTarget(path.to_path_buf()))
        }
        Ok(_) => {
            let parent = path
                .parent()
                .filter(|parent| !parent.as_os_str().is_empty())
                .unwrap_or(Path::new("."));
            let reservation = NamedTempFile::new_in(parent)?;
            let backup = reservation.path().to_path_buf();
            drop(reservation);
            fs::rename(path, &backup)?;
            Ok(Some(backup))
        }
    }
}

/**
 * Restore one backup to its original path and report a failed restoration.
 */
fn restore_backup(backup: Option<PathBuf>, destination: &Path) -> Result<(), ExportError> {
    if let Some(backup) = backup {
        fs::rename(backup, destination)?;
    }
    Ok(())
}

/**
 * Restore both old outputs and retain clear details if either rollback fails.
 */
fn restore_pair(
    csv_backup: Option<PathBuf>,
    metadata_backup: Option<PathBuf>,
    paths: &ExportPaths,
    install_error: &str,
) -> Result<(), ExportError> {
    let csv_result = restore_backup(csv_backup, &paths.csv);
    let metadata_result = restore_backup(metadata_backup, &paths.metadata);
    match (csv_result, metadata_result) {
        (Ok(()), Ok(())) => Ok(()),
        (first, second) => Err(ExportError::Rollback {
            install: install_error.into(),
            rollback: format!(
                "CSV: {}; metadata: {}",
                result_text(first),
                result_text(second)
            ),
        }),
    }
}

/**
 * Remove a successful backup while treating cleanup failure as best effort.
 */
fn discard_backup(backup: Option<PathBuf>) {
    if let Some(backup) = backup {
        let _ = fs::remove_file(backup);
    }
}

/**
 * Convert a rollback result to a concise diagnostic string.
 */
fn result_text(result: Result<(), ExportError>) -> String {
    match result {
        Ok(()) => "restored".into(),
        Err(error) => error.to_string(),
    }
}

#[derive(Debug)]
pub(super) struct ExportLock(PathBuf);

impl ExportLock {
    /**
     * Acquire a create-new lock shared by Boundless exports in one directory.
     * A process interruption can leave this file stale; remove it only after
     * confirming that no export process is active.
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

#[cfg(test)]
mod tests;
