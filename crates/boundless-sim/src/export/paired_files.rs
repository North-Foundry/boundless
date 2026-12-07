use std::fs;
use std::io::{self, Write};
use std::path::{Path, PathBuf};

use tempfile::NamedTempFile;

use super::destination::{ExportLock, ExportPaths, parent_directory};
use super::error::ExportError;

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
            if let Err(rollback) = restore_output(csv_backup, &paths.csv, false) {
                return Err(ExportError::Rollback {
                    install: error.to_string(),
                    rollback: rollback.to_string(),
                });
            }
            return Err(error);
        }
    };
    if let Err(error) = csv_stage.persist(&paths.csv) {
        restore_pair(
            csv_backup,
            metadata_backup,
            paths,
            false,
            &error.error.to_string(),
        )?;
        return Err(error.error.into());
    }
    if let Err(error) = metadata_stage.persist(&paths.metadata) {
        restore_pair(
            csv_backup,
            metadata_backup,
            paths,
            true,
            &error.error.to_string(),
        )?;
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
 * Restore a backup or remove a newly installed file when there was no prior
 * output. Identify the retained backup path if restoration fails.
 */
fn restore_output(
    backup: Option<PathBuf>,
    destination: &Path,
    newly_installed: bool,
) -> io::Result<()> {
    match backup {
        Some(backup) => fs::rename(&backup, destination).map_err(|error| {
            io::Error::new(
                error.kind(),
                format!("backup {}: {error}", backup.display()),
            )
        }),
        None if newly_installed => fs::remove_file(destination),
        None => Ok(()),
    }
}

/**
 * Restore both old outputs and retain clear details if either rollback fails.
 */
fn restore_pair(
    csv_backup: Option<PathBuf>,
    metadata_backup: Option<PathBuf>,
    paths: &ExportPaths,
    installed_csv: bool,
    install_error: &str,
) -> Result<(), ExportError> {
    let csv_result = restore_output(csv_backup, &paths.csv, installed_csv);
    let metadata_result = restore_output(metadata_backup, &paths.metadata, false);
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
fn result_text(result: io::Result<()>) -> String {
    match result {
        Ok(()) => "restored".into(),
        Err(error) => error.to_string(),
    }
}

#[cfg(test)]
mod tests;
