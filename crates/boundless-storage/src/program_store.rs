use cap_std::{ambient_authority, fs::Dir};
use std::{
    io::{self, Read},
    path::{Path, PathBuf},
    sync::Arc,
};
use thiserror::Error;

use crate::program_path::validate_program_path;

pub const MAX_SOURCE: usize = 256 * 1024;

#[derive(Debug, Error)]
pub enum StorageError {
    #[error("invalid machine path")]
    InvalidPath,
    #[error("source unavailable")]
    Missing,
    #[error("source changed or unavailable during read")]
    Busy,
    #[error("source exceeds input limit or is not UTF-8")]
    InvalidSource,
}

impl From<io::Error> for StorageError {
    /**
     * Keep host paths and OS errors private.
     */
    fn from(error: io::Error) -> Self {
        match error.kind() {
            io::ErrorKind::NotFound => Self::Missing,
            io::ErrorKind::PermissionDenied | io::ErrorKind::InvalidInput => Self::InvalidPath,
            _ => Self::Busy,
        }
    }
}

#[derive(Clone)]
pub struct Storage {
    system: Arc<Dir>,
    user: Arc<Dir>,
    paths: [PathBuf; 2],
}

impl Storage {
    /**
     * Open disjoint administrator-owned roots once, before accepting requests.
     */
    pub fn new(system: impl AsRef<Path>, user: impl AsRef<Path>) -> Result<Self, StorageError> {
        let system = system.as_ref().canonicalize()?;
        let user = user.as_ref().canonicalize()?;
        if system.starts_with(&user) || user.starts_with(&system) {
            return Err(StorageError::InvalidPath);
        }
        Ok(Self {
            system: Arc::new(Dir::open_ambient_dir(&system, ambient_authority())?),
            user: Arc::new(Dir::open_ambient_dir(&user, ambient_authority())?),
            paths: [system, user],
        })
    }

    /**
     * Return trusted configuration paths for the SMB service in system, user order.
     */
    pub fn roots(&self) -> &[PathBuf; 2] {
        &self.paths
    }

    /**
     * Read a bounded UTF-8 snapshot through a single file handle. Atomic renames
     * select one version. Size and timestamp checks catch common in-place races.
     */
    pub fn read(&self, path: &str) -> Result<String, StorageError> {
        let (root, relative) = path.split_once('/').ok_or(StorageError::InvalidPath)?;
        let directory = match root {
            "system" => &self.system,
            "user" => &self.user,
            _ => return Err(StorageError::InvalidPath),
        };
        validate_program_path(relative)?;
        if !directory.metadata(relative)?.is_file() {
            return Err(StorageError::InvalidPath);
        }
        let mut file = directory.open(relative)?;
        let before = file.metadata()?;
        if !before.is_file() || before.len() > MAX_SOURCE as u64 {
            return Err(StorageError::InvalidSource);
        }
        let mut bytes = Vec::with_capacity(before.len() as usize);
        file.by_ref()
            .take(MAX_SOURCE as u64 + 1)
            .read_to_end(&mut bytes)?;
        let after = file.metadata()?;
        if bytes.len() as u64 != before.len()
            || before.len() != after.len()
            || before.modified()? != after.modified()?
        {
            return Err(StorageError::Busy);
        }
        String::from_utf8(bytes).map_err(|_| StorageError::InvalidSource)
    }
}
