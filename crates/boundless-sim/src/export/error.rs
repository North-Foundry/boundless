use std::io;
use std::path::PathBuf;

/// Errors that can occur while validating or writing a trace export.
#[derive(Debug, thiserror::Error)]
pub enum ExportError {
    /// A target path is invalid or conflicts with the companion path.
    #[error("invalid export path: {0}")]
    InvalidPath(String),
    /// One target already exists and overwrite was not enabled.
    #[error("output already exists: {0}")]
    AlreadyExists(PathBuf),
    /// A target is a directory or symbolic link and cannot safely be replaced.
    #[error("output must be a regular file, not a directory or symbolic link: {0}")]
    UnsafeTarget(PathBuf),
    /// Another Boundless export currently holds this directory's export lock.
    #[error("another export is active in directory: {0}")]
    ExportInProgress(PathBuf),
    /// Serialization of companion metadata failed.
    #[error("failed to serialize trace metadata: {0}")]
    Metadata(#[from] serde_json::Error),
    /// Filesystem operation failed.
    #[error("trace export I/O failed: {0}")]
    Io(#[from] io::Error),
    /// Installation failed after a rollback was attempted.
    #[error("could not install output pair: {install}; rollback also failed: {rollback}")]
    Rollback { install: String, rollback: String },
}
