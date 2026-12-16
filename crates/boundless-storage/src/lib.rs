//! Capability-scoped access to immutable program inputs.
//!
//! The companion `boundless-storage-helper` binary reads and edits programs
//! through the directories selected by the desktop application.

#![forbid(unsafe_code)]
mod program_path;
mod program_store;

pub use program_path::{validate_directory_path, validate_program_path};
pub use program_store::{MAX_SOURCE, Storage, StorageError};
