//! Detached Git worktrees and temporary directories for benchmark runs.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Output, Stdio};
use std::sync::atomic::{AtomicUsize, Ordering};

const TEMPORARY_PATH_ATTEMPTS: usize = 100;
static TEMPORARY_PATH_COUNTER: AtomicUsize = AtomicUsize::new(0);

/// A temporary directory for benchmark fixtures, removed when dropped.
pub struct TemporaryDirectory {
    path: PathBuf,
}

impl TemporaryDirectory {
    /// Reserve an empty directory under the system temporary directory.
    pub fn create() -> Result<Self, String> {
        reserve_temporary_directory().map(|path| Self { path })
    }

    /// Return the directory path for fixture setup.
    pub fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for TemporaryDirectory {
    fn drop(&mut self) {
        remove_exact_path(&self.path);
    }
}

/// A detached Git worktree owned by the current run.
pub(crate) struct TemporaryWorktree {
    repository_root: PathBuf,
    container: PathBuf,
    path: PathBuf,
    cleaned: bool,
}

impl TemporaryWorktree {
    /// Reserve a unique container and add one detached worktree below it.
    /// On failure, attempt to remove the resources created for the checkout.
    pub(crate) fn create(repository_root: &Path, commit: &str) -> Result<Self, String> {
        let container = reserve_temporary_directory()?;
        let path = container.join("checkout");
        let output = Command::new("git")
            .arg("-C")
            .arg(repository_root)
            .args(["worktree", "add", "--detach"])
            .arg(&path)
            .arg(commit)
            .output();
        match output {
            Ok(output) if output.status.success() => Ok(Self {
                repository_root: repository_root.to_path_buf(),
                container,
                path,
                cleaned: false,
            }),
            Ok(output) => {
                cleanup_worktree(repository_root, &path);
                remove_exact_path(&container);
                Err(command_failure("git worktree add", &output))
            }
            Err(error) => {
                remove_exact_path(&container);
                Err(format!("cannot execute git worktree add: {error}"))
            }
        }
    }

    /// Return the checkout path inside the owned temporary container.
    pub(crate) fn path(&self) -> &Path {
        &self.path
    }

    /// Return the directory that owns the checkout and its temporary resources.
    pub(crate) fn container(&self) -> &Path {
        &self.container
    }

    /// Remove the owned worktree and container, reporting cleanup failures.
    /// Dropping the owner without calling this method also attempts cleanup.
    pub(crate) fn cleanup(mut self) -> Result<(), String> {
        if self.cleaned {
            return Ok(());
        }
        let result = cleanup_worktree_checked(&self.repository_root, &self.path);
        remove_exact_path(&self.container);
        self.cleaned = true;
        let leftover = self.path.exists() || self.container.exists();
        result?;
        if leftover {
            return Err(format!(
                "temporary worktree resources remain at {} or {}",
                self.path.display(),
                self.container.display()
            ));
        }
        Ok(())
    }
}

impl Drop for TemporaryWorktree {
    fn drop(&mut self) {
        if !self.cleaned {
            cleanup_worktree(&self.repository_root, &self.path);
            remove_exact_path(&self.container);
            self.cleaned = true;
        }
    }
}

fn cleanup_worktree(repository_root: &Path, path: &Path) {
    let _ = Command::new("git")
        .arg("-C")
        .arg(repository_root)
        .args(["worktree", "remove", "--force"])
        .arg(path)
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status();
    remove_exact_path(path);
}

fn cleanup_worktree_checked(repository_root: &Path, path: &Path) -> Result<(), String> {
    let output = Command::new("git")
        .arg("-C")
        .arg(repository_root)
        .args(["worktree", "remove", "--force"])
        .arg(path)
        .output()
        .map_err(|error| format!("cannot execute git worktree remove: {error}"))?;
    if !output.status.success() && path.exists() {
        return Err(command_failure("git worktree remove", &output));
    }
    remove_exact_path(path);
    Ok(())
}

fn remove_exact_path(path: &Path) {
    if path.is_dir() {
        let _ = fs::remove_dir_all(path);
    } else if path.exists() {
        let _ = fs::remove_file(path);
    }
}

/// Reserve a unique temporary directory atomically.
pub(crate) fn reserve_temporary_directory() -> Result<PathBuf, String> {
    for _ in 0..TEMPORARY_PATH_ATTEMPTS {
        let path = std::env::temp_dir().join(format!(
            "boundless-benchmark-worktree-{}-{}",
            std::process::id(),
            TEMPORARY_PATH_COUNTER.fetch_add(1, Ordering::SeqCst)
        ));
        match fs::create_dir(&path) {
            Ok(()) => return Ok(path),
            Err(error) if error.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(error) => {
                return Err(format!(
                    "cannot create temporary directory {}: {error}",
                    path.display()
                ));
            }
        }
    }
    Err(format!(
        "cannot reserve a unique temporary directory after {TEMPORARY_PATH_ATTEMPTS} attempts"
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    /**
     * Verify that dropping a fixture directory removes its contents.
     */
    #[test]
    fn temporary_directory_removes_its_fixtures() {
        let directory = TemporaryDirectory::create().unwrap();
        let path = directory.path().to_path_buf();
        fs::write(path.join("fixture"), b"program").unwrap();
        drop(directory);
        assert!(!path.exists());
    }
}

fn command_failure(command: &str, output: &Output) -> String {
    let error = String::from_utf8_lossy(&output.stderr).trim().to_owned();
    if error.is_empty() {
        format!("{command} failed with status {}", output.status)
    } else {
        format!("{command} failed with status {}: {error}", output.status)
    }
}
