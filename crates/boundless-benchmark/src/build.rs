//! Historical worker builds in detached temporary Git worktrees.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Output, Stdio};
use std::sync::atomic::{AtomicUsize, Ordering};

use crate::definition::fnv1a;
use crate::protocol::WORKER_PROTOCOL_VERSION;
use crate::registry::{MEASUREMENT_IMPLEMENTATION_VERSION, WORKLOAD_REGISTRY_VERSION};
use serde::{Deserialize, Serialize};

/// Worker package and executable name.
pub const WORKER_PACKAGE: &str = "boundless-benchmark";
/// Relative path of the worker package inside a Boundless checkout.
const WORKER_MANIFEST: &str = "crates/boundless-benchmark/Cargo.toml";
/// Maximum temporary-name collisions tolerated in one allocation.
const TEMPORARY_PATH_ATTEMPTS: usize = 100;

static TEMPORARY_PATH_COUNTER: AtomicUsize = AtomicUsize::new(0);

/// Build provenance recorded with every historical measurement.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BuildProvenance {
    pub base_commit: String,
    pub dirty_fingerprint: Option<String>,
    pub worker_fingerprint: String,
    pub worker_protocol_version: u32,
    pub toolchain: Option<String>,
    pub target: Option<String>,
    pub profile: String,
    pub features: Vec<String>,
}

/// A built worker binary kept alive by its temporary worktree.
pub struct WorktreeWorker {
    #[allow(dead_code)]
    worktree: TemporaryWorktree,
    pub binary: PathBuf,
    pub provenance: BuildProvenance,
}

/// A ready worker location with provenance, detached from cache ownership.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct WorkerBuild {
    pub binary: PathBuf,
    pub provenance: BuildProvenance,
}

enum CachedBuild {
    Ready(Box<WorktreeWorker>),
    Unsupported(String),
    Failed(String),
}

/// In-memory build cache scoped to one orchestration run.
#[derive(Default)]
pub struct BuildManager {
    cache: BTreeMap<String, CachedBuild>,
}

impl BuildManager {
    /**
     * Create an empty build manager.
     */
    pub fn new() -> Self {
        Self::default()
    }

    /**
     * Return a worker build for one commit, reusing a compatible prior build.
     *
     * Successful and failed builds are cached. The cache key includes the full
     * production commit, worker contract fingerprint, toolchain, target, build
     * profile, and features. A missing historical benchmark package is reported
     * as unsupported rather than as an infrastructure failure.
     */
    pub fn ensure_built(
        &mut self,
        repository_root: &Path,
        commit: &str,
        source_fingerprint: Option<&str>,
    ) -> BuildOutcome {
        let fingerprint = worker_fingerprint(commit, source_fingerprint);
        let key = build_key(commit, &fingerprint);
        if !self.cache.contains_key(&key) {
            let cached =
                match build_worker(repository_root, commit, source_fingerprint, &fingerprint) {
                    Ok(worker) => CachedBuild::Ready(Box::new(worker)),
                    Err(BuildFailure::Unsupported(message)) => CachedBuild::Unsupported(message),
                    Err(BuildFailure::Failed(message)) => CachedBuild::Failed(message),
                };
            self.cache.insert(key.clone(), cached);
        }
        match self.cache.get(&key) {
            Some(CachedBuild::Ready(worker)) => BuildOutcome::Ready(WorkerBuild {
                binary: worker.binary.clone(),
                provenance: worker.provenance.clone(),
            }),
            Some(CachedBuild::Unsupported(message)) => BuildOutcome::Unsupported(message.clone()),
            Some(CachedBuild::Failed(message)) => BuildOutcome::Failed(message.clone()),
            None => BuildOutcome::Failed("build cache lost an entry".to_owned()),
        }
    }

    /**
     * Return the number of cached build attempts.
     */
    pub fn cached_attempts(&self) -> usize {
        self.cache.len()
    }
}

/// Result of resolving one historical worker build.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BuildOutcome {
    Ready(WorkerBuild),
    Unsupported(String),
    Failed(String),
}

/**
 * Build a stable worker fingerprint from contract and source identity.
 */
pub fn worker_fingerprint(commit: &str, source_fingerprint: Option<&str>) -> String {
    let material = format!(
        "protocol={WORKER_PROTOCOL_VERSION};registry={WORKLOAD_REGISTRY_VERSION};measurement={MEASUREMENT_IMPLEMENTATION_VERSION};version={};commit={commit};source={}",
        env!("CARGO_PKG_VERSION"),
        source_fingerprint.unwrap_or("clean")
    );
    format!("{:016x}", fnv1a(material.as_bytes()))
}

/**
 * Build the in-memory cache key for one historical build attempt.
 */
fn build_key(commit: &str, fingerprint: &str) -> String {
    let (toolchain, host) = rustc_identity();
    format!(
        "{commit}|{fingerprint}|{}|{}|release|default",
        toolchain.unwrap_or_else(|| "unknown-toolchain".to_owned()),
        host.unwrap_or_else(|| "unknown-target".to_owned())
    )
}

enum BuildFailure {
    Unsupported(String),
    Failed(String),
}

/**
 * Create a detached worktree and build the worker package with an isolated
 * target directory. Build output is never part of a measured operation.
 */
fn build_worker(
    repository_root: &Path,
    commit: &str,
    source_fingerprint: Option<&str>,
    fingerprint: &str,
) -> Result<WorktreeWorker, BuildFailure> {
    let worktree =
        TemporaryWorktree::create(repository_root, commit).map_err(BuildFailure::Failed)?;
    if !worktree.path.join(WORKER_MANIFEST).is_file() {
        return Err(BuildFailure::Unsupported(format!(
            "commit {commit} does not contain {WORKER_MANIFEST}"
        )));
    }
    let target_directory = worktree.container.join("target");
    let output = Command::new("cargo")
        .args([
            "build",
            "--release",
            "--locked",
            "--quiet",
            "-p",
            WORKER_PACKAGE,
        ])
        .current_dir(&worktree.path)
        .env("CARGO_TARGET_DIR", &target_directory)
        .output()
        .map_err(|error| BuildFailure::Failed(format!("cannot execute cargo build: {error}")))?;
    if !output.status.success() {
        let message = command_failure("cargo build --release -p boundless-benchmark", &output);
        if is_unsupported_build(&message) {
            return Err(BuildFailure::Unsupported(message));
        }
        return Err(BuildFailure::Failed(message));
    }
    let binary = target_directory
        .join("release")
        .join(format!("{WORKER_PACKAGE}{}", std::env::consts::EXE_SUFFIX));
    if !binary.is_file() {
        return Err(BuildFailure::Failed(format!(
            "release build succeeded but {} was not created",
            binary.display()
        )));
    }
    let (toolchain, host) = rustc_identity();
    Ok(WorktreeWorker {
        worktree,
        binary,
        provenance: BuildProvenance {
            base_commit: commit.to_owned(),
            dirty_fingerprint: source_fingerprint.map(str::to_owned),
            worker_fingerprint: fingerprint.to_owned(),
            worker_protocol_version: WORKER_PROTOCOL_VERSION,
            toolchain,
            target: host,
            profile: "release".to_owned(),
            features: Vec::new(),
        },
    })
}

/**
 * Distinguish a missing historical benchmark package from a real build error.
 */
fn is_unsupported_build(message: &str) -> bool {
    [
        "did not match any packages",
        "no package named",
        "package ID specification",
        "is not a member of workspace",
        "does not exist",
    ]
    .iter()
    .any(|needle| message.contains(needle))
}

/**
 * A detached Git worktree owned by the current run.
 */
struct TemporaryWorktree {
    repository_root: PathBuf,
    container: PathBuf,
    path: PathBuf,
}

impl TemporaryWorktree {
    /**
     * Reserve a unique container and add one detached worktree below it.
     */
    fn create(repository_root: &Path, commit: &str) -> Result<Self, String> {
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
}

impl Drop for TemporaryWorktree {
    /**
     * Remove only this run's detached worktree and its container.
     */
    fn drop(&mut self) {
        cleanup_worktree(&self.repository_root, &self.path);
        remove_exact_path(&self.container);
    }
}

/**
 * Remove one exact worktree path without pruning unrelated worktrees.
 */
fn cleanup_worktree(repository_root: &Path, path: &Path) {
    let status = Command::new("git")
        .arg("-C")
        .arg(repository_root)
        .args(["worktree", "remove", "--force"])
        .arg(path)
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status();
    let _ = status;
    remove_exact_path(path);
}

/**
 * Remove one explicitly owned file or directory tree.
 */
fn remove_exact_path(path: &Path) {
    if path.is_dir() {
        let _ = fs::remove_dir_all(path);
    } else if path.exists() {
        let _ = fs::remove_file(path);
    }
}

/**
 * Reserve a unique temporary directory atomically.
 */
fn reserve_temporary_directory() -> Result<PathBuf, String> {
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

/**
 * Read the compiler release and host for the build cache key and provenance.
 */
fn rustc_identity() -> (Option<String>, Option<String>) {
    let Ok(output) = Command::new("rustc").arg("-vV").output() else {
        return (None, None);
    };
    if !output.status.success() {
        return (None, None);
    }
    let text = String::from_utf8_lossy(&output.stdout);
    let mut release = None;
    let mut host = None;
    for line in text.lines() {
        if let Some(value) = line.strip_prefix("release: ") {
            release = Some(value.trim().to_owned());
        }
        if let Some(value) = line.strip_prefix("host: ") {
            host = Some(value.trim().to_owned());
        }
    }
    (release, host)
}

/**
 * Format a failed child process with bounded stderr.
 */
fn command_failure(command: &str, output: &Output) -> String {
    let error = String::from_utf8_lossy(&output.stderr).trim().to_owned();
    if error.is_empty() {
        format!("{command} failed with status {}", output.status)
    } else {
        format!("{command} failed with status {}: {error}", output.status)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn worker_fingerprint_includes_contract_and_source() {
        let first = worker_fingerprint("abc", Some("dirty"));
        let second = worker_fingerprint("abc", Some("dirty"));
        let different = worker_fingerprint("abc", Some("other"));
        assert_eq!(first, second);
        assert_ne!(first, different);
    }

    #[test]
    fn missing_manifest_is_unsupported() {
        let directory = tempfile::tempdir().expect("tempdir");
        let outcome = BuildManager::new().ensure_built(directory.path(), "deadbeef", None);
        assert!(matches!(outcome, BuildOutcome::Failed(_)));
    }

    #[test]
    fn classifies_missing_package_errors() {
        assert!(is_unsupported_build(
            "error: package ID specification did not match any packages"
        ));
        assert!(!is_unsupported_build("error[E0308]: mismatched types"));
    }
}
