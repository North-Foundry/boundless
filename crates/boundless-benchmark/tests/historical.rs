//! Controlled historical repository tests for worktrees and build reuse.

use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};

use boundless_benchmark::build::{BuildManager, BuildOutcome};

struct ScratchRepository {
    path: PathBuf,
}

static SCRATCH_COUNTER: AtomicUsize = AtomicUsize::new(0);

impl ScratchRepository {
    fn create() -> Self {
        let path = std::env::temp_dir().join(format!(
            "boundless-benchmark-history-test-{}-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos(),
            SCRATCH_COUNTER.fetch_add(1, Ordering::SeqCst)
        ));
        fs::create_dir_all(&path).expect("scratch directory");
        let repository = Self { path };
        repository.git(&["init", "--quiet"]);
        repository.git(&["config", "user.name", "Boundless Benchmark Test"]);
        repository.git(&["config", "user.email", "benchmark@example.invalid"]);
        repository
    }

    fn write_worker(&self, body: &str) {
        fs::write(
            self.path.join("Cargo.toml"),
            r#"[workspace]
members = ["crates/boundless-benchmark"]
resolver = "3"
"#,
        )
        .expect("workspace manifest");
        let root = self.path.join("crates/boundless-benchmark");
        fs::create_dir_all(root.join("src")).expect("worker directory");
        fs::write(
            root.join("Cargo.toml"),
            r#"[package]
name = "boundless-benchmark"
version = "0.1.0"
edition = "2021"

[[bin]]
name = "boundless-benchmark"
path = "src/main.rs"
"#,
        )
        .expect("manifest");
        fs::write(root.join("src/main.rs"), body).expect("source");
        fs::write(
            self.path.join("Cargo.lock"),
            r#"version = 3

[[package]]
name = "boundless-benchmark"
version = "0.1.0"
"#,
        )
        .expect("lock");
    }

    fn commit(&self, message: &str) -> String {
        self.git(&["add", "."]);
        self.git(&["commit", "--quiet", "-m", message]);
        self.output(&["rev-parse", "HEAD"]).trim().to_owned()
    }

    fn git(&self, arguments: &[&str]) {
        let output = Command::new("git")
            .current_dir(&self.path)
            .args(arguments)
            .output()
            .expect("git command");
        assert!(
            output.status.success(),
            "git {:?} failed: {}",
            arguments,
            String::from_utf8_lossy(&output.stderr)
        );
    }

    fn output(&self, arguments: &[&str]) -> String {
        let output = Command::new("git")
            .current_dir(&self.path)
            .args(arguments)
            .output()
            .expect("git command");
        assert!(output.status.success(), "git command failed");
        String::from_utf8(output.stdout).expect("utf8")
    }

    fn worktree_count(&self) -> usize {
        self.output(&["worktree", "list", "--porcelain"])
            .lines()
            .filter(|line| line.starts_with("worktree "))
            .count()
    }
}

impl Drop for ScratchRepository {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.path);
    }
}

fn worker_body(value: &str) -> String {
    format!("fn main() {{ println!(\"{value}\"); }}\n")
}

#[test]
fn builds_reuse_worktrees_and_clean_up_after_drop() {
    let repository = ScratchRepository::create();
    repository.write_worker(&worker_body("first"));
    let first = repository.commit("first worker");
    repository.write_worker(&worker_body("second"));
    let second = repository.commit("second worker");
    let before_status = repository.output(&["status", "--porcelain"]);
    let before_worktrees = repository.worktree_count();
    let mut builds = BuildManager::new();

    let first_build = match builds.ensure_built(&repository.path, &first, None) {
        BuildOutcome::Ready(build) => build,
        BuildOutcome::Failed(message) => panic!("first historical worker failed: {message}"),
        BuildOutcome::Unsupported(message) => {
            panic!("first historical worker is unsupported: {message}")
        }
    };
    assert!(first_build.binary.is_file());
    let first_container = first_build
        .binary
        .parent()
        .and_then(Path::parent)
        .and_then(Path::parent)
        .expect("target container")
        .to_path_buf();
    assert!(first_container.is_dir());

    let BuildOutcome::Ready(reused) = builds.ensure_built(&repository.path, &first, None) else {
        panic!("cached worker was not reused");
    };
    assert_eq!(reused.binary, first_build.binary);
    assert_eq!(builds.cached_attempts(), 1);

    let BuildOutcome::Ready(second_build) = builds.ensure_built(&repository.path, &second, None)
    else {
        panic!("second historical worker did not build");
    };
    assert!(second_build.binary.is_file());
    assert_eq!(builds.cached_attempts(), 2);
    assert_eq!(repository.worktree_count(), before_worktrees + 2);

    drop(builds);
    assert!(!first_container.exists());
    assert_eq!(repository.worktree_count(), before_worktrees);
    assert_eq!(repository.output(&["status", "--porcelain"]), before_status);
}

#[test]
fn caches_failed_and_unsupported_builds() {
    let repository = ScratchRepository::create();
    repository.write_worker("fn main() { this_does_not_compile }\n");
    let broken = repository.commit("broken worker");
    let mut builds = BuildManager::new();
    assert!(matches!(
        builds.ensure_built(&repository.path, &broken, None),
        BuildOutcome::Failed(_)
    ));
    let attempts = builds.cached_attempts();
    assert!(matches!(
        builds.ensure_built(&repository.path, &broken, None),
        BuildOutcome::Failed(_)
    ));
    assert_eq!(builds.cached_attempts(), attempts);

    fs::remove_dir_all(repository.path.join("crates")).expect("remove crate");
    fs::write(repository.path.join("README.md"), "no worker here\n").expect("write");
    let unsupported = repository.commit("remove worker");
    assert!(matches!(
        builds.ensure_built(&repository.path, &unsupported, None),
        BuildOutcome::Unsupported(_)
    ));
}

#[test]
fn rejects_missing_commits_without_touching_the_checkout() {
    let repository = ScratchRepository::create();
    repository.write_worker(&worker_body("only"));
    let commit = repository.commit("only worker");
    let before = repository.output(&["status", "--porcelain"]);
    let mut builds = BuildManager::new();
    let invalid = "0".repeat(commit.len());
    assert!(matches!(
        builds.ensure_built(&repository.path, &invalid, None),
        BuildOutcome::Failed(_)
    ));
    assert_eq!(repository.output(&["status", "--porcelain"]), before);
}
