//! Read-only Git inspection and immutable reference resolution.

use std::path::{Path, PathBuf};
use std::process::{Command, Output};

use thiserror::Error;

use crate::metadata::fnv1a;

/// A repository discovered from a working directory.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct GitRepository {
    root: PathBuf,
}

impl GitRepository {
    /// Discover the repository containing the supplied directory.
    pub fn discover(start: impl AsRef<Path>) -> Result<Self, GitError> {
        let start = start.as_ref();
        let output = Command::new("git")
            .arg("-C")
            .arg(start)
            .args(["rev-parse", "--show-toplevel"])
            .output()
            .map_err(|error| GitError::Unavailable(error.to_string()))?;
        if !output.status.success() {
            return Err(GitError::Unavailable(command_failure(
                "git rev-parse",
                &output,
            )));
        }
        let root = String::from_utf8(output.stdout)
            .map_err(|error| GitError::Unavailable(error.to_string()))?;
        Ok(Self {
            root: PathBuf::from(root.trim()),
        })
    }

    /// Return the repository working directory.
    pub fn root(&self) -> &Path {
        &self.root
    }

    /// Resolve one reference to a complete commit object identifier.
    ///
    /// Moving references are resolved once by the orchestrator before execution.
    pub fn resolve_commit(&self, reference: &str) -> Result<String, GitError> {
        validate_reference(reference)?;
        let revision = format!("{reference}^{{commit}}");
        let output = self.run(&[
            "rev-parse",
            "--verify",
            "--end-of-options",
            revision.as_str(),
        ])?;
        let commit = String::from_utf8(output.stdout)
            .map_err(|error| GitError::InvalidOutput(error.to_string()))?
            .trim()
            .to_owned();
        if commit.is_empty() {
            return Err(GitError::InvalidOutput(
                "git returned an empty commit identifier".to_owned(),
            ));
        }
        Ok(commit)
    }

    /// Resolve HEAD to a commit identifier.
    /// Returns an error when HEAD is unborn or cannot be resolved.
    pub fn head(&self) -> Result<String, GitError> {
        self.resolve_commit("HEAD")
    }

    /// Return the current branch name, or `None` for detached HEAD.
    pub fn branch(&self) -> Option<String> {
        let output = self.run(&["rev-parse", "--abbrev-ref", "HEAD"]).ok()?;
        let branch = String::from_utf8(output.stdout).ok()?.trim().to_owned();
        (branch != "HEAD" && !branch.is_empty()).then_some(branch)
    }

    /// Return the repository object format, when Git exposes it.
    pub fn object_format(&self) -> Option<String> {
        let output = self.run(&["rev-parse", "--show-object-format"]).ok()?;
        let format = String::from_utf8(output.stdout).ok()?.trim().to_owned();
        (!format.is_empty()).then_some(format)
    }

    /// Report whether tracked or untracked files differ from HEAD.
    pub fn is_dirty(&self) -> Result<bool, GitError> {
        Ok(!self.status_porcelain()?.trim().is_empty())
    }

    /// Return the porcelain status used as dirty-tree evidence.
    pub fn status_porcelain(&self) -> Result<String, GitError> {
        let output = self.run(&["status", "--porcelain=v1", "--untracked-files=all"])?;
        String::from_utf8(output.stdout).map_err(|error| GitError::InvalidOutput(error.to_string()))
    }

    /// Return a stable fingerprint of tracked and untracked working-tree content.
    ///
    /// This is provenance for `--worktree` measurements, not a cryptographic
    /// source identity and not a substitute for a commit identifier.
    pub fn source_fingerprint(&self) -> Result<String, GitError> {
        let mut hash = 0xcbf2_9ce4_8422_2325u64;
        for arguments in [
            ["rev-parse", "HEAD"].as_slice(),
            ["diff", "--binary", "HEAD"].as_slice(),
            ["status", "--porcelain=v1", "--untracked-files=all"].as_slice(),
        ] {
            let output = self.run(arguments)?;
            hash ^= fnv1a(&output.stdout);
        }
        let untracked = self.run(&["ls-files", "--others", "--exclude-standard", "-z"])?;
        for path in untracked
            .stdout
            .split(|byte| *byte == 0)
            .filter(|path| !path.is_empty())
        {
            let path = PathBuf::from(String::from_utf8_lossy(path).into_owned());
            let contents = std::fs::read(self.root.join(path))?;
            hash ^= fnv1a(&contents);
        }
        Ok(format!("{hash:016x}"))
    }

    /**
     * Run one read-only Git command and require success.
     */
    fn run(&self, arguments: &[&str]) -> Result<Output, GitError> {
        let output = Command::new("git")
            .arg("-C")
            .arg(&self.root)
            .args(arguments)
            .output()
            .map_err(|error| GitError::Unavailable(error.to_string()))?;
        if !output.status.success() {
            return Err(GitError::Command(command_failure("git", &output)));
        }
        Ok(output)
    }
}

/// A rejected Git inspection or reference resolution.
#[derive(Debug, Error)]
pub enum GitError {
    #[error("Git is unavailable: {0}")]
    /// Git could not be invoked or repository discovery failed.
    Unavailable(
        /// Diagnostic from Git invocation or discovery.
        String,
    ),
    #[error("Git command failed: {0}")]
    /// A Git command exited unsuccessfully.
    Command(
        /// Command failure diagnostic, including exit status when available.
        String,
    ),
    #[error("Git returned invalid output: {0}")]
    /// Git returned output that could not be interpreted.
    InvalidOutput(
        /// Description of the unexpected output.
        String,
    ),
    #[error("invalid Git reference: {0:?}")]
    /// The supplied reference failed input validation.
    InvalidReference(
        /// The rejected reference.
        String,
    ),
    #[error("filesystem error: {0}")]
    /// A filesystem operation during source inspection failed.
    Io(
        /// Underlying filesystem error.
        #[from]
        std::io::Error,
    ),
}

/// Reject empty, oversized, option-like, or whitespace-containing references.
///
/// This checks argument safety only; Git still determines whether the reference
/// resolves to a commit.
pub fn validate_reference(reference: &str) -> Result<(), GitError> {
    if reference.is_empty()
        || reference.len() > 256
        || reference.starts_with('-')
        || reference
            .chars()
            .any(|character| character.is_control() || character.is_whitespace())
    {
        return Err(GitError::InvalidReference(reference.to_owned()));
    }
    Ok(())
}

/**
 * Collapse child-process diagnostics into one readable message.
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
    use std::process::Stdio;

    #[test]
    fn rejects_option_like_and_padded_references() {
        assert!(validate_reference("--upload-pack=evil").is_err());
        assert!(validate_reference("HEAD branch").is_err());
        assert!(validate_reference("HEAD").is_ok());
        assert!(validate_reference("0123456789abcdef").is_ok());
    }

    #[test]
    fn resolves_head_without_changing_the_checkout() {
        let repository = GitRepository::discover(env!("CARGO_MANIFEST_DIR")).expect("repository");
        let before = repository.status_porcelain().expect("status");
        let commit = repository.head().expect("head");
        assert!(!commit.is_empty());
        assert_eq!(repository.status_porcelain().expect("status"), before);
    }

    #[test]
    fn fingerprints_are_stable_within_one_tree() {
        let repository = GitRepository::discover(env!("CARGO_MANIFEST_DIR")).expect("repository");
        let first = repository.source_fingerprint().expect("fingerprint");
        let second = repository.source_fingerprint().expect("fingerprint");
        assert_eq!(first, second);
    }

    #[test]
    fn scratch_repository_head_resolution() {
        let directory = tempfile::tempdir().expect("tempdir");
        let status = Command::new("git")
            .args(["init", "--quiet"])
            .current_dir(directory.path())
            .status()
            .expect("git init");
        assert!(status.success());
        std::fs::write(directory.path().join("tracked.txt"), "tracked\n").expect("write");
        for arguments in [
            vec!["add", "tracked.txt"],
            vec![
                "-c",
                "user.name=Boundless Benchmark Test",
                "-c",
                "user.email=benchmark@example.invalid",
                "commit",
                "--quiet",
                "-m",
                "initial",
            ],
        ] {
            let status = Command::new("git")
                .args(&arguments)
                .current_dir(directory.path())
                .stdout(Stdio::null())
                .stderr(Stdio::null())
                .status()
                .expect("git");
            assert!(status.success());
        }
        let repository = GitRepository::discover(directory.path()).expect("repository");
        let commit = repository.head().expect("head");
        let expected = if repository.object_format().as_deref() == Some("sha256") {
            64
        } else {
            40
        };
        assert_eq!(commit.len(), expected);
        assert!(!repository.is_dirty().expect("dirty"));
    }
}
