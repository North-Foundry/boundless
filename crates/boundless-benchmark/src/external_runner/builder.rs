use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::Instant;

use crate::blb::BlbDefinition;
use crate::git::GitRepository;
use crate::metadata::{BuildMetadata, display_path, fnv1a, parse_artifact_profile};
use crate::worktree::{TemporaryWorktree, reserve_temporary_directory};

use super::process::{apply_env, duration_ns, truncate_diagnostics};

/// Result of compiling one crate-owned benchmark against a target revision.
pub(super) struct ExternalBuild {
    pub(super) binary: PathBuf,
    pub(super) metadata: BuildMetadata,
    pub(super) details: BTreeMap<String, String>,
    pub(super) build_duration_ns: u64,
}

pub(super) enum ExternalBuildOutcome {
    Ready(Box<ExternalBuild>),
    Unsupported(String),
    Incompatible(String, Option<String>),
    Failed(String, Option<String>),
}

enum CachedBuild {
    Ready(Box<ExternalBuild>),
    Unsupported(String),
    Incompatible(String, Option<String>),
    Failed(String, Option<String>),
}

pub(super) struct ExternalBuildManager {
    repository_root: PathBuf,
    toolkit_path: PathBuf,
    lockfile_source: Option<PathBuf>,
    subject_features: Vec<String>,
    toolkit_features: Vec<String>,
    target: Option<String>,
    pub(super) env_overrides: Vec<(String, String)>,
    bin_directory: Option<PathBuf>,
    target_directory: Option<PathBuf>,
    cache: BTreeMap<String, CachedBuild>,
    cleanup_errors: Vec<String>,
}

impl ExternalBuildManager {
    pub(super) fn new(
        repository_root: &Path,
        toolkit_path: PathBuf,
        lockfile_source: Option<PathBuf>,
        subject_features: Vec<String>,
        toolkit_features: Vec<String>,
        target: Option<String>,
        env_overrides: Vec<(String, String)>,
    ) -> Self {
        Self {
            repository_root: repository_root.to_path_buf(),
            toolkit_path,
            lockfile_source,
            subject_features,
            toolkit_features,
            target,
            env_overrides,
            bin_directory: None,
            target_directory: None,
            cache: BTreeMap::new(),
            cleanup_errors: Vec::new(),
        }
    }

    pub(super) fn ensure_built(
        &mut self,
        repository: &GitRepository,
        definition: &BlbDefinition,
        implementation_source: &str,
        commit: &str,
        use_worktree: bool,
    ) -> ExternalBuildOutcome {
        let implementation_fingerprint = definition
            .implementation_fingerprint()
            .unwrap_or_else(|_| "unavailable".to_owned());
        let source_identity = if use_worktree {
            let fingerprint = repository
                .source_fingerprint()
                .unwrap_or_else(|_| "unknown".to_owned());
            format!("WORKTREE:{fingerprint}")
        } else {
            commit.to_owned()
        };
        let key = format!(
            "{source_identity}|{}|{implementation_fingerprint}|{}|{}|{}|{:?}|{:?}|{:?}|{:?}",
            definition.crate_name,
            definition.benchmark_id,
            env!("CARGO_PKG_VERSION"),
            self.toolkit_path.display(),
            self.subject_features,
            self.toolkit_features,
            self.target,
            self.env_overrides,
        );
        if let Some(cached) = self.cache.get(&key) {
            return match cached {
                CachedBuild::Ready(build) => ExternalBuildOutcome::Ready(Box::new(ExternalBuild {
                    binary: build.binary.clone(),
                    metadata: build.metadata.clone(),
                    details: build.details.clone(),
                    build_duration_ns: build.build_duration_ns,
                })),
                CachedBuild::Unsupported(message) => {
                    ExternalBuildOutcome::Unsupported(message.clone())
                }
                CachedBuild::Incompatible(message, diagnostics) => {
                    ExternalBuildOutcome::Incompatible(message.clone(), diagnostics.clone())
                }
                CachedBuild::Failed(message, diagnostics) => {
                    ExternalBuildOutcome::Failed(message.clone(), diagnostics.clone())
                }
            };
        }
        let build = self.build(
            repository,
            definition,
            implementation_source,
            commit,
            use_worktree,
        );
        self.cache.insert(
            key,
            match &build {
                ExternalBuildOutcome::Ready(build) => CachedBuild::Ready(Box::new(ExternalBuild {
                    binary: build.binary.clone(),
                    metadata: build.metadata.clone(),
                    details: build.details.clone(),
                    build_duration_ns: build.build_duration_ns,
                })),
                ExternalBuildOutcome::Unsupported(message) => {
                    CachedBuild::Unsupported(message.clone())
                }
                ExternalBuildOutcome::Incompatible(message, diagnostics) => {
                    CachedBuild::Incompatible(message.clone(), diagnostics.clone())
                }
                ExternalBuildOutcome::Failed(message, diagnostics) => {
                    CachedBuild::Failed(message.clone(), diagnostics.clone())
                }
            },
        );
        build
    }

    #[allow(clippy::too_many_arguments)]
    fn build(
        &mut self,
        repository: &GitRepository,
        definition: &BlbDefinition,
        implementation_source: &str,
        commit: &str,
        use_worktree: bool,
    ) -> ExternalBuildOutcome {
        let start = Instant::now();
        let worktree = if use_worktree {
            None
        } else {
            match TemporaryWorktree::create(&self.repository_root, commit) {
                Ok(worktree) => Some(worktree),
                Err(message) => {
                    return ExternalBuildOutcome::Failed(
                        format!("cannot create temporary worktree for {commit}: {message}"),
                        None,
                    );
                }
            }
        };
        let container = if let Some(worktree) = &worktree {
            worktree.container().to_path_buf()
        } else {
            match reserve_temporary_directory() {
                Ok(path) => path,
                Err(message) => {
                    return ExternalBuildOutcome::Failed(message, None);
                }
            }
        };
        let subject_root = if let Some(worktree) = &worktree {
            worktree.path().to_path_buf()
        } else {
            self.repository_root.clone()
        };
        let subject_crate = subject_root.join("crates").join(&definition.crate_name);
        if !subject_crate.join("Cargo.toml").is_file() {
            let message = format!(
                "commit {commit} does not contain crates/{}/Cargo.toml",
                definition.crate_name
            );
            self.cleanup_workspace(worktree, &container);
            return ExternalBuildOutcome::Unsupported(message);
        }
        let harness = container.join("harness");
        let harness_src = harness.join("src");
        if let Err(error) = fs::create_dir_all(&harness_src) {
            self.cleanup_workspace(worktree, &container);
            return ExternalBuildOutcome::Failed(
                format!("cannot create benchmark harness: {error}"),
                None,
            );
        }
        if let Err(error) = fs::write(harness_src.join("main.rs"), implementation_source) {
            self.cleanup_workspace(worktree, &container);
            return ExternalBuildOutcome::Failed(
                format!("cannot stage benchmark source: {error}"),
                None,
            );
        }
        let mut manifest = harness_manifest(
            &definition.crate_name,
            &subject_crate,
            &self.toolkit_path,
            &self.subject_features,
            &self.toolkit_features,
        );
        append_workspace_dependencies(
            &mut manifest,
            implementation_source,
            &subject_root,
            &definition.crate_name,
        );
        if let Err(error) = fs::write(harness.join("Cargo.toml"), manifest) {
            self.cleanup_workspace(worktree, &container);
            return ExternalBuildOutcome::Failed(
                format!("cannot write harness manifest: {error}"),
                None,
            );
        }
        // Configure Cargo explicitly from the checked-out repository so local
        // configuration actually participates in both normal and replay builds.
        for relative in [".cargo/config.toml", ".cargo/config"] {
            let source = subject_root.join(relative);
            if source.is_file() {
                let destination = container.join(relative);
                if let Some(parent) = destination.parent() {
                    let _ = fs::create_dir_all(parent);
                }
                if let Err(error) = fs::copy(&source, &destination) {
                    self.cleanup_workspace(worktree, &container);
                    return ExternalBuildOutcome::Failed(
                        format!("cannot stage Cargo configuration: {error}"),
                        None,
                    );
                }
                break;
            }
        }
        // Seed the isolated harness with the repository lockfile so offline
        // resolution reuses already pinned dependency versions, including
        // versions that the registry index has marked yanked since the lock
        // was created. Cargo may update the root package entry without
        // selecting a different dependency version.
        let repository_lock = self
            .lockfile_source
            .clone()
            .filter(|path| path.is_file())
            .or_else(|| {
                let worktree_lock = subject_root.join("Cargo.lock");
                worktree_lock.is_file().then_some(worktree_lock)
            })
            .or_else(|| {
                let current = self.repository_root.join("Cargo.lock");
                current.is_file().then_some(current)
            })
            .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("../../Cargo.lock"));
        if repository_lock.is_file()
            && let Err(error) = fs::copy(&repository_lock, harness.join("Cargo.lock"))
        {
            self.cleanup_workspace(worktree, &container);
            return ExternalBuildOutcome::Failed(
                format!("cannot seed harness lockfile: {error}"),
                None,
            );
        }
        if self.target_directory.is_none() {
            match reserve_temporary_directory() {
                Ok(path) => self.target_directory = Some(path),
                Err(message) => {
                    self.cleanup_workspace(worktree, &container);
                    return ExternalBuildOutcome::Failed(message, None);
                }
            }
        }
        let target_directory = self
            .target_directory
            .as_ref()
            .expect("target directory reserved above")
            .clone();
        let mut command = Command::new("cargo");
        command
            .args(["build", "--release", "--offline", "--manifest-path"])
            .arg(harness.join("Cargo.toml"))
            .arg("--target-dir")
            .arg(&target_directory)
            .current_dir(&harness);
        if let Some(target) = &self.target {
            command.arg("--target").arg(target);
        }
        command
            .args(["--message-format=json-render-diagnostics"])
            .stdin(Stdio::null());
        apply_env(&mut command, &self.env_overrides);
        let output = command.output();
        let (status, stdout, stderr) = match output {
            Ok(output) => (output.status, output.stdout, output.stderr),
            Err(error) => {
                self.cleanup_workspace(worktree, &container);
                return ExternalBuildOutcome::Failed(
                    format!("cannot execute cargo build: {error}"),
                    None,
                );
            }
        };
        let stdout_text = String::from_utf8_lossy(&stdout);
        let stderr_text = String::from_utf8_lossy(&stderr);
        let (executable, profile, final_features) =
            parse_cargo_output(&stdout_text, &definition.crate_name);
        if !status.success() {
            let diagnostics = Some(truncate_diagnostics(&stderr_text));
            let message = if status.code().is_none() {
                "cargo build terminated by signal".to_owned()
            } else {
                format!("cargo build failed with status {status}")
            };
            let is_incompatibility = is_build_incompatibility(&stderr_text);
            self.cleanup_workspace(worktree, &container);
            return if is_incompatibility {
                ExternalBuildOutcome::Incompatible(message, diagnostics)
            } else {
                ExternalBuildOutcome::Failed(message, diagnostics.with_stdout(&stdout_text))
            };
        }
        let Some(executable) = executable else {
            self.cleanup_workspace(worktree, &container);
            return ExternalBuildOutcome::Failed(
                "cargo build succeeded without reporting a benchmark executable".to_owned(),
                Some(truncate_diagnostics(&stderr_text)),
            );
        };
        if self.bin_directory.is_none() {
            match reserve_temporary_directory() {
                Ok(path) => self.bin_directory = Some(path),
                Err(message) => {
                    self.cleanup_workspace(worktree, &container);
                    return ExternalBuildOutcome::Failed(message, None);
                }
            }
        }
        let bin_directory = self.bin_directory.as_ref().expect("reserved above");
        let binary_name = format!(
            "harness-{}-{}",
            definition.crate_name,
            implementation_fingerprint_safe(definition)
        );
        let binary = bin_directory.join(binary_name);
        if let Err(error) = fs::copy(&executable, &binary) {
            self.cleanup_workspace(worktree, &container);
            return ExternalBuildOutcome::Failed(
                format!(
                    "cannot copy compiled benchmark binary from {}: {error}",
                    executable.display()
                ),
                None,
            );
        }
        if !binary.is_file() {
            self.cleanup_workspace(worktree, &container);
            return ExternalBuildOutcome::Failed(
                format!(
                    "compiled benchmark binary was not copied to {}",
                    binary.display()
                ),
                Some(truncate_diagnostics(&stderr_text)),
            );
        }
        let build_duration_ns = duration_ns(start.elapsed());
        let harness_lock = harness.join("Cargo.lock");
        let subject_lock = subject_root.join("Cargo.lock");
        let mut metadata =
            BuildMetadata::collect_current_with_env(&container, &subject_root, &self.env_overrides);
        metadata.cargo_profile = "release".to_owned();
        metadata.apply_release_profile_defaults(&container, &subject_root, &self.env_overrides);
        metadata.target_triple = self.target.clone().or_else(|| metadata.rustc_host.clone());
        if let Some(target) = metadata.target_triple.clone()
            && let Some(cfg) = rustc_target_cfg(&target, &self.env_overrides)
        {
            metadata.apply_rustc_target_cfg(&cfg);
        }
        if let Some(profile) = profile {
            metadata.apply_cargo_artifact_profile(&profile);
        }
        metadata.features = final_features;
        metadata.lockfile_fingerprint =
            file_fingerprint(&subject_lock).or_else(|| file_fingerprint(&harness_lock));
        metadata.dependency_fingerprint =
            dependency_fingerprint(&harness, &harness_lock, &self.env_overrides);
        let mut build_command = vec![
            "cargo".to_owned(),
            "build".to_owned(),
            "--release".to_owned(),
            "--offline".to_owned(),
        ];
        if let Some(target) = &self.target {
            build_command.push("--target".to_owned());
            build_command.push(target.clone());
        }
        build_command.push("--message-format=json-render-diagnostics".to_owned());
        metadata.build_command = build_command;
        let mut details = BTreeMap::new();
        if let Some(fingerprint) = file_fingerprint(&subject_lock) {
            details.insert("subject_lockfile_fingerprint".to_owned(), fingerprint);
        }
        if let Some(fingerprint) = file_fingerprint(&harness_lock) {
            details.insert("harness_lockfile_fingerprint".to_owned(), fingerprint);
        }
        details.insert(
            "benchmark_implementation_fingerprint".to_owned(),
            definition
                .implementation_fingerprint()
                .unwrap_or_else(|_| "unavailable".to_owned()),
        );
        details.insert("toolkit_path".to_owned(), display_path(&self.toolkit_path));
        if let Some(config) = [".cargo/config.toml", ".cargo/config"]
            .into_iter()
            .map(|relative| container.join(relative))
            .find(|path| path.is_file())
        {
            details.insert(
                "cargo_config_fingerprint".to_owned(),
                file_fingerprint(&config).unwrap_or_else(|| "unavailable".to_owned()),
            );
        }
        self.cleanup_workspace(worktree, &container);
        let _ = repository;
        ExternalBuildOutcome::Ready(Box::new(ExternalBuild {
            binary,
            metadata,
            details,
            build_duration_ns,
        }))
    }

    fn cleanup_workspace(&mut self, worktree: Option<TemporaryWorktree>, container: &Path) {
        if let Some(worktree) = worktree {
            if let Err(error) = worktree.cleanup() {
                self.cleanup_errors.push(error);
            }
        } else if container.exists() {
            if let Err(error) = fs::remove_dir_all(container) {
                self.cleanup_errors.push(format!(
                    "cannot remove temporary harness directory {}: {error}",
                    container.display()
                ));
            } else if container.exists() {
                self.cleanup_errors.push(format!(
                    "temporary harness directory still exists: {}",
                    container.display()
                ));
            }
        }
    }

    pub(super) fn finish(&mut self) -> Vec<String> {
        if let Some(directory) = self.bin_directory.take()
            && directory.exists()
        {
            if let Err(error) = fs::remove_dir_all(&directory) {
                self.cleanup_errors.push(format!(
                    "cannot remove temporary binary directory {}: {error}",
                    directory.display()
                ));
            } else if directory.exists() {
                self.cleanup_errors.push(format!(
                    "temporary binary directory still exists: {}",
                    directory.display()
                ));
            }
        }
        if let Some(directory) = self.target_directory.take()
            && directory.exists()
        {
            if let Err(error) = fs::remove_dir_all(&directory) {
                self.cleanup_errors.push(format!(
                    "cannot remove temporary build target directory {}: {error}",
                    directory.display()
                ));
            } else if directory.exists() {
                self.cleanup_errors.push(format!(
                    "temporary build target directory still exists: {}",
                    directory.display()
                ));
            }
        }
        std::mem::take(&mut self.cleanup_errors)
    }
}

impl Drop for ExternalBuildManager {
    fn drop(&mut self) {
        let _ = self.finish();
    }
}

fn implementation_fingerprint_safe(definition: &BlbDefinition) -> String {
    definition
        .implementation_fingerprint()
        .unwrap_or_else(|_| definition.fingerprint.clone())
}

/**
 * A benchmark may explicitly import sibling crates from the same Git
 * checkpoint. Never resolve a missing historical crate against today's tree.
 */
fn append_workspace_dependencies(manifest: &mut String, source: &str, root: &Path, subject: &str) {
    let mut added = BTreeSet::new();
    for line in source.lines() {
        let Some(name) = line
            .strip_prefix("extern crate ")
            .and_then(|line| line.strip_suffix(';'))
        else {
            continue;
        };
        if !name.starts_with("boundless_")
            || !name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_')
        {
            continue;
        }
        let package = name.replace('_', "-");
        if package == subject || package == "boundless-benchmark" || !added.insert(name) {
            continue;
        }
        let path = root.join("crates").join(&package);
        let dependency = dependency_spec(&toml_string(&display_path(&path)), &[]);
        manifest.push_str(&format!(
            r#""{package}" = {{ {dependency} }}
"#
        ));
    }
}

fn harness_manifest(
    crate_name: &str,
    subject_crate: &Path,
    toolkit_path: &Path,
    subject_features: &[String],
    toolkit_features: &[String],
) -> String {
    let subject_dependency =
        dependency_spec(&toml_string(&display_path(subject_crate)), subject_features);
    let toolkit_dependency =
        dependency_spec(&toml_string(&display_path(toolkit_path)), toolkit_features);
    format!(
        r#"[package]
name = "boundless-benchmark-harness"
version = "0.0.0"
edition = "2024"
publish = false

[workspace]

[[bin]]
name = "boundless-benchmark-harness"
path = "src/main.rs"

[dependencies]
"{crate_name}" = {{ {subject_dependency} }}
"boundless-benchmark" = {{ {toolkit_dependency}, default-features = false }}
serde = {{ version = "1", features = ["derive"] }}
serde_json = "1"
"#,
        crate_name = crate_name.replace('"', "\\\""),
    )
}

fn dependency_spec(path_literal: &str, features: &[String]) -> String {
    if features.is_empty() {
        format!("path = \"{path_literal}\"")
    } else {
        let features = features
            .iter()
            .map(|feature| format!("\"{}\"", feature.replace('"', "\\\"")))
            .collect::<Vec<_>>()
            .join(", ");
        format!("path = \"{path_literal}\", features = [{features}]")
    }
}

fn toml_string(value: &str) -> String {
    value.replace('\\', "\\\\").replace('"', "\\\"")
}

fn parse_cargo_output(
    stdout: &str,
    subject_crate: &str,
) -> (
    Option<PathBuf>,
    Option<crate::metadata::CargoArtifactProfile>,
    Vec<String>,
) {
    let mut executable = None;
    let mut profile = None;
    let mut features = BTreeSet::new();
    for line in stdout.lines() {
        let Ok(message) = serde_json::from_str::<serde_json::Value>(line) else {
            continue;
        };
        if message.get("reason").and_then(serde_json::Value::as_str) != Some("compiler-artifact") {
            continue;
        }
        let package_id = message
            .get("package_id")
            .and_then(serde_json::Value::as_str)
            .unwrap_or_default();
        let target_name = message
            .get("target")
            .and_then(|target| target.get("name"))
            .and_then(serde_json::Value::as_str);
        let is_harness = target_name == Some("boundless-benchmark-harness");
        let is_subject_library = package_id.contains(subject_crate)
            && message
                .get("target")
                .and_then(|target| target.get("kind"))
                .and_then(serde_json::Value::as_array)
                .is_some_and(|kinds| kinds.iter().any(|kind| kind.as_str() == Some("lib")));
        if !is_harness && !is_subject_library {
            continue;
        }
        for feature in message
            .get("features")
            .and_then(serde_json::Value::as_array)
            .into_iter()
            .flatten()
            .filter_map(serde_json::Value::as_str)
        {
            features.insert(feature.to_owned());
        }
        if !is_harness {
            continue;
        }
        if let Some(path) = message
            .get("executable")
            .and_then(serde_json::Value::as_str)
        {
            executable = Some(PathBuf::from(path));
            profile = parse_artifact_profile(&message);
        }
    }
    (executable, profile, features.into_iter().collect())
}

pub(super) fn is_build_incompatibility(stderr: &str) -> bool {
    stderr.contains("error[E")
        || stderr.contains("could not compile")
        || stderr.contains("no method named")
        || stderr.contains("mismatched types")
        || stderr.contains("unresolved import")
}

trait DiagnosticsExt {
    fn with_stdout(self, stdout: &str) -> Option<String>;
}

impl DiagnosticsExt for Option<String> {
    fn with_stdout(self, stdout: &str) -> Option<String> {
        match self {
            Some(mut value) => {
                if !stdout.trim().is_empty() {
                    value.push('\n');
                    value.push_str(truncate_diagnostics(stdout).as_str());
                }
                Some(value)
            }
            None if !stdout.trim().is_empty() => Some(truncate_diagnostics(stdout)),
            None => None,
        }
    }
}

fn file_fingerprint(path: &Path) -> Option<String> {
    let bytes = fs::read(path).ok()?;
    Some(format!("{:016x}", fnv1a(&bytes)))
}

fn rustc_target_cfg(target: &str, env_overrides: &[(String, String)]) -> Option<String> {
    let mut command = Command::new("rustc");
    command.args(["--print", "cfg", "--target", target]);
    apply_env(&mut command, env_overrides);
    let output = command.output().ok()?;
    output
        .status
        .success()
        .then(|| String::from_utf8_lossy(&output.stdout).into_owned())
}

fn dependency_fingerprint(
    harness: &Path,
    lockfile: &Path,
    env_overrides: &[(String, String)],
) -> Option<String> {
    let mut bytes = fs::read(lockfile).ok()?;
    let mut command = Command::new("cargo");
    command
        .args([
            "metadata",
            "--format-version",
            "1",
            "--offline",
            "--locked",
            "--manifest-path",
        ])
        .arg(harness.join("Cargo.toml"))
        .current_dir(harness)
        .stdin(Stdio::null());
    apply_env(&mut command, env_overrides);
    if let Ok(output) = command.output()
        && output.status.success()
        && let Ok(document) = serde_json::from_slice::<serde_json::Value>(&output.stdout)
        && let Some(packages) = document
            .get("packages")
            .and_then(serde_json::Value::as_array)
    {
        let mut identities: Vec<String> = packages
            .iter()
            .filter_map(|package| {
                let name = package.get("name")?.as_str()?;
                let version = package.get("version")?.as_str()?;
                let source = package
                    .get("source")
                    .and_then(serde_json::Value::as_str)
                    .unwrap_or("local");
                Some(format!("{name}@{version}:{source}"))
            })
            .collect();
        identities.sort();
        identities.dedup();
        bytes.extend_from_slice(identities.join("\n").as_bytes());
    }
    Some(format!("{:016x}", fnv1a(&bytes)))
}

#[cfg(test)]
mod tests {
    use super::*;

    /**
     * Bind only explicit siblings, once and under the selected checkout.
     */
    #[test]
    fn harness_uses_checkpoint_siblings() {
        let mut manifest = String::new();
        append_workspace_dependencies(
            &mut manifest,
            "extern crate boundless_sdk;\nextern crate boundless_sdk;\nextern crate boundless_runtime;\nextern crate boundless_benchmark;\nextern crate boundless_../bad;\nuse boundless_standard::gcode;",
            Path::new("revision"),
            "boundless-runtime",
        );
        assert_eq!(manifest.lines().count(), 1);
        assert!(manifest.contains("revision/crates/boundless-sdk"));
    }
}
