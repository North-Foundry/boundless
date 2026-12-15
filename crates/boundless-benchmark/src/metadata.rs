//! Reproducibility metadata and conservative source cleanliness checks.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

use serde::{Deserialize, Serialize};

use crate::external::MEASUREMENT_METHODOLOGY_VERSION;
use crate::git::{GitError, GitRepository};

/// Align runtime environment metadata with the actual release benchmark build
/// so comparisons judge hardware/runtime differences separately from build
/// settings already covered by [`BuildMetadata`].
pub fn normalize_environment(
    environment: &mut crate::environment::Environment,
    build: &BuildMetadata,
) {
    environment.build_profile = build.cargo_profile.clone();
    environment.optimization = format!(
        "release profile (optimization level {})",
        build.optimization_level.as_deref().unwrap_or("unavailable")
    );
    environment.rustc_version = build.rustc_version.clone();
    environment.rustc_host = build.rustc_host.clone();
    environment.rustc_target = build.target_triple.clone();
    environment.cargo_features = build.features.clone();
    environment.compiler_flags = build.rustflags.clone();
    environment.target_features = build.target_features.clone();
}

/// Source identity of the benchmark implementation and invocation.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SourceMetadata {
    /// Path to the repository used for source inspection.
    pub repository_root: String,
    /// Commit identifying the benchmark implementation, when available.
    pub implementation_commit: Option<String>,
    /// Reference used to identify the implementation, when available.
    pub implementation_ref: Option<String>,
    /// Whether source inspection found changes outside generated reports.
    pub implementation_dirty: bool,
    /// Paths that contributed to the dirty source status.
    pub implementation_dirty_paths: Vec<String>,
    /// Fingerprint of the benchmark definition used for this run.
    pub definition_fingerprint: String,
    /// Fingerprint of the benchmark implementation used for this run.
    pub implementation_fingerprint: String,
    /// Version of the benchmark workload definition.
    pub benchmark_version: u32,
    /// Version of the benchmark implementation.
    pub implementation_version: u32,
    /// Version of the shared measurement methodology.
    pub methodology_version: u32,
}

/// Source/toolchain/build observations recorded for reproducibility.
/// Unavailable fields remain `None`; they are never inferred from unrelated
/// environment variables or presented as verified values.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BuildMetadata {
    /// Version of the benchmark toolkit.
    pub toolkit_version: String,
    /// Version of the shared measurement methodology.
    pub methodology_version: u32,
    /// Rust compiler release, if available.
    pub rustc_version: Option<String>,
    /// Host triple of the Rust compiler, if available.
    pub rustc_host: Option<String>,
    /// Cargo version, if available.
    pub cargo_version: Option<String>,
    /// Compilation target triple, if recorded.
    pub target_triple: Option<String>,
    /// Architecture of the running benchmark tool, if known.
    pub target_architecture: Option<String>,
    /// Cargo profile used to build the benchmark tool or harness.
    pub cargo_profile: String,
    /// Compiler optimization level, if known.
    pub optimization_level: Option<String>,
    /// Debug information setting, if known.
    pub debug_info: Option<String>,
    /// Whether debug assertions were enabled, if known.
    pub debug_assertions: Option<bool>,
    /// Link time optimization setting, if known.
    pub lto: Option<String>,
    /// Configured number of code generation units, if known.
    pub codegen_units: Option<u64>,
    /// Compiler panic strategy, if known.
    pub panic_strategy: Option<String>,
    /// Features recorded for the build.
    pub features: Vec<String>,
    /// Rust compiler flags, if recorded.
    pub rustflags: Option<String>,
    /// Target CPU features, if recorded.
    pub target_features: Option<String>,
    /// Fingerprint of the repository Cargo configuration, if present.
    pub cargo_config_fingerprint: Option<String>,
    /// Fingerprint of the subject Cargo lockfile, if found.
    pub lockfile_fingerprint: Option<String>,
    /// Command arguments used to build the harness, when recorded.
    pub build_command: Vec<String>,
}

impl BuildMetadata {
    /// Collect the effective metadata of the currently compiled toolkit and
    /// the Cargo configuration visible from `repository_root`.
    pub fn collect_current(repository_root: &Path, subject_root: &Path) -> Self {
        Self::collect_current_with_env(repository_root, subject_root, &[])
    }

    /// Collect metadata while applying explicit build environment overrides
    /// such as `RUSTUP_TOOLCHAIN` used during replay.
    pub fn collect_current_with_env(
        repository_root: &Path,
        subject_root: &Path,
        env_overrides: &[(String, String)],
    ) -> Self {
        let cargo_version = runtime_version("cargo", &["-V"], env_overrides)
            .or_else(|| nonempty(option_env!("BOUNDLESS_BENCHMARK_CARGO_VERSION")));
        let mut rustc_command = Command::new("rustc");
        rustc_command.arg("-vV");
        for (name, value) in env_overrides {
            rustc_command.env(name, value);
        }
        let rustc_identity = rustc_command.output().ok().and_then(|output| {
            output
                .status
                .success()
                .then(|| String::from_utf8_lossy(&output.stdout).into_owned())
        });
        let rustc_version = rustc_identity
            .as_deref()
            .and_then(|text| {
                text.lines()
                    .find_map(|line| line.strip_prefix("release: "))
                    .map(str::to_owned)
            })
            .or_else(|| nonempty(option_env!("BOUNDLESS_BENCHMARK_RUSTC_VERSION")));
        let rustc_host = rustc_identity
            .as_deref()
            .and_then(|text| {
                text.lines()
                    .find_map(|line| line.strip_prefix("host: "))
                    .map(str::to_owned)
            })
            .or_else(|| nonempty(option_env!("BOUNDLESS_BENCHMARK_RUSTC_HOST")));
        let target_triple = nonempty(option_env!("BOUNDLESS_BENCHMARK_TARGET"));
        let cargo_profile = nonempty(option_env!("BOUNDLESS_BENCHMARK_PROFILE"))
            .unwrap_or_else(|| "release".to_owned());
        let optimization_level = nonempty(option_env!("BOUNDLESS_BENCHMARK_OPT_LEVEL"))
            .or_else(|| profile_value(subject_root, &cargo_profile, "opt-level"));
        let debug_info = nonempty(option_env!("BOUNDLESS_BENCHMARK_DEBUG"))
            .or_else(|| profile_value(subject_root, &cargo_profile, "debug"));
        let lto = profile_value(subject_root, &cargo_profile, "lto");
        let codegen_units = profile_value(subject_root, &cargo_profile, "codegen-units")
            .and_then(|value| value.parse::<u64>().ok());
        let panic_strategy = profile_value(subject_root, &cargo_profile, "panic");
        let features = nonempty(option_env!("BOUNDLESS_BENCHMARK_FEATURES"))
            .map(|text| {
                text.split(',')
                    .filter(|feature| !feature.is_empty())
                    .map(str::to_owned)
                    .collect()
            })
            .unwrap_or_default();
        Self {
            toolkit_version: env!("CARGO_PKG_VERSION").to_owned(),
            methodology_version: MEASUREMENT_METHODOLOGY_VERSION,
            rustc_version,
            rustc_host,
            cargo_version,
            target_triple,
            target_architecture: Some(std::env::consts::ARCH.to_owned()),
            cargo_profile,
            optimization_level,
            debug_info,
            debug_assertions: Some(cfg!(debug_assertions)),
            lto,
            codegen_units,
            panic_strategy,
            features,
            rustflags: std::env::var("RUSTFLAGS")
                .ok()
                .and_then(|value| nonempty(Some(value.as_str())))
                .or_else(|| nonempty(option_env!("BOUNDLESS_BENCHMARK_RUSTFLAGS"))),
            target_features: nonempty(option_env!("BOUNDLESS_BENCHMARK_TARGET_FEATURES")),
            cargo_config_fingerprint: cargo_config_fingerprint(repository_root),
            lockfile_fingerprint: lockfile_fingerprint(subject_root),
            build_command: Vec::new(),
        }
    }

    /// Attach the concrete command used to compile a subject revision.
    pub fn with_build_command(mut self, command: Vec<String>) -> Self {
        self.build_command = command;
        self
    }

    /// Build the prospective metadata for a release benchmark harness without
    /// running a compilation. This is used for current-environment comparison
    /// and automatic baseline selection.
    pub fn expected_benchmark_build(repository_root: &Path, subject_root: &Path) -> Self {
        let mut build = Self::collect_current(repository_root, subject_root);
        build.cargo_profile = "release".to_owned();
        build.features = Vec::new();
        build.optimization_level =
            profile_value(subject_root, "release", "opt-level").or_else(|| Some("3".to_owned()));
        build.debug_info =
            profile_value(subject_root, "release", "debug").or_else(|| Some("0".to_owned()));
        build.debug_assertions = Some(false);
        build.lto = profile_value(subject_root, "release", "lto");
        build.codegen_units = profile_value(subject_root, "release", "codegen-units")
            .and_then(|value| value.parse::<u64>().ok());
        build.panic_strategy = profile_value(subject_root, "release", "panic");
        build.build_command = vec![
            "cargo".to_owned(),
            "build".to_owned(),
            "--release".to_owned(),
            "--offline".to_owned(),
            "--message-format=json-render-diagnostics".to_owned(),
        ];
        build
    }

    /// Record the target lockfile observed in a detached worktree.
    pub fn with_lockfile(mut self, lockfile_path: &Path) -> Self {
        self.lockfile_fingerprint = file_fingerprint(lockfile_path);
        self
    }

    /// Apply profile facts reported by Cargo's compiler-artifact JSON.
    pub fn apply_cargo_artifact_profile(&mut self, profile: &CargoArtifactProfile) {
        if let Some(value) = &profile.opt_level {
            self.optimization_level = Some(value.clone());
        }
        if let Some(value) = &profile.debuginfo {
            self.debug_info = Some(value.to_string());
        }
        if let Some(value) = profile.debug_assertions {
            self.debug_assertions = Some(value);
        }
        if let Some(value) = &profile.lto {
            self.lto = Some(value.clone());
        }
        if let Some(value) = profile.codegen_units {
            self.codegen_units = Some(value);
        }
        if let Some(value) = &profile.panic {
            self.panic_strategy = Some(value.clone());
        }
    }
}

/// Cargo's observed effective profile object from a compiler-artifact message.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct CargoArtifactProfile {
    /// Optimization level reported by Cargo.
    pub opt_level: Option<String>,
    /// Numeric debug information level, when reported as a number.
    pub debuginfo: Option<u32>,
    /// Whether Cargo reports debug assertions enabled.
    pub debug_assertions: Option<bool>,
    /// Link time optimization setting, when present in the artifact.
    pub lto: Option<String>,
    /// Number of code generation units, when reported.
    pub codegen_units: Option<u64>,
    /// Panic strategy, when reported by Cargo.
    pub panic: Option<String>,
}

/// Parse the effective profile object from one Cargo JSON message.
pub fn parse_artifact_profile(message: &serde_json::Value) -> Option<CargoArtifactProfile> {
    let profile = message.get("profile")?;
    let lto = match profile.get("lto") {
        Some(serde_json::Value::Bool(value)) => Some(value.to_string()),
        Some(serde_json::Value::String(value)) => Some(value.clone()),
        _ => None,
    };
    Some(CargoArtifactProfile {
        opt_level: profile
            .get("opt_level")
            .and_then(serde_json::Value::as_str)
            .map(str::to_owned),
        debuginfo: profile
            .get("debuginfo")
            .and_then(serde_json::Value::as_u64)
            .and_then(|value| u32::try_from(value).ok()),
        debug_assertions: profile
            .get("debug_assertions")
            .and_then(serde_json::Value::as_bool),
        lto,
        codegen_units: profile
            .get("codegenunits")
            .or_else(|| profile.get("codegen_units"))
            .and_then(serde_json::Value::as_u64),
        panic: profile
            .get("panic")
            .and_then(serde_json::Value::as_str)
            .map(str::to_owned),
    })
}

/// Result of checking whether the current source snapshot is clean.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SourceStatus {
    /// Whether any non-generated source changes were found.
    pub dirty: bool,
    /// Paths of changes that invalidate a clean source snapshot.
    pub dirty_paths: Vec<String>,
}

/// Inspect Git status while excluding only generated benchmark report files.
pub fn source_status(repository: &GitRepository) -> Result<SourceStatus, GitError> {
    let porcelain = repository.status_porcelain()?;
    let mut dirty_paths = Vec::new();
    for line in porcelain.lines() {
        if line.trim().is_empty() {
            continue;
        }
        let path = porcelain_path(line);
        if is_generated_artifact(&path) {
            continue;
        }
        dirty_paths.push(path);
    }
    Ok(SourceStatus {
        dirty: !dirty_paths.is_empty(),
        dirty_paths,
    })
}

fn porcelain_path(line: &str) -> String {
    let remainder = line.get(3..).unwrap_or(line).trim();
    remainder
        .split(" -> ")
        .last()
        .unwrap_or(remainder)
        .trim_matches('"')
        .replace('\\', "/")
}

/// Generated report artifacts do not invalidate the next benchmark run.
pub fn is_generated_artifact(path: &str) -> bool {
    let normalized = path.replace('\\', "/");
    let parts: Vec<&str> = normalized.split('/').collect();
    let Some(logs_index) = parts.iter().position(|part| *part == "logs") else {
        return false;
    };
    let in_performance_layout = logs_index >= 3
        && parts[logs_index - 3] == "benches"
        && parts[logs_index - 2] == "performance";
    let Some(file) = parts.last() else {
        return false;
    };
    in_performance_layout && (file.ends_with(".md") || file.ends_with(".json"))
}

/// FNV-1a hash used for stable, non-cryptographic fingerprints.
pub fn fnv1a(bytes: &[u8]) -> u64 {
    let mut hash = 0xcbf2_9ce4_8422_2325u64;
    for byte in bytes {
        hash ^= u64::from(*byte);
        hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
    hash
}

fn runtime_version(
    program: &str,
    arguments: &[&str],
    env_overrides: &[(String, String)],
) -> Option<String> {
    let mut command = Command::new(program);
    command.args(arguments);
    for (name, value) in env_overrides {
        command.env(name, value);
    }
    let output = command.output().ok()?;
    if !output.status.success() {
        return None;
    }
    nonempty(Some(String::from_utf8_lossy(&output.stdout).trim()))
}

fn profile_value(root: &Path, profile: &str, key: &str) -> Option<String> {
    let candidates = [
        root.join("Cargo.toml"),
        root.join("crates/boundless-benchmark/Cargo.toml"),
    ];
    let mut found = None;
    for manifest in candidates {
        let Ok(text) = fs::read_to_string(manifest) else {
            continue;
        };
        let Ok(table) = toml::from_str::<toml::Table>(&text) else {
            continue;
        };
        if let Some(value) = table
            .get("profile")
            .and_then(|profiles| profiles.get(profile))
            .and_then(|settings| settings.get(key))
        {
            found = Some(match value {
                toml::Value::String(value) => value.clone(),
                toml::Value::Integer(value) => value.to_string(),
                toml::Value::Boolean(value) => value.to_string(),
                other => other.to_string(),
            });
        }
    }
    found
}

fn cargo_config_fingerprint(root: &Path) -> Option<String> {
    for relative in [".cargo/config.toml", ".cargo/config"] {
        if let Some(fingerprint) = file_fingerprint(&root.join(relative)) {
            return Some(fingerprint);
        }
    }
    None
}

fn lockfile_fingerprint(root: &Path) -> Option<String> {
    for candidate in [root.join("Cargo.lock"), root.join("../../Cargo.lock")] {
        if let Some(fingerprint) = file_fingerprint(&candidate) {
            return Some(fingerprint);
        }
    }
    None
}

fn file_fingerprint(path: &Path) -> Option<String> {
    let bytes = fs::read(path).ok()?;
    Some(format!("{:016x}", fnv1a(&bytes)))
}

fn nonempty(value: Option<&str>) -> Option<String> {
    value
        .map(str::trim)
        .filter(|value| !value.is_empty())
        .map(str::to_owned)
}

/// Convert a map of environment labels to stable strings for report metadata.
pub fn stable_map(map: &BTreeMap<String, String>) -> Vec<(String, String)> {
    map.iter()
        .map(|(key, value)| (key.clone(), value.clone()))
        .collect()
}

/// Reject implementation fingerprints that are empty or longer than 128 bytes.
/// This checks their shape only, not the content they identify.
pub fn ensure_fingerprint(fingerprint: &str) -> Result<(), String> {
    if fingerprint.is_empty() || fingerprint.len() > 128 {
        Err("benchmark implementation fingerprint is missing or invalid".to_owned())
    } else {
        Ok(())
    }
}

/// Render a path with forward slashes, replacing non-UTF-8 bytes if needed.
/// This does not resolve symbolic links or normalize path components.
pub fn display_path(path: &Path) -> String {
    path.to_string_lossy().replace('\\', "/")
}

/// Return the final path component without its extension, if one exists.
/// Non-UTF-8 names are converted lossily.
pub fn file_stem(path: &Path) -> Option<String> {
    path.file_stem()
        .map(|stem| stem.to_string_lossy().into_owned())
}

/// Resolve an existing path to its absolute canonical form for replay metadata.
/// Return None if the filesystem cannot resolve it.
pub fn optional_canonical(path: &Path) -> Option<PathBuf> {
    fs::canonicalize(path).ok()
}
