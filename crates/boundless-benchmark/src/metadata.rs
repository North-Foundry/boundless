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
    /// Path of the benchmark definition relative to the repository root.
    #[serde(default)]
    pub definition_path: Option<String>,
    /// Toolkit-independent fingerprint of the definition and workload source.
    #[serde(default)]
    pub workload_fingerprint: String,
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
    /// Where the effective Rust flags came from (environment, Cargo config or default).
    #[serde(default)]
    pub rustflags_source: Option<String>,
    /// Effective target CPU selection from Rust flags, if specified.
    #[serde(default)]
    pub target_cpu: Option<String>,
    /// Rustup toolchain used for the build, when observable.
    #[serde(default)]
    pub rustup_toolchain: Option<String>,
    /// Target CPU features, if recorded.
    pub target_features: Option<String>,
    /// Fingerprint of the repository Cargo configuration, if present.
    pub cargo_config_fingerprint: Option<String>,
    /// Fingerprint of the subject Cargo lockfile, if found.
    pub lockfile_fingerprint: Option<String>,
    /// Fingerprint of the resolved dependency graph, when recorded.
    #[serde(default)]
    pub dependency_fingerprint: Option<String>,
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
        let (rustflags, rustflags_source) =
            effective_rustflags(repository_root, target_triple.as_deref(), env_overrides);
        let target_cpu = rustflags
            .as_deref()
            .and_then(|flags| extract_flag_value(flags, "target-cpu"));
        let rustup_toolchain = env_overrides
            .iter()
            .find_map(|(name, value)| (name == "RUSTUP_TOOLCHAIN").then(|| value.clone()))
            .or_else(|| nonempty(std::env::var("RUSTUP_TOOLCHAIN").ok().as_deref()));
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
            rustflags,
            rustflags_source,
            target_cpu,
            rustup_toolchain,
            target_features: nonempty(option_env!("BOUNDLESS_BENCHMARK_TARGET_FEATURES")),
            cargo_config_fingerprint: cargo_config_fingerprint(repository_root),
            lockfile_fingerprint: lockfile_fingerprint(subject_root),
            dependency_fingerprint: None,
            build_command: Vec::new(),
        }
    }

    /// Attach effective target facts observed from the compiler for a harness build.
    pub fn apply_rustc_target_cfg(&mut self, cfg: &str) {
        let features: Vec<String> = cfg
            .lines()
            .filter_map(|line| {
                line.trim()
                    .strip_prefix("target_feature=\"")
                    .and_then(|value| value.strip_suffix('"'))
                    .map(str::to_owned)
            })
            .collect();
        if !features.is_empty() {
            self.target_features = Some(features.join(","));
        }
    }

    /// Record the resolved dependency graph fingerprint computed from the
    /// harness lockfile and manifest.
    pub fn with_dependency_fingerprint(mut self, fingerprint: Option<String>) -> Self {
        self.dependency_fingerprint = fingerprint;
        self
    }

    /// Fill release-profile fields from environment overrides, Cargo
    /// configuration, `Cargo.toml` and Cargo's documented release defaults.
    /// Values reported by compiler-artifact JSON should be applied afterwards.
    pub fn apply_release_profile_defaults(
        &mut self,
        config_root: &Path,
        subject_root: &Path,
        env_overrides: &[(String, String)],
    ) {
        let value = |key: &str, env_name: &str| {
            effective_profile_value(
                config_root,
                subject_root,
                "release",
                key,
                env_name,
                env_overrides,
            )
        };
        self.optimization_level =
            value("opt-level", "CARGO_PROFILE_RELEASE_OPT_LEVEL").or_else(|| Some("3".to_owned()));
        self.debug_info =
            value("debug", "CARGO_PROFILE_RELEASE_DEBUG").or_else(|| Some("0".to_owned()));
        self.debug_assertions = value("debug-assertions", "CARGO_PROFILE_RELEASE_DEBUG_ASSERTIONS")
            .map(|value| matches!(value.as_str(), "true" | "1"))
            .or(Some(false));
        self.lto = value("lto", "CARGO_PROFILE_RELEASE_LTO").or_else(|| Some("false".to_owned()));
        self.codegen_units = value("codegen-units", "CARGO_PROFILE_RELEASE_CODEGEN_UNITS")
            .and_then(|value| value.parse::<u64>().ok())
            .or(Some(16));
        self.panic_strategy =
            value("panic", "CARGO_PROFILE_RELEASE_PANIC").or_else(|| Some("unwind".to_owned()));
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
        build.apply_release_profile_defaults(repository_root, subject_root, &[]);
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

/// Hash the toolkit sources currently visible in this checkout using the same
/// algorithm as the build script. This lets replay verify that a toolkit from
/// a dirty working tree exactly matches its recorded fingerprint.
pub fn toolkit_source_fingerprint() -> String {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let mut hash = 0xcbf2_9ce4_8422_2325_u64;
    for relative in ["Cargo.toml", "build.rs"] {
        hash_file(&root.join(relative), &mut hash);
    }
    hash_source_directory(&root.join("src"), &mut hash);
    format!("{hash:016x}")
}

fn hash_source_directory(directory: &Path, hash: &mut u64) {
    let Ok(entries) = fs::read_dir(directory) else {
        return;
    };
    let mut entries: Vec<_> = entries.filter_map(Result::ok).collect();
    entries.sort_by_key(|entry| entry.file_name());
    for entry in entries {
        let path = entry.path();
        if path.is_dir() {
            hash_source_directory(&path, hash);
        } else if path.extension().and_then(|value| value.to_str()) == Some("rs") {
            hash_file(&path, hash);
        }
    }
}

fn hash_file(path: &Path, hash: &mut u64) {
    let Ok(bytes) = fs::read(path) else {
        return;
    };
    for byte in bytes {
        *hash ^= u64::from(byte);
        *hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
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
    for manifest in [
        root.join("Cargo.toml"),
        root.join("crates/boundless-benchmark/Cargo.toml"),
    ] {
        if let Some(value) = manifest_profile_value(&manifest, profile, key) {
            return Some(value);
        }
    }
    None
}

fn effective_profile_value(
    config_root: &Path,
    subject_root: &Path,
    profile: &str,
    key: &str,
    env_name: &str,
    env_overrides: &[(String, String)],
) -> Option<String> {
    for (name, value) in env_overrides {
        if name == env_name {
            return nonempty(Some(value.as_str()));
        }
    }
    if let Ok(value) = std::env::var(env_name)
        && let Some(value) = nonempty(Some(value.as_str()))
    {
        return Some(value);
    }
    for root in [config_root, subject_root] {
        for relative in [".cargo/config.toml", ".cargo/config"] {
            let path = root.join(relative);
            if let Ok(text) = fs::read_to_string(path)
                && let Ok(table) = toml::from_str::<toml::Table>(&text)
                && let Some(value) = table
                    .get("profile")
                    .and_then(|profiles| profiles.get(profile))
                    .and_then(|settings| settings.get(key))
            {
                return Some(toml_value_string(value));
            }
        }
    }
    profile_value(subject_root, profile, key).or_else(|| profile_value(config_root, profile, key))
}

fn manifest_profile_value(manifest: &Path, profile: &str, key: &str) -> Option<String> {
    let text = fs::read_to_string(manifest).ok()?;
    let table = toml::from_str::<toml::Table>(&text).ok()?;
    let value = table
        .get("profile")
        .and_then(|profiles| profiles.get(profile))
        .and_then(|settings| settings.get(key))?;
    Some(toml_value_string(value))
}

fn toml_value_string(value: &toml::Value) -> String {
    match value {
        toml::Value::String(value) => value.clone(),
        toml::Value::Integer(value) => value.to_string(),
        toml::Value::Boolean(value) => value.to_string(),
        other => other.to_string(),
    }
}

fn cargo_config_fingerprint(root: &Path) -> Option<String> {
    for relative in [".cargo/config.toml", ".cargo/config"] {
        if let Some(fingerprint) = file_fingerprint(&root.join(relative)) {
            return Some(fingerprint);
        }
    }
    None
}

fn effective_rustflags(
    root: &Path,
    target_triple: Option<&str>,
    env_overrides: &[(String, String)],
) -> (Option<String>, Option<String>) {
    for (name, value) in env_overrides {
        if name == "RUSTFLAGS" || name == "CARGO_ENCODED_RUSTFLAGS" {
            let flags = normalize_rustflags(value);
            return (
                nonempty(Some(flags.as_str())),
                Some(format!("environment override {name}")),
            );
        }
    }
    for name in ["CARGO_ENCODED_RUSTFLAGS", "RUSTFLAGS"] {
        if let Ok(value) = std::env::var(name) {
            let flags = normalize_rustflags(&value);
            if let Some(flags) = nonempty(Some(flags.as_str())) {
                return (Some(flags), Some(format!("environment {name}")));
            }
        }
    }
    if let Some(flags) = config_rustflags(root, target_triple) {
        return (Some(flags), Some("Cargo configuration".to_owned()));
    }
    (None, Some("default (no RUSTFLAGS)".to_owned()))
}

fn normalize_rustflags(value: &str) -> String {
    value
        .split('\u{1f}')
        .map(str::trim)
        .filter(|part| !part.is_empty())
        .collect::<Vec<_>>()
        .join(" ")
}

fn extract_flag_value(flags: &str, name: &str) -> Option<String> {
    let tokens: Vec<&str> = flags.split_whitespace().collect();
    for (index, token) in tokens.iter().enumerate() {
        let prefixes = [
            format!("-C{name}="),
            format!("--{name}="),
            format!("-C{name}"),
        ];
        for prefix in prefixes {
            if let Some(value) = token.strip_prefix(&prefix) {
                if value.is_empty() {
                    return tokens.get(index + 1).map(|value| (*value).to_owned());
                }
                return Some(value.to_owned());
            }
        }
    }
    None
}

fn config_rustflags(root: &Path, target_triple: Option<&str>) -> Option<String> {
    let path = [".cargo/config.toml", ".cargo/config"]
        .into_iter()
        .map(|relative| root.join(relative))
        .find(|path| path.is_file())?;
    let text = fs::read_to_string(path).ok()?;
    let table: toml::Table = toml::from_str(&text).ok()?;
    let from_target = target_triple.and_then(|triple| {
        table
            .get("target")
            .and_then(|targets| targets.get(triple))
            .and_then(|target| target.get("rustflags"))
    });
    let from_build = table.get("build").and_then(|build| build.get("rustflags"));
    let array = from_target.or(from_build)?.as_array()?;
    let flags: Vec<String> = array
        .iter()
        .filter_map(toml::Value::as_str)
        .map(str::to_owned)
        .collect();
    (!flags.is_empty()).then(|| flags.join(" "))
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
