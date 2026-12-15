//! Replay preparation for saved `.blb` benchmark reports.
//!
//! Replay resolves the original target commits, restores recorded measurement
//! settings and available toolchain/flag configuration, and reports any
//! difference explicitly. A different toolchain or implementation fingerprint
//! is never silently substituted.

use std::path::{Path, PathBuf};
use std::process::Command;

use thiserror::Error;

use crate::blb::{self, BlbDefinition};
use crate::config::{BenchmarkConfig, Profile};
use crate::environment::{CompatibilityReason, Environment};
use crate::external::MEASUREMENT_METHODOLOGY_VERSION;
use crate::external_runner::{self, BlbRunOptions, BlbRunOutcome, BlbSelection};
use crate::git::GitRepository;
use crate::metadata::{BuildMetadata, display_path, source_status};
use crate::report::{BenchmarkReport, ReplayReproducibility, ReplayStatus};

/// User choices for replaying one saved benchmark report.
#[derive(Clone, Debug)]
pub struct ReplayOptions {
    /// Path to a saved JSON report or its companion Markdown file.
    pub report_path: PathBuf,
    /// Directory used to locate the current Git repository.
    pub current_dir: PathBuf,
    /// Permit the current toolchain when the recorded one is unavailable.
    pub allow_current_toolchain: bool,
    /// Permit replay with a different implementation fingerprint.
    pub allow_changed_implementation: bool,
    /// Whether to persist the new report pair.
    pub save_logs: bool,
    /// Optional process timeout override in milliseconds.
    pub timeout_ms_override: Option<u64>,
    /// Command arguments recorded for the replay invocation.
    pub original_command: Vec<String>,
}

/// Validated replay plan, including explicit reproducibility status.
pub struct ReplayPlan {
    /// Validated report being replayed.
    pub original: BenchmarkReport,
    /// Current benchmark definition selected by identity.
    pub definition: BlbDefinition,
    /// Settings prepared for the benchmark runner.
    pub run_options: BlbRunOptions,
    /// Assessment of restored settings and differences.
    pub reproducibility: ReplayReproducibility,
    /// Whether the plan can run under the selected permissions.
    pub executable: bool,
}

/// Replay plan and the new report when execution was possible.
pub struct ReplayOutcome {
    /// Prepared replay plan and reproducibility assessment.
    pub plan: ReplayPlan,
    /// New run result, absent when the plan cannot execute.
    pub outcome: Option<BlbRunOutcome>,
}

/// Load the report's structured JSON and build an executable replay plan.
pub fn prepare_replay(options: &ReplayOptions) -> Result<ReplayPlan, ReplayError> {
    let (report_path, report) = load_report(&options.report_path)?;
    let repository = GitRepository::discover(&options.current_dir)?;
    let repository_root = repository.root().to_path_buf();
    let definitions = blb::discover(&[], &repository_root)?;
    let definition = definitions
        .iter()
        .find(|definition| definition.benchmark_id == report.benchmark.benchmark_id)
        .cloned()
        .ok_or_else(|| ReplayError::DefinitionMissing(report.benchmark.benchmark_id.clone()))?;

    let current_fingerprint = definition.implementation_fingerprint().ok();
    let mut hard_reasons = Vec::new();
    let mut soft_reasons = Vec::new();

    if report.methodology.methodology_version != MEASUREMENT_METHODOLOGY_VERSION
        || report.replay.methodology_version != MEASUREMENT_METHODOLOGY_VERSION
    {
        hard_reasons.push(format!(
            "recorded methodology version {} cannot be restored by current toolkit methodology {}",
            report.methodology.methodology_version, MEASUREMENT_METHODOLOGY_VERSION
        ));
    }
    if report.benchmark.implementation_version != 1
        || definition.benchmark_version != report.replay.benchmark.benchmark_version
    {
        hard_reasons.push(format!(
            "recorded benchmark implementation/version is not the current definition ({} version {}; recorded version {})",
            definition.benchmark_id,
            definition.benchmark_version,
            report.replay.benchmark.benchmark_version
        ));
    }
    if current_fingerprint.as_deref() != Some(report.replay.implementation_fingerprint.as_str()) {
        let message = format!(
            "current benchmark implementation fingerprint {} differs from recorded {}",
            current_fingerprint.as_deref().unwrap_or("unavailable"),
            report.replay.implementation_fingerprint
        );
        if options.allow_changed_implementation {
            soft_reasons.push(format!(
                "{message}; explicitly using current implementation"
            ));
        } else {
            hard_reasons.push(format!(
                "{message}; pass --allow-changed-implementation to run the current implementation"
            ));
        }
    }
    if report.replay.implementation_dirty || report.source.implementation_dirty {
        soft_reasons.push(
            "original implementation snapshot was dirty and cannot be reconstructed from Git"
                .to_owned(),
        );
    }
    if !report.validity.valid {
        soft_reasons.push(format!(
            "original report was marked invalid: {}",
            report.validity.reasons.join("; ")
        ));
    }

    let mut target_references = Vec::new();
    for checkpoint in &report.replay.checkpoints {
        let reference = checkpoint
            .resolved_commit
            .clone()
            .unwrap_or_else(|| checkpoint.git_reference.clone());
        match repository.resolve_commit(&reference) {
            Ok(commit) => target_references.push((checkpoint.name.clone(), commit)),
            Err(error) => hard_reasons.push(format!(
                "recorded checkpoint {} ({}) is unavailable: {error}",
                checkpoint.name, checkpoint.git_reference
            )),
        }
    }
    if target_references.is_empty() {
        hard_reasons.push("report contains no replayable checkpoints".to_owned());
    }

    let current_build = BuildMetadata::collect_current(&repository_root, &repository_root);
    let expected_build =
        BuildMetadata::expected_benchmark_build(&repository_root, &repository_root);
    let current_status = source_status(&repository)?;
    if current_status.dirty {
        soft_reasons.push(format!(
            "current working tree is dirty ({}); replay result will be marked invalid",
            current_status.dirty_paths.join(", ")
        ));
    }

    let mut env_overrides = Vec::new();
    if report.replay.rustflags != expected_build.rustflags {
        if let Some(rustflags) = &report.replay.rustflags {
            env_overrides.push(("RUSTFLAGS".to_owned(), rustflags.clone()));
            soft_reasons.push("restored recorded RUSTFLAGS via environment override".to_owned());
        } else {
            env_overrides.push(("RUSTFLAGS".to_owned(), String::new()));
            soft_reasons
                .push("cleared current RUSTFLAGS to match the recorded configuration".to_owned());
        }
    }
    let rustc_matches = report.replay.rustc_version.is_none()
        || (current_build.rustc_version == report.replay.rustc_version
            && current_build.rustc_host == report.replay.rustc_host);
    let mut restored_toolchain = None;
    if !rustc_matches {
        restored_toolchain = find_rustup_toolchain(
            report.replay.rustc_version.as_deref(),
            report.replay.rustc_host.as_deref(),
        );
        if let Some(toolchain) = &restored_toolchain {
            env_overrides.push(("RUSTUP_TOOLCHAIN".to_owned(), toolchain.clone()));
            soft_reasons.push(format!(
                "restored recorded Rust toolchain with rustup toolchain {toolchain}"
            ));
        } else if options.allow_current_toolchain {
            soft_reasons.push(format!(
                "recorded Rust toolchain {} ({}) is unavailable; explicitly using current {} ({})",
                report
                    .replay
                    .rustc_version
                    .as_deref()
                    .unwrap_or("unavailable"),
                report.replay.rustc_host.as_deref().unwrap_or("unavailable"),
                current_build
                    .rustc_version
                    .as_deref()
                    .unwrap_or("unavailable"),
                current_build.rustc_host.as_deref().unwrap_or("unavailable")
            ));
        } else {
            hard_reasons.push(format!(
                "recorded Rust toolchain {} ({}) is unavailable; pass --allow-current-toolchain to use the current toolchain explicitly",
                report.replay.rustc_version.as_deref().unwrap_or("unavailable"),
                report.replay.rustc_host.as_deref().unwrap_or("unavailable")
            ));
        }
    }
    let current_cargo = restored_toolchain
        .as_deref()
        .and_then(toolchain_cargo_version)
        .or_else(|| current_build.cargo_version.clone());
    if report.replay.cargo_version.is_some() && current_cargo != report.replay.cargo_version {
        let message = format!(
            "recorded Cargo version {} differs from available {}",
            report
                .replay
                .cargo_version
                .as_deref()
                .unwrap_or("unavailable"),
            current_cargo.as_deref().unwrap_or("unavailable")
        );
        if options.allow_current_toolchain {
            soft_reasons.push(format!("{message}; explicitly using current Cargo"));
        } else {
            hard_reasons.push(format!(
                "{message}; pass --allow-current-toolchain to accept the current toolchain"
            ));
        }
    }
    if report.replay.cargo_profile != "release" {
        hard_reasons.push(format!(
            "recorded Cargo profile {} cannot be restored by the release-only runner",
            report.replay.cargo_profile
        ));
    }
    if report.replay.target_triple.is_some()
        && report.replay.target_triple != current_build.target_triple
    {
        hard_reasons.push(format!(
            "recorded target triple {} cannot be restored; current target is {}",
            report
                .replay
                .target_triple
                .as_deref()
                .unwrap_or("unavailable"),
            current_build
                .target_triple
                .as_deref()
                .unwrap_or("unavailable")
        ));
    }
    if !report.replay.features.is_empty() {
        hard_reasons.push(format!(
            "recorded feature set [{}] cannot be restored by the benchmark harness",
            report.replay.features.join(", ")
        ));
    }
    restore_profile_field(
        "CARGO_PROFILE_RELEASE_OPT_LEVEL",
        "optimization level",
        report.replay.optimization_level.as_deref(),
        expected_build.optimization_level.as_deref(),
        &mut env_overrides,
        &mut soft_reasons,
        &mut hard_reasons,
    );
    restore_profile_field(
        "CARGO_PROFILE_RELEASE_DEBUG",
        "debug info",
        report.replay.debug_info.as_deref(),
        expected_build.debug_info.as_deref(),
        &mut env_overrides,
        &mut soft_reasons,
        &mut hard_reasons,
    );
    restore_profile_field(
        "CARGO_PROFILE_RELEASE_LTO",
        "LTO setting",
        report.replay.lto.as_deref(),
        expected_build.lto.as_deref(),
        &mut env_overrides,
        &mut soft_reasons,
        &mut hard_reasons,
    );
    restore_profile_field(
        "CARGO_PROFILE_RELEASE_CODEGEN_UNITS",
        "codegen units",
        report
            .replay
            .codegen_units
            .map(|value| value.to_string())
            .as_deref(),
        expected_build
            .codegen_units
            .map(|value| value.to_string())
            .as_deref(),
        &mut env_overrides,
        &mut soft_reasons,
        &mut hard_reasons,
    );
    restore_profile_field(
        "CARGO_PROFILE_RELEASE_PANIC",
        "panic strategy",
        report
            .replay
            .panic_strategy
            .as_deref()
            .map(str::to_ascii_lowercase)
            .as_deref(),
        expected_build
            .panic_strategy
            .as_deref()
            .map(str::to_ascii_lowercase)
            .as_deref(),
        &mut env_overrides,
        &mut soft_reasons,
        &mut hard_reasons,
    );
    restore_profile_field(
        "CARGO_PROFILE_RELEASE_DEBUG_ASSERTIONS",
        "debug assertions",
        report
            .replay
            .debug_assertions
            .map(|value| value.to_string())
            .as_deref(),
        expected_build
            .debug_assertions
            .map(|value| value.to_string())
            .as_deref(),
        &mut env_overrides,
        &mut soft_reasons,
        &mut hard_reasons,
    );
    let mut target_features_differ = false;
    if report.replay.target_features.is_some()
        && report.replay.target_features != expected_build.target_features
    {
        target_features_differ = true;
    }
    if report.replay.cargo_config_fingerprint.is_some()
        && report.replay.cargo_config_fingerprint != expected_build.cargo_config_fingerprint
    {
        hard_reasons.push(
            "recorded Cargo configuration fingerprint differs from the current repository configuration"
                .to_owned(),
        );
    } else if report.replay.cargo_config_fingerprint.is_none()
        && expected_build.cargo_config_fingerprint.is_some()
    {
        soft_reasons.push(
            "current repository contains a Cargo configuration not present in the recorded metadata"
                .to_owned(),
        );
    }
    if definition.parameters != report.replay.parameters {
        soft_reasons.push(
            "current definition parameters differ; replay uses the recorded parameters".to_owned(),
        );
    }

    let mut current_environment = Environment::collect(&report.execution.environment_id)?;
    // Build-related fields are restored or checked explicitly above. Compare
    // the remaining runtime/hardware environment against the recorded one.
    current_environment.build_profile = report.execution.environment.build_profile.clone();
    current_environment.optimization = report.execution.environment.optimization.clone();
    current_environment.rustc_version = report.execution.environment.rustc_version.clone();
    current_environment.rustc_host = report.execution.environment.rustc_host.clone();
    current_environment.rustc_target = report.execution.environment.rustc_target.clone();
    current_environment.target_features = report.execution.environment.target_features.clone();
    current_environment.cargo_features = report.execution.environment.cargo_features.clone();
    current_environment.compiler_flags = report.execution.environment.compiler_flags.clone();
    let mut environment_mismatches = Vec::new();
    if target_features_differ {
        environment_mismatches.push("different_target_features".to_owned());
        soft_reasons.push("execution environment differs from the recorded environment".to_owned());
    }
    let compatibility = current_environment.compatibility_with(&report.execution.environment);
    for reason in compatibility.reasons() {
        environment_mismatches.push(reason_label(reason));
    }
    if !environment_mismatches.is_empty() {
        soft_reasons.push("execution environment differs from the recorded environment".to_owned());
    }

    let profile = Profile::parse(&report.execution.profile).unwrap_or(Profile::Standard);
    let mut config = BenchmarkConfig::for_profile(profile);
    config.warmup_operations = report.replay.settings.warmup_operations;
    config.iterations = report.replay.settings.iterations;
    config.repetitions = report.replay.settings.repetitions;
    config.batch_size = report.replay.settings.batch_size;
    config.seed = report.replay.settings.seed;
    config.logical_tick_ns = report.replay.settings.logical_tick_ns;
    config.execution_budget_ns = report.replay.settings.execution_budget_ns;
    config.max_workload_duration_ns = report.replay.settings.max_workload_duration_ns;
    config.environment_id = report.replay.environment_id.clone();
    for key in [
        "warmup_operations",
        "iterations",
        "repetitions",
        "batch_size",
        "seed",
        "logical_tick_ns",
        "execution_budget_ns",
        "max_workload_duration_ns",
    ] {
        config.explicit.insert(key.to_owned());
    }
    config
        .validate()
        .map_err(|error| ReplayError::Configuration(error.to_string()))?;

    let reproducibility = ReplayReproducibility {
        status: ReplayStatus::Restored,
        original_report: display_path(&report_path),
        original_implementation_fingerprint: report.replay.implementation_fingerprint.clone(),
        current_implementation_fingerprint: current_fingerprint.clone(),
        reasons: Vec::new(),
        environment_mismatches: environment_mismatches.clone(),
    };
    let only_environment_differences = !environment_mismatches.is_empty()
        && soft_reasons
            .iter()
            .all(|reason| reason == "execution environment differs from the recorded environment");
    let status = if !hard_reasons.is_empty() {
        ReplayStatus::NotReproducible
    } else if only_environment_differences {
        ReplayStatus::EnvironmentDiffers
    } else if !soft_reasons.is_empty() {
        ReplayStatus::PartiallyRestored
    } else {
        ReplayStatus::Restored
    };
    let mut reasons = hard_reasons;
    reasons.extend(soft_reasons);
    let reproducibility = ReplayReproducibility {
        status,
        reasons,
        ..reproducibility
    };
    let executable = status != ReplayStatus::NotReproducible;
    let timeout_ms = options
        .timeout_ms_override
        .unwrap_or(report.replay.timeout_ms.max(1));
    let run_options = BlbRunOptions {
        repository_root: repository_root.clone(),
        profile,
        config,
        selection: BlbSelection::NamedReferences(target_references),
        modes_override: Some(report.replay.modes.clone()),
        timeout_ms_override: Some(timeout_ms),
        save_logs: options.save_logs,
        original_command: options.original_command.clone(),
        env_overrides,
        replay: Some(reproducibility.clone()),
        parameters_override: Some(report.replay.parameters.clone()),
    };
    Ok(ReplayPlan {
        original: report,
        definition,
        run_options,
        reproducibility,
        executable,
    })
}

/// Execute a replay if its configuration is reproducible; otherwise return the
/// explicit refusal plan without running a substitute configuration.
pub fn execute_replay(options: &ReplayOptions) -> Result<ReplayOutcome, ReplayError> {
    let plan = prepare_replay(options)?;
    if !plan.executable {
        return Ok(ReplayOutcome {
            plan,
            outcome: None,
        });
    }
    let outcome = external_runner::run_benchmark(&plan.run_options, &plan.definition)?;
    Ok(ReplayOutcome {
        plan,
        outcome: Some(outcome),
    })
}

fn load_report(path: &Path) -> Result<(PathBuf, BenchmarkReport), ReplayError> {
    let json_path = match path.extension().and_then(|extension| extension.to_str()) {
        Some("md") => path.with_extension("json"),
        Some("json") => path.to_path_buf(),
        _ => {
            return Err(ReplayError::InvalidReportPath(
                "replay expects a saved .json report or its companion .md path".to_owned(),
            ));
        }
    };
    if !json_path.is_file() {
        return Err(ReplayError::ReportMissing(json_path));
    }
    let text = std::fs::read_to_string(&json_path)?;
    let report = BenchmarkReport::from_json_str(&text)
        .map_err(|error| ReplayError::InvalidReport(error.to_string()))?;
    Ok((json_path, report))
}

fn find_rustup_toolchain(
    recorded_release: Option<&str>,
    recorded_host: Option<&str>,
) -> Option<String> {
    let recorded_release = recorded_release?;
    let output = Command::new("rustup")
        .arg("toolchain")
        .arg("list")
        .output()
        .ok()?;
    if !output.status.success() {
        return None;
    }
    let text = String::from_utf8(output.stdout).ok()?;
    for line in text.lines() {
        let Some(toolchain) = line.split_whitespace().next() else {
            continue;
        };
        if toolchain == "no" {
            continue;
        }
        let output = Command::new("rustup")
            .args(["run", toolchain, "rustc", "-vV"])
            .output()
            .ok()?;
        if !output.status.success() {
            continue;
        }
        let identity = String::from_utf8(output.stdout).ok()?;
        let release = identity
            .lines()
            .find_map(|line| line.strip_prefix("release: "));
        let host = identity
            .lines()
            .find_map(|line| line.strip_prefix("host: "));
        if release == Some(recorded_release) && (recorded_host.is_none() || host == recorded_host) {
            return Some(toolchain.to_owned());
        }
    }
    None
}

fn toolchain_cargo_version(toolchain: &str) -> Option<String> {
    let output = Command::new("rustup")
        .args(["run", toolchain, "cargo", "-V"])
        .output()
        .ok()?;
    output
        .status
        .success()
        .then(|| String::from_utf8_lossy(&output.stdout).trim().to_owned())
        .filter(|value| !value.is_empty())
}

#[allow(clippy::too_many_arguments)]
fn restore_profile_field(
    env_var: &str,
    label: &str,
    recorded: Option<&str>,
    expected: Option<&str>,
    env_overrides: &mut Vec<(String, String)>,
    soft_reasons: &mut Vec<String>,
    hard_reasons: &mut Vec<String>,
) {
    if recorded == expected {
        return;
    }
    match recorded {
        Some(value) => {
            env_overrides.push((env_var.to_owned(), value.to_owned()));
            soft_reasons.push(format!(
                "restored recorded {label} ({value}) via {env_var}"
            ));
        }
        None => hard_reasons.push(format!(
            "recorded {label} is unavailable and the current build configuration would use {}; the original setting cannot be proven",
            expected.unwrap_or("an unknown value")
        )),
    }
}

fn reason_label(reason: &CompatibilityReason) -> String {
    serde_json::to_value(reason)
        .ok()
        .and_then(|value| value.as_str().map(str::to_owned))
        .unwrap_or_else(|| format!("{reason:?}"))
}

/// Replay loading, validation, or execution failure.
#[derive(Debug, Error)]
pub enum ReplayError {
    /// The path is neither a JSON report nor a companion Markdown path.
    #[error("invalid report path: {0}")]
    InvalidReportPath(String),
    /// The required JSON report does not exist.
    #[error("report not found: {0}")]
    ReportMissing(PathBuf),
    /// The report could not be parsed or validated.
    #[error("invalid report: {0}")]
    InvalidReport(String),
    /// The benchmark definition is absent from the current repository.
    #[error("benchmark definition {0} is not available in the current repository")]
    DefinitionMissing(String),
    /// Repository discovery or revision lookup failed.
    #[error("Git error: {0}")]
    Git(#[from] crate::git::GitError),
    /// Benchmark definition discovery failed.
    #[error("definition discovery error: {0}")]
    Discovery(#[from] blb::BlbDiscoveryError),
    /// Environment information could not be collected.
    #[error("environment error: {0}")]
    Environment(#[from] crate::environment::EnvironmentError),
    /// Recorded settings could not be reconstructed.
    #[error("configuration error: {0}")]
    Configuration(String),
    /// The benchmark runner failed to execute the replay.
    #[error("runner error: {0}")]
    Runner(#[from] external_runner::RunnerError),
    /// A filesystem operation failed while loading replay inputs.
    #[error("filesystem error: {0}")]
    Io(#[from] std::io::Error),
}
