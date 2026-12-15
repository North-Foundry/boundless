//! True historical replay for saved .blb benchmark reports.
//!
//! Replay restores the original subject revisions, the original benchmark
//! workload and the original measurement toolkit from commits recorded in the
//! report. Each snapshot is materialized in a detached temporary Git worktree;
//! the caller's checkout is never modified. A replay that cannot prove the
//! original sources or software configuration is refused with a structured
//! status and reasons instead of silently substituting current sources.

use std::fs;
use std::path::{Component, Path, PathBuf};
use std::process::Command;

use thiserror::Error;

use crate::blb::{self, BlbDefinition};
use crate::config::{BenchmarkConfig, Profile};
use crate::environment::{CompatibilityReason, Environment};
use crate::external::MEASUREMENT_METHODOLOGY_VERSION;
use crate::external_runner::{self, BenchmarkSource, BlbRunOptions, BlbRunOutcome, BlbSelection};
use crate::git::{GitError, GitRepository};
use crate::metadata::{BuildMetadata, display_path, fnv1a};
use crate::report::{
    BenchmarkReport, ComparisonKind, REPLAY_SCHEMA_MINIMUM, ReplayReproducibility, ReplayStatus,
    ToolkitMetadata,
};
use crate::worktree::TemporaryWorktree;

/// User choices for replaying one saved benchmark report.
#[derive(Clone, Debug)]
pub struct ReplayOptions {
    /// Path to a saved JSON report or its companion Markdown file.
    pub report_path: PathBuf,
    /// Directory used to locate the current Git repository.
    pub current_dir: PathBuf,
    /// Permit the current toolchain when the recorded one is unavailable.
    pub allow_current_toolchain: bool,
    /// Explicitly permit current sources when original sources cannot be restored.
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
    /// Benchmark definition selected for the replay.
    pub definition: BlbDefinition,
    /// Settings prepared for the benchmark runner.
    pub run_options: BlbRunOptions,
    /// Assessment of restored settings and differences.
    pub reproducibility: ReplayReproducibility,
    /// Whether the plan can run under the selected permissions.
    pub executable: bool,
    worktrees: Vec<TemporaryWorktree>,
}

impl ReplayPlan {
    fn cleanup_worktrees(&mut self) -> Result<(), String> {
        let mut errors = Vec::new();
        for worktree in self.worktrees.drain(..) {
            if let Err(error) = worktree.cleanup() {
                errors.push(error);
            }
        }
        if errors.is_empty() {
            Ok(())
        } else {
            Err(errors.join("; "))
        }
    }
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
    let current_repository = GitRepository::discover(&options.current_dir)?;
    let current_root = current_repository.root().to_path_buf();
    let current_definitions = discovery_or_empty(&current_root)?;
    let current_definition = current_definitions
        .iter()
        .find(|definition| definition.benchmark_id == report.benchmark.benchmark_id)
        .cloned()
        .ok_or_else(|| ReplayError::DefinitionMissing(report.benchmark.benchmark_id.clone()))?;
    let current_fingerprint = current_definition.implementation_fingerprint().ok();

    let mut hard_reasons = Vec::new();
    let mut soft_reasons = Vec::new();
    verify_report_provenance(&report, &mut hard_reasons);

    let mut implementation_commit = report
        .replay
        .implementation_commit
        .clone()
        .or_else(|| report.source.implementation_commit.clone());
    let toolkit_commit = report.replay.toolkit_commit.clone().or_else(|| {
        report
            .toolkit
            .as_ref()
            .and_then(|toolkit| toolkit.commit.clone())
    });
    let definition_path = report
        .replay
        .definition_path
        .clone()
        .or_else(|| report.source.definition_path.clone());

    let current_root_display = display_path(&current_root);
    let mut implementation_repo = match implementation_commit.as_deref() {
        Some(commit) => resolve_repository(
            &[
                Some(report.source.repository_root.as_str()),
                Some(current_root_display.as_str()),
            ],
            commit,
        ),
        None => None,
    };
    let toolkit_repo = match toolkit_commit.as_deref() {
        Some(commit) => resolve_repository(
            &[
                report
                    .toolkit
                    .as_ref()
                    .and_then(|toolkit| toolkit.repository_root.as_deref()),
                Some(report.source.repository_root.as_str()),
                Some(current_root_display.as_str()),
            ],
            commit,
        ),
        None => None,
    };
    if implementation_commit.is_some() && implementation_repo.is_none() {
        hard_reasons.push(format!(
            "recorded benchmark implementation commit {} is not available in the current repository",
            implementation_commit.as_deref().unwrap_or("unavailable")
        ));
    }
    if toolkit_commit.is_some() && toolkit_repo.is_none() {
        hard_reasons.push(format!(
            "recorded toolkit commit {} is not available in the current repository",
            toolkit_commit.as_deref().unwrap_or("unavailable")
        ));
    }
    let definition_path = match definition_path {
        Some(path) if is_safe_relative_path(&path) => Some(path),
        Some(path) => {
            hard_reasons.push(format!(
                "recorded benchmark definition path {path:?} is not a safe repository-relative path"
            ));
            None
        }
        None => {
            hard_reasons.push(
                "report does not record the benchmark definition path required for historical replay"
                    .to_owned(),
            );
            None
        }
    };
    if report.replay.implementation_dirty || report.source.implementation_dirty {
        hard_reasons.push(
            "original benchmark implementation snapshot was dirty and cannot be reconstructed from Git"
                .to_owned(),
        );
    }
    let dirty_toolkit_verified = report.toolkit.as_ref().is_some_and(|toolkit| {
        toolkit.dirty
            && Some(crate::metadata::toolkit_source_fingerprint().as_str())
                == Some(toolkit.fingerprint.as_str())
    });
    if report.toolkit.as_ref().is_some_and(|toolkit| toolkit.dirty) && !dirty_toolkit_verified {
        hard_reasons.push(
            "original measurement toolkit snapshot was dirty and the current toolkit sources do not match its recorded fingerprint"
                .to_owned(),
        );
    }
    if report.replay.cargo_profile != "release" {
        hard_reasons.push(format!(
            "recorded Cargo profile {} cannot be restored by the release-only runner",
            report.replay.cargo_profile
        ));
    }

    // Checkpoint commits must still resolve before any workspace is created.
    let mut target_references = Vec::new();
    for checkpoint in &report.replay.checkpoints {
        let reference = checkpoint
            .resolved_commit
            .clone()
            .unwrap_or_else(|| checkpoint.git_reference.clone());
        match current_repository.resolve_commit(&reference) {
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

    let mut worktrees = Vec::new();
    let implementation_root = if hard_reasons.is_empty() {
        let commit = implementation_commit.as_deref().expect("checked above");
        let repository = implementation_repo.as_ref().expect("checked above");
        match TemporaryWorktree::create(repository.root(), commit) {
            Ok(worktree) => {
                let root = worktree.path().to_path_buf();
                worktrees.push(worktree);
                Some(root)
            }
            Err(error) => {
                hard_reasons.push(format!(
                    "cannot create temporary worktree for benchmark implementation commit {commit}: {error}"
                ));
                None
            }
        }
    } else {
        None
    };

    let mut historical_definition = None;
    let mut implementation_source = None;
    let mut workload_fingerprint = None;
    let mut implementation_path_display = None;
    if let Some(implementation_root) = &implementation_root
        && let Some(definition_path) = &definition_path
    {
        let blb_path = implementation_root.join(definition_path);
        match fs::read_to_string(&blb_path) {
            Ok(text) => match BlbDefinition::parse(&blb_path, &text) {
                Ok(definition) => {
                    let definition = definition.with_repository(implementation_root);
                    let computed_workload = definition.workload_fingerprint().ok();
                    let source = definition.implementation_source().ok();
                    if source.is_none() {
                        hard_reasons.push(format!(
                            "historical benchmark implementation source for {definition_path} is unavailable"
                        ));
                    }
                    let display = definition
                        .implementation_path
                        .strip_prefix(implementation_root)
                        .map(display_path)
                        .unwrap_or_else(|_| display_path(&definition.implementation_path));
                    if definition.benchmark_id != report.benchmark.benchmark_id
                        || definition.benchmark_version != report.benchmark.benchmark_version
                    {
                        hard_reasons.push(format!(
                            "historical definition {} version {} does not match recorded {} version {}",
                            definition.benchmark_id,
                            definition.benchmark_version,
                            report.benchmark.benchmark_id,
                            report.benchmark.benchmark_version
                        ));
                    }
                    if definition.fingerprint != report.source.definition_fingerprint {
                        hard_reasons.push(format!(
                            "historical definition fingerprint {} differs from recorded {}",
                            definition.fingerprint, report.source.definition_fingerprint
                        ));
                    }
                    let recorded_workload = if report.replay.workload_fingerprint.is_empty() {
                        report.source.workload_fingerprint.clone()
                    } else {
                        report.replay.workload_fingerprint.clone()
                    };
                    if recorded_workload.is_empty() {
                        soft_reasons.push(
                            "report does not record a workload fingerprint; relying on the recorded commit"
                                .to_owned(),
                        );
                    } else if computed_workload.as_deref() != Some(recorded_workload.as_str()) {
                        hard_reasons.push(format!(
                            "historical workload fingerprint {} differs from recorded {}",
                            computed_workload.as_deref().unwrap_or("unavailable"),
                            recorded_workload
                        ));
                    }
                    if let Some(source_text) = source.as_deref() {
                        let toolkit_version = report
                            .toolkit
                            .as_ref()
                            .map(|toolkit| toolkit.version.as_str())
                            .unwrap_or(env!("CARGO_PKG_VERSION"));
                        let material = format!(
                            "blb={};benchmark={};version={};toolkit={};methodology={};source={}",
                            definition.fingerprint,
                            definition.benchmark_id,
                            definition.benchmark_version,
                            toolkit_version,
                            report.methodology.methodology_version,
                            source_text
                        );
                        let computed_fingerprint = format!("{:016x}", fnv1a(material.as_bytes()));
                        if computed_fingerprint != report.replay.implementation_fingerprint {
                            hard_reasons.push(format!(
                                "historical benchmark implementation fingerprint {computed_fingerprint} differs from recorded {}",
                                report.replay.implementation_fingerprint
                            ));
                        }
                    }
                    implementation_source = source;
                    historical_definition = Some(definition);
                    workload_fingerprint = computed_workload;
                    implementation_path_display = Some(display);
                }
                Err(error) => hard_reasons.push(format!(
                    "cannot parse historical benchmark definition {definition_path}: {error}"
                )),
            },
            Err(error) => hard_reasons.push(format!(
                "historical benchmark definition {definition_path} is unavailable: {error}"
            )),
        }
    }

    let mut fallback_current = false;
    if !hard_reasons.is_empty()
        && options.allow_changed_implementation
        && hard_reasons.iter().all(|reason| {
            reason.contains("benchmark implementation")
                || reason.contains("benchmark definition")
                || reason.contains("historical definition")
                || reason.contains("historical workload")
        })
    {
        hard_reasons.clear();
        let current_commit = current_repository.head().ok();
        soft_reasons.push(format!(
            "original benchmark implementation/workload could not be restored; explicitly using current implementation at commit {} via --allow-changed-implementation",
            current_commit.as_deref().unwrap_or("unavailable")
        ));
        historical_definition = Some(current_definition.clone());
        implementation_source = current_definition.implementation_source().ok();
        workload_fingerprint = current_definition.workload_fingerprint().ok();
        implementation_path_display = Some(
            current_definition
                .implementation_path
                .strip_prefix(&current_root)
                .map(display_path)
                .unwrap_or_else(|_| display_path(&current_definition.implementation_path)),
        );
        implementation_commit = current_commit;
        implementation_repo = Some(current_repository.clone());
        fallback_current = true;
    }

    let toolkit_root = if hard_reasons.is_empty() && !dirty_toolkit_verified {
        let commit = toolkit_commit.as_deref().expect("checked above");
        let repository = toolkit_repo.as_ref().expect("checked above");
        match TemporaryWorktree::create(repository.root(), commit) {
            Ok(worktree) => {
                let root = worktree.path().to_path_buf();
                worktrees.push(worktree);
                Some(root)
            }
            Err(error) => {
                hard_reasons.push(format!(
                    "cannot create temporary worktree for toolkit commit {commit}: {error}"
                ));
                None
            }
        }
    } else {
        None
    };
    let mut toolkit_path = None;
    if dirty_toolkit_verified {
        toolkit_path = Some(PathBuf::from(env!("CARGO_MANIFEST_DIR")));
    }
    if let Some(toolkit_root) = &toolkit_root {
        let candidate = toolkit_root.join("crates").join("boundless-benchmark");
        if candidate.join("Cargo.toml").is_file() {
            toolkit_path = Some(candidate);
        } else {
            hard_reasons.push(format!(
                "toolkit commit {} does not contain crates/boundless-benchmark/Cargo.toml",
                toolkit_commit.as_deref().unwrap_or("unavailable")
            ));
        }
    }

    let expected_definition = historical_definition
        .clone()
        .unwrap_or_else(|| current_definition.clone());
    let mut env_overrides = Vec::new();
    let expected_build_dummy =
        BuildMetadata::expected_benchmark_build(&current_root, &current_root);
    restore_rustflags(
        &report,
        &expected_build_dummy,
        &mut env_overrides,
        &mut soft_reasons,
    );
    restore_toolchain(
        &report,
        &current_root,
        options,
        &mut env_overrides,
        &mut soft_reasons,
        &mut hard_reasons,
    );
    restore_profile_fields(
        &report,
        &expected_build_dummy,
        &mut env_overrides,
        &mut soft_reasons,
    );

    let mut target_features_differ = false;
    if let Some(recorded) = &report.replay.target_features
        && recorded
            != &expected_build_dummy
                .target_features
                .clone()
                .unwrap_or_default()
    {
        target_features_differ = true;
    }
    let actual_config_fingerprint = implementation_root
        .as_ref()
        .and_then(|root| staged_cargo_config_fingerprint(root));
    if report.replay.cargo_config_fingerprint.is_some()
        && report.replay.cargo_config_fingerprint != actual_config_fingerprint
    {
        hard_reasons.push(format!(
            "recorded Cargo configuration fingerprint {} differs from historical configuration {}",
            report
                .replay
                .cargo_config_fingerprint
                .as_deref()
                .unwrap_or("unavailable"),
            actual_config_fingerprint
                .as_deref()
                .unwrap_or("unavailable")
        ));
    } else if report.replay.cargo_config_fingerprint.is_none()
        && actual_config_fingerprint.is_some()
    {
        hard_reasons.push(
            "historical commit contains a Cargo configuration absent from the recorded build"
                .to_owned(),
        );
    }

    // Compare the current runtime/hardware environment with the recorded one.
    let mut current_environment = Environment::collect(&report.execution.environment_id)?;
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
    }
    let compatibility = current_environment.compatibility_with(&report.execution.environment);
    for reason in compatibility.reasons() {
        environment_mismatches.push(reason_label(reason));
    }
    if !environment_mismatches.is_empty() {
        soft_reasons
            .push("current execution environment differs from the recorded environment".to_owned());
    }

    let profile = Profile::parse(&report.execution.profile).unwrap_or(Profile::Standard);
    let config = config_from_report(&report, profile, options.timeout_ms_override)?;
    let timeout_ms = options
        .timeout_ms_override
        .unwrap_or(report.replay.timeout_ms.max(1));
    let toolkit = report
        .toolkit
        .clone()
        .unwrap_or_else(ToolkitMetadata::current);
    let logs_dir = current_definition.logs_dir.clone();

    let source_override = if hard_reasons.is_empty() {
        let current_implementation_fingerprint = if fallback_current {
            current_definition.implementation_fingerprint().ok()
        } else {
            None
        };
        let current_workload_fingerprint = if fallback_current {
            current_definition.workload_fingerprint().ok()
        } else {
            None
        };
        Some(BenchmarkSource {
            definition: expected_definition.clone(),
            implementation_source: implementation_source.clone().unwrap_or_default(),
            implementation_fingerprint: current_implementation_fingerprint
                .unwrap_or_else(|| report.replay.implementation_fingerprint.clone()),
            workload_fingerprint: current_workload_fingerprint
                .or_else(|| workload_fingerprint.clone())
                .unwrap_or_else(|| report.source.workload_fingerprint.clone()),
            implementation_commit: implementation_commit.clone(),
            implementation_ref: Some(format!(
                "restored from {}",
                implementation_commit
                    .as_deref()
                    .unwrap_or("recorded commit")
            )),
            implementation_repository_root: implementation_repo
                .as_ref()
                .map(|repository| repository.root().to_path_buf())
                .unwrap_or_else(|| current_root.clone()),
            implementation_path_display: implementation_path_display
                .clone()
                .unwrap_or_else(|| current_definition.implementation_path.display().to_string()),
            implementation_dirty: false,
            implementation_dirty_paths: Vec::new(),
            logs_dir: logs_dir.clone(),
            toolkit_path: toolkit_path
                .clone()
                .unwrap_or_else(|| PathBuf::from(env!("CARGO_MANIFEST_DIR"))),
            toolkit: toolkit.clone(),
            // The harness is seeded from the subject worktree's lockfile, which
            // reproduces exactly what the original historical build used.
            lockfile_source: None,
            subject_features: report.replay.features.clone(),
            toolkit_features: Vec::new(),
            target: report.replay.target_triple.clone(),
        })
    } else {
        None
    };

    let status = if !hard_reasons.is_empty() {
        ReplayStatus::NotReproducible
    } else if soft_reasons.len() == 1
        && !environment_mismatches.is_empty()
        && soft_reasons[0] == "current execution environment differs from the recorded environment"
    {
        ReplayStatus::EnvironmentDiffers
    } else if !soft_reasons.is_empty() {
        ReplayStatus::PartiallyRestored
    } else {
        ReplayStatus::Restored
    };
    let mut reasons = hard_reasons;
    reasons.extend(soft_reasons);
    // A plan that cannot execute cannot carry live workspaces.
    if status == ReplayStatus::NotReproducible {
        for worktree in worktrees.drain(..) {
            let _ = worktree.cleanup();
        }
    }
    let reproducibility = ReplayReproducibility {
        status,
        original_report: display_path(&report_path),
        original_implementation_fingerprint: report.replay.implementation_fingerprint.clone(),
        current_implementation_fingerprint: current_fingerprint.clone(),
        reasons,
        environment_mismatches: environment_mismatches.clone(),
        environment_warnings: compatibility.warnings().to_vec(),
    };
    let executable = status != ReplayStatus::NotReproducible && source_override.is_some();
    let pairwise_override = Some(
        report
            .comparisons
            .iter()
            .any(|comparison| comparison.kind == ComparisonKind::Pairwise)
            && report.replay.checkpoints.len() == 2,
    );
    let run_options = BlbRunOptions {
        repository_root: current_root.clone(),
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
        settings_override: Some(report.replay.settings.clone()),
        source_override,
        pairwise_override,
    };
    Ok(ReplayPlan {
        original: report,
        definition: expected_definition,
        run_options,
        reproducibility,
        executable,
        worktrees,
    })
}

/// Execute a replay if its configuration is reproducible; otherwise return the
/// explicit refusal plan without running a substitute configuration.
pub fn execute_replay(options: &ReplayOptions) -> Result<ReplayOutcome, ReplayError> {
    let mut plan = prepare_replay(options)?;
    if !plan.executable {
        return Ok(ReplayOutcome {
            plan,
            outcome: None,
        });
    }
    let source = plan
        .run_options
        .source_override
        .clone()
        .ok_or(ReplayError::SourceMissing)?;
    let run_result = external_runner::run_benchmark_with_source(&plan.run_options, source);
    let cleanup = plan.cleanup_worktrees();
    let mut outcome = run_result?;
    if let Err(error) = cleanup {
        return Err(ReplayError::Cleanup(error));
    }
    verify_replayed_result(
        &plan.original,
        &mut outcome.report,
        &mut plan.reproducibility,
    );
    outcome.report.replay.reproducibility = Some(plan.reproducibility.clone());
    Ok(ReplayOutcome {
        plan,
        outcome: Some(outcome),
    })
}

fn verify_report_provenance(report: &BenchmarkReport, hard_reasons: &mut Vec<String>) {
    if report.schema_version < REPLAY_SCHEMA_MINIMUM {
        hard_reasons.push(format!(
            "report schema {} predates toolkit and workload provenance required for true historical replay",
            report.schema_version
        ));
    }
    if report.methodology.methodology_version != MEASUREMENT_METHODOLOGY_VERSION
        || report.replay.methodology_version != MEASUREMENT_METHODOLOGY_VERSION
    {
        hard_reasons.push(format!(
            "recorded methodology version {} cannot be reproduced by toolkit methodology {}",
            report.methodology.methodology_version, MEASUREMENT_METHODOLOGY_VERSION
        ));
    }
    if report.toolkit.is_none() {
        hard_reasons.push(
            "report does not identify the measurement toolkit commit or fingerprint".to_owned(),
        );
    }
    if report.replay.toolkit_commit.is_none() {
        hard_reasons.push(
            "report does not record the measurement toolkit commit required for replay".to_owned(),
        );
    }
    if report.replay.implementation_commit.is_none()
        && report.source.implementation_commit.is_none()
    {
        hard_reasons.push(
            "report does not record the benchmark implementation commit required for replay"
                .to_owned(),
        );
    }
}

fn resolve_repository(candidates: &[Option<&str>], commit: &str) -> Option<GitRepository> {
    for candidate in candidates.iter().flatten() {
        let path = Path::new(candidate);
        if !path.is_dir() {
            continue;
        }
        let Ok(repository) = GitRepository::discover(path) else {
            continue;
        };
        if repository.resolve_commit(commit).is_ok() {
            return Some(repository);
        }
    }
    None
}

fn discovery_or_empty(root: &Path) -> Result<Vec<BlbDefinition>, ReplayError> {
    match blb::discover(&[], root) {
        Ok(definitions) => Ok(definitions),
        Err(blb::BlbDiscoveryError::NoBenchmarks) => Ok(Vec::new()),
        Err(error) => Err(ReplayError::Discovery(error)),
    }
}

fn config_from_report(
    report: &BenchmarkReport,
    profile: Profile,
    timeout_override: Option<u64>,
) -> Result<BenchmarkConfig, ReplayError> {
    let mut config = BenchmarkConfig::for_profile(profile);
    let settings = &report.replay.settings;
    config.warmup_operations = settings.warmup_operations;
    config.iterations = settings.iterations;
    config.repetitions = settings.repetitions;
    config.batch_size = settings.batch_size;
    config.seed = settings.seed;
    config.logical_tick_ns = settings.logical_tick_ns;
    config.execution_budget_ns = settings.execution_budget_ns;
    config.max_workload_duration_ns = settings.max_workload_duration_ns;
    config.max_samples = settings.max_samples;
    config.sampling_budget_ns = settings.sampling_budget_ns;
    config.relative_sample_error = settings.relative_sample_error;
    config.process_timeout_ms = timeout_override.unwrap_or(report.replay.timeout_ms.max(1));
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
        "max_samples",
        "sampling_budget_ns",
        "relative_sample_error",
    ] {
        config.explicit.insert(key.to_owned());
    }
    config
        .validate()
        .map_err(|error| ReplayError::Configuration(error.to_string()))?;
    Ok(config)
}

fn restore_rustflags(
    report: &BenchmarkReport,
    expected_build: &BuildMetadata,
    env_overrides: &mut Vec<(String, String)>,
    soft_reasons: &mut Vec<String>,
) {
    let recorded = report.replay.rustflags.clone();
    let encoded = recorded
        .as_deref()
        .unwrap_or_default()
        .split_whitespace()
        .collect::<Vec<_>>()
        .join("\u{1f}");
    env_overrides.push(("CARGO_ENCODED_RUSTFLAGS".to_owned(), encoded));
    env_overrides.push(("RUSTFLAGS".to_owned(), recorded.clone().unwrap_or_default()));
    if recorded != expected_build.rustflags {
        if let Some(value) = recorded {
            soft_reasons.push(format!(
                "restored recorded RUSTFLAGS via environment override: {value}"
            ));
        } else {
            soft_reasons
                .push("cleared current RUSTFLAGS to match the recorded configuration".to_owned());
        }
    }
}

fn restore_toolchain(
    report: &BenchmarkReport,
    current_root: &Path,
    options: &ReplayOptions,
    env_overrides: &mut Vec<(String, String)>,
    soft_reasons: &mut Vec<String>,
    hard_reasons: &mut Vec<String>,
) {
    let current_build = BuildMetadata::collect_current(current_root, current_root);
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
}

fn restore_profile_fields(
    report: &BenchmarkReport,
    expected: &BuildMetadata,
    env_overrides: &mut Vec<(String, String)>,
    soft_reasons: &mut Vec<String>,
) {
    let values: [(&str, &str, Option<String>, Option<String>); 6] = [
        (
            "CARGO_PROFILE_RELEASE_OPT_LEVEL",
            "optimization level",
            report.replay.optimization_level.clone(),
            expected.optimization_level.clone(),
        ),
        (
            "CARGO_PROFILE_RELEASE_DEBUG",
            "debug info",
            report.replay.debug_info.clone(),
            expected.debug_info.clone(),
        ),
        (
            "CARGO_PROFILE_RELEASE_LTO",
            "LTO setting",
            report.replay.lto.clone(),
            expected.lto.clone(),
        ),
        (
            "CARGO_PROFILE_RELEASE_CODEGEN_UNITS",
            "codegen units",
            report.replay.codegen_units.map(|value| value.to_string()),
            expected.codegen_units.map(|value| value.to_string()),
        ),
        (
            "CARGO_PROFILE_RELEASE_PANIC",
            "panic strategy",
            report.replay.panic_strategy.clone(),
            expected.panic_strategy.clone(),
        ),
        (
            "CARGO_PROFILE_RELEASE_DEBUG_ASSERTIONS",
            "debug assertions",
            report
                .replay
                .debug_assertions
                .map(|value| value.to_string()),
            expected.debug_assertions.map(|value| value.to_string()),
        ),
    ];
    for (env_var, label, recorded, expected_value) in values {
        if recorded == expected_value {
            continue;
        }
        match recorded {
            Some(value) => {
                env_overrides.push((env_var.to_owned(), value.clone()));
                soft_reasons.push(format!("restored recorded {label} ({value}) via {env_var}"));
            }
            None => soft_reasons.push(format!(
                "recorded {label} is unavailable; using the historical build configuration"
            )),
        }
    }
}

fn staged_cargo_config_fingerprint(root: &Path) -> Option<String> {
    for relative in [".cargo/config.toml", ".cargo/config"] {
        let path = root.join(relative);
        if let Ok(bytes) = fs::read(path) {
            return Some(format!("{:016x}", fnv1a(&bytes)));
        }
    }
    None
}

fn is_safe_relative_path(path: &str) -> bool {
    let path = Path::new(path);
    !path.is_absolute()
        && path
            .components()
            .all(|component| matches!(component, Component::Normal(_)))
}

fn verify_replayed_result(
    original: &BenchmarkReport,
    replayed: &mut BenchmarkReport,
    reproducibility: &mut ReplayReproducibility,
) {
    let mut mismatches = Vec::new();
    if let Some(toolkit) = &replayed.toolkit
        && let Some(original_toolkit) = &original.toolkit
    {
        if toolkit.fingerprint != original_toolkit.fingerprint {
            mismatches.push(format!(
                "toolkit fingerprint {} differs from recorded {}",
                toolkit.fingerprint, original_toolkit.fingerprint
            ));
        }
        if toolkit.commit != original_toolkit.commit {
            mismatches.push("toolkit commit differs from the recorded commit".to_owned());
        }
    }
    if replayed.source.implementation_fingerprint != original.source.implementation_fingerprint {
        mismatches
            .push("benchmark implementation fingerprint differs from the original".to_owned());
    }
    if replayed.build.optimization_level != original.build.optimization_level
        || replayed.build.lto != original.build.lto
        || replayed.build.codegen_units != original.build.codegen_units
        || replayed.build.features != original.build.features
        || replayed.build.rustflags != original.build.rustflags
        || replayed.build.target_triple != original.build.target_triple
        || replayed.build.target_features != original.build.target_features
        || replayed.build.cargo_config_fingerprint != original.build.cargo_config_fingerprint
        || replayed.build.dependency_fingerprint != original.build.dependency_fingerprint
    {
        mismatches.push("effective build configuration differs from the original".to_owned());
    }
    if replayed.execution.settings != original.execution.settings {
        mismatches.push("effective measurement settings differ from the original".to_owned());
    }
    if replayed.execution.parameters != original.execution.parameters {
        mismatches.push("workload parameters differ from the original".to_owned());
    }
    if replayed.execution.modes != original.execution.modes {
        mismatches.push("measurement modes differ from the original".to_owned());
    }
    if replayed.execution.order_balanced != original.execution.order_balanced {
        mismatches.push("order-balanced execution schedule differs from the original".to_owned());
    }
    if mismatches.is_empty() {
        return;
    }
    reproducibility.status = ReplayStatus::NotReproducible;
    reproducibility.reasons.extend(mismatches);
    replayed.validity.invalidate(
        "replayed configuration differs from the original report; result is not a valid historical replay",
    );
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
    let text = fs::read_to_string(&json_path)?;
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
    Git(#[from] GitError),
    /// Benchmark definition discovery failed.
    #[error("definition discovery error: {0}")]
    Discovery(#[from] blb::BlbDiscoveryError),
    /// Environment information could not be collected.
    #[error("environment error: {0}")]
    Environment(#[from] crate::environment::EnvironmentError),
    /// Recorded settings could not be reconstructed.
    #[error("configuration error: {0}")]
    Configuration(String),
    /// The prepared replay source is missing unexpectedly.
    #[error("replay source snapshot is missing")]
    SourceMissing,
    /// Temporary replay worktrees could not be cleaned up.
    #[error("replay cleanup failed: {0}")]
    Cleanup(String),
    /// The benchmark runner failed to execute the replay.
    #[error("runner error: {0}")]
    Runner(#[from] external_runner::RunnerError),
    /// A filesystem operation failed while loading replay inputs.
    #[error("filesystem error: {0}")]
    Io(#[from] std::io::Error),
}
