//! Git-aware orchestration for crate-owned `.blb` benchmarks.
//!
//! The current benchmark implementation and centralized toolkit are compiled
//! against the selected revision of the subject crate. Subject sources are
//! materialized only in detached temporary worktrees; the caller's checkout is
//! never checked out, reset, or stashed. Measurements run sequentially in
//! separate processes and are persisted as Markdown/JSON report pairs.

use std::collections::BTreeSet;
use std::path::PathBuf;
use std::time::{Instant, SystemTime};

use thiserror::Error;

use crate::blb::{BlbDefinition, BlbMeasurement};
use crate::config::{BenchmarkConfig, Profile};
use crate::environment::Environment;
use crate::external::{
    EXTERNAL_PROTOCOL_VERSION, ExternalRequest, MEASUREMENT_METHODOLOGY_VERSION,
};
use crate::git::{GitError, GitRepository};
use crate::history::{self, WrittenReport};
use crate::metadata::{
    BuildMetadata, SourceMetadata, display_path, normalize_environment, source_status,
};
use crate::metric::MetricMode;
use crate::report::{
    ALLOCATION_POLICY, BenchmarkIdentity, BenchmarkReport, COMPARABILITY_POLICY, ComparisonKind,
    ErrorKind, ExecutionMetadata, MethodologyMetadata, PERCENTILE_POLICY, REPORT_SCHEMA_VERSION,
    ReplayCheckpoint, ReplayMetadata, ReplayReproducibility, ReportCheckpoint,
    ReportCheckpointStatus, ReportComparison, ReportError, SAMPLE_POLICY, TIMER_POLICY, Validity,
    compare_checkpoints, replay_command, report_id,
};
use crate::revision::format_utc;

mod builder;
mod execution;
mod process;
mod targets;
#[cfg(test)]
mod tests;

use builder::ExternalBuildManager;
use execution::execute_target;
use targets::resolve_targets;

/// Which `.blb` checkpoints or revisions should run.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BlbSelection {
    /// Measure the current working tree, including local changes.
    Worktree,
    /// Measure the current committed HEAD revision.
    HeadOnly,
    /// Measure the checkpoints declared by the definition and HEAD.
    Declared,
    /// Measure checkpoints selected by their declared names.
    Names(Vec<String>),
    /// Measure revisions selected by Git references.
    References(Vec<String>),
    /// Measure Git references with caller supplied checkpoint labels.
    NamedReferences(Vec<(String, String)>),
    /// Compare the specified baseline and candidate selectors.
    Revisions {
        /// Baseline checkpoint name or Git reference selector.
        baseline: String,
        /// Candidate checkpoint name or Git reference selector.
        candidate: String,
    },
}

/// Inputs for one benchmark report run.
#[derive(Clone, Debug)]
pub struct BlbRunOptions {
    /// Path used to locate the Git repository.
    pub repository_root: PathBuf,
    /// Named measurement profile for the run.
    pub profile: Profile,
    /// Benchmark configuration supplying measurement defaults.
    pub config: BenchmarkConfig,
    /// Checkpoints or revisions to measure.
    pub selection: BlbSelection,
    /// Optional replacement for the definition's measurement modes.
    pub modes_override: Option<Vec<MetricMode>>,
    /// Optional process timeout in milliseconds.
    pub timeout_ms_override: Option<u64>,
    /// Whether to persist the generated report pair.
    pub save_logs: bool,
    /// Command arguments recorded for this invocation.
    pub original_command: Vec<String>,
    /// Environment variable values to apply to build and runner processes.
    pub env_overrides: Vec<(String, String)>,
    /// Optional reproducibility assessment for a replay.
    pub replay: Option<ReplayReproducibility>,
    /// Optional replacement for the definition's workload parameters.
    pub parameters_override: Option<crate::settings::BenchmarkParameters>,
}

/// Result of running one benchmark definition.
#[derive(Clone, Debug)]
pub struct BlbRunOutcome {
    /// Structured results, including checkpoint failures and comparisons.
    pub report: BenchmarkReport,
    /// Paths of the saved report pair, if persistence was requested.
    pub written: Option<WrittenReport>,
}

/// A resolved historical/current target.
#[derive(Clone, Debug)]
pub(super) struct ResolvedTarget {
    pub(super) name: String,
    pub(super) git_reference: String,
    pub(super) commit: Option<String>,
    pub(super) description: Option<String>,
    pub(super) use_worktree: bool,
    pub(super) resolution_error: Option<String>,
}

/// Run one benchmark across the selected checkpoints and optionally persist its
/// report pair under the benchmark's own `logs/` directory.
pub fn run_benchmark(
    options: &BlbRunOptions,
    definition: &BlbDefinition,
) -> Result<BlbRunOutcome, RunnerError> {
    let repository = GitRepository::discover(&options.repository_root)?;
    let repository_root = repository.root().to_path_buf();
    let head = repository.head()?;
    let current_status = source_status(&repository)?;
    let current_source_fingerprint = repository.source_fingerprint()?;
    let implementation_source = definition.implementation_source()?;
    let implementation_fingerprint = definition.implementation_fingerprint()?;
    let started_at = format_utc(SystemTime::now());
    let started = Instant::now();
    let settings = definition.measurement.resolve_settings(&options.config);
    let modes = resolve_modes(
        &options.modes_override,
        &definition.measurement,
        &options.config,
    )?;
    let timeout_ms = options
        .timeout_ms_override
        .or(definition.measurement.timeout_ms)
        .unwrap_or_else(|| (options.config.max_workload_duration_ns / 1_000_000).max(1));
    let targets = resolve_targets(
        &repository,
        &head,
        &current_source_fingerprint,
        definition,
        &options.selection,
    )?;

    let identity = BenchmarkIdentity {
        crate_name: definition.crate_name.clone(),
        benchmark_name: definition.benchmark_name.clone(),
        benchmark_id: definition.benchmark_id.clone(),
        benchmark_version: definition.benchmark_version,
        implementation_version: 1,
        implementation_path: display_path(&definition.implementation_path),
        target_name: definition.target_name.clone(),
        title: definition.title.clone(),
        description: definition.description.clone(),
    };
    let request = ExternalRequest {
        protocol_version: EXTERNAL_PROTOCOL_VERSION,
        benchmark_id: identity.benchmark_id.clone(),
        benchmark_version: identity.benchmark_version,
        implementation_version: identity.implementation_version,
        parameters: options
            .parameters_override
            .clone()
            .unwrap_or_else(|| definition.parameters.clone()),
        settings: settings.clone(),
        modes: modes.clone(),
    };

    let mut builds = ExternalBuildManager::new(&repository_root, options.env_overrides.clone());
    let mut checkpoints = Vec::with_capacity(targets.len());
    let mut runner_processes = 0_u32;
    for target in &targets {
        let checkpoint = execute_target(
            &repository,
            definition,
            &implementation_source,
            target,
            &request,
            &settings,
            timeout_ms,
            &mut builds,
            &current_status.dirty,
            &current_status.dirty_paths,
        )?;
        if checkpoint.runner_duration_ns.is_some() {
            runner_processes += 1;
        }
        checkpoints.push(checkpoint);
    }
    let cleanup_errors = builds.finish();

    let end_status = source_status(&repository)?;
    let implementation_dirty = current_status.dirty || end_status.dirty;
    let mut dirty_paths = current_status.dirty_paths.clone();
    for path in end_status.dirty_paths {
        if !dirty_paths.contains(&path) {
            dirty_paths.push(path);
        }
    }
    let dirty_count = dirty_paths.len();
    let dirty_summary = dirty_paths
        .iter()
        .take(8)
        .cloned()
        .collect::<Vec<_>>()
        .join(", ");
    dirty_paths.truncate(64);

    let mut validity = Validity::valid();
    if implementation_dirty {
        validity.invalidate(format!(
            "benchmark implementation source snapshot is dirty ({dirty_count} path(s); first: {dirty_summary})"
        ));
    }
    if checkpoints
        .iter()
        .any(|checkpoint| checkpoint.status != ReportCheckpointStatus::Measured)
    {
        validity.invalidate("one or more checkpoints did not complete successfully");
    }
    if !cleanup_errors.is_empty() {
        validity.invalidate("temporary build resources could not be fully cleaned up");
    }
    let process_cleanup_errors: Vec<(String, String)> = checkpoints
        .iter()
        .filter_map(|checkpoint| {
            checkpoint
                .details
                .get("process_cleanup_error")
                .map(|message| (checkpoint.name.clone(), message.clone()))
        })
        .collect();
    if !process_cleanup_errors.is_empty() {
        validity.invalidate("one or more worker temporary directories could not be removed");
    }

    let comparisons = build_comparisons(&options.selection, &checkpoints);
    let (metric_definitions, tolerances) = BenchmarkReport::canonical_metric_metadata(&checkpoints);
    let mut errors = BenchmarkReport::errors_from_checkpoints(&checkpoints);
    for error in &cleanup_errors {
        errors.push(ReportError {
            checkpoint: None,
            kind: ErrorKind::Infrastructure,
            message: error.clone(),
            diagnostics: None,
        });
    }
    for (checkpoint, message) in process_cleanup_errors {
        errors.push(ReportError {
            checkpoint: Some(checkpoint),
            kind: ErrorKind::Infrastructure,
            message,
            diagnostics: None,
        });
    }
    let method_build = checkpoints
        .iter()
        .find_map(|checkpoint| checkpoint.build.as_ref())
        .cloned()
        .unwrap_or_else(|| {
            BuildMetadata::expected_benchmark_build(&repository_root, &repository_root)
        });
    let build = method_build.clone();
    let mut environment = Environment::collect(&options.config.environment_id)?;
    normalize_environment(&mut environment, &method_build);
    let replay = ReplayMetadata {
        command: replay_command(&identity),
        benchmark: identity.clone(),
        checkpoints: targets
            .iter()
            .map(|target| ReplayCheckpoint {
                name: target.name.clone(),
                git_reference: target.git_reference.clone(),
                resolved_commit: target.commit.clone(),
            })
            .collect(),
        implementation_commit: Some(head.clone()),
        implementation_fingerprint: implementation_fingerprint.clone(),
        implementation_dirty,
        methodology_version: MEASUREMENT_METHODOLOGY_VERSION,
        parameters: options
            .parameters_override
            .clone()
            .unwrap_or_else(|| definition.parameters.clone()),
        settings: settings.clone(),
        timeout_ms,
        modes: modes.clone(),
        environment_id: options.config.environment_id.clone(),
        rustc_version: method_build.rustc_version.clone(),
        rustc_host: method_build.rustc_host.clone(),
        cargo_version: method_build.cargo_version.clone(),
        target_triple: method_build.target_triple.clone(),
        cargo_profile: method_build.cargo_profile.clone(),
        optimization_level: method_build.optimization_level.clone(),
        debug_info: method_build.debug_info.clone(),
        debug_assertions: method_build.debug_assertions,
        lto: method_build.lto.clone(),
        codegen_units: method_build.codegen_units,
        panic_strategy: method_build.panic_strategy.clone(),
        target_features: method_build.target_features.clone(),
        cargo_config_fingerprint: method_build.cargo_config_fingerprint.clone(),
        features: method_build.features.clone(),
        rustflags: method_build.rustflags.clone(),
        replay_of_report: options
            .replay
            .as_ref()
            .map(|replay| replay.original_report.clone()),
        reproducibility: options.replay.clone(),
    };
    let finished_at = format_utc(SystemTime::now());
    let source = SourceMetadata {
        repository_root: display_path(&repository_root),
        implementation_commit: Some(head.clone()),
        implementation_ref: repository.branch().or_else(|| Some("detached".to_owned())),
        implementation_dirty,
        implementation_dirty_paths: dirty_paths,
        definition_fingerprint: definition.fingerprint.clone(),
        implementation_fingerprint: implementation_fingerprint.clone(),
        benchmark_version: definition.benchmark_version,
        implementation_version: identity.implementation_version,
        methodology_version: MEASUREMENT_METHODOLOGY_VERSION,
    };
    let calibration = checkpoints
        .iter()
        .find_map(|checkpoint| checkpoint.calibration.clone());
    let methodology = MethodologyMetadata {
        toolkit_version: env!("CARGO_PKG_VERSION").to_owned(),
        protocol_version: EXTERNAL_PROTOCOL_VERSION,
        methodology_version: MEASUREMENT_METHODOLOGY_VERSION,
        timer: TIMER_POLICY.to_owned(),
        sample_policy: SAMPLE_POLICY.to_owned(),
        percentile_policy: PERCENTILE_POLICY.to_owned(),
        allocation_policy: ALLOCATION_POLICY.to_owned(),
        comparability_policy: COMPARABILITY_POLICY.to_owned(),
        calibration,
    };
    let execution = ExecutionMetadata {
        started_at: started_at.clone(),
        finished_at,
        environment_id: options.config.environment_id.clone(),
        environment,
        profile: options.profile.as_str().to_owned(),
        settings,
        parameters: options
            .parameters_override
            .clone()
            .unwrap_or_else(|| definition.parameters.clone()),
        modes,
        sequential: true,
        runner_processes,
    };
    let report = BenchmarkReport {
        schema_version: REPORT_SCHEMA_VERSION,
        report_id: report_id(
            &identity.benchmark_id,
            &implementation_fingerprint,
            SystemTime::now(),
        ),
        created_at: started_at,
        benchmark: identity,
        validity,
        source,
        build,
        execution,
        methodology,
        checkpoints,
        metric_definitions,
        comparisons,
        tolerances,
        errors,
        replay,
    };
    report
        .validate()
        .map_err(|error| RunnerError::Report(error.to_string()))?;
    let written = if options.save_logs {
        Some(history::write_report_pair(&report, &definition.logs_dir)?)
    } else {
        None
    };
    let _ = started.elapsed();
    Ok(BlbRunOutcome { report, written })
}

fn resolve_modes(
    override_modes: &Option<Vec<MetricMode>>,
    measurement: &BlbMeasurement,
    _config: &BenchmarkConfig,
) -> Result<Vec<MetricMode>, RunnerError> {
    let modes = override_modes
        .clone()
        .or_else(|| measurement.modes.clone())
        .unwrap_or_else(|| {
            vec![
                MetricMode::Latency,
                MetricMode::Throughput,
                MetricMode::Allocations,
                MetricMode::Memory,
            ]
        });
    if modes.is_empty() {
        return Err(RunnerError::Selection(
            "at least one measurement mode is required".to_owned(),
        ));
    }
    let mut unique = BTreeSet::new();
    for mode in &modes {
        if !unique.insert(*mode) {
            return Err(RunnerError::Selection(format!(
                "measurement mode {} is repeated",
                mode.as_str()
            )));
        }
    }
    Ok(modes)
}

fn build_comparisons(
    selection: &BlbSelection,
    checkpoints: &[ReportCheckpoint],
) -> Vec<ReportComparison> {
    let mut comparisons = Vec::new();
    match selection {
        BlbSelection::Revisions { .. } if checkpoints.len() == 2 => {
            comparisons.push(compare_checkpoints(
                &checkpoints[0],
                &checkpoints[1],
                ComparisonKind::Pairwise,
            ));
        }
        BlbSelection::Worktree | BlbSelection::HeadOnly if checkpoints.len() < 2 => {}
        _ => {
            for index in 1..checkpoints.len() {
                comparisons.push(compare_checkpoints(
                    &checkpoints[index - 1],
                    &checkpoints[index],
                    ComparisonKind::Previous,
                ));
            }
            if checkpoints.len() > 2 {
                for index in 2..checkpoints.len() {
                    comparisons.push(compare_checkpoints(
                        &checkpoints[0],
                        &checkpoints[index],
                        ComparisonKind::FirstBaseline,
                    ));
                }
            }
        }
    }
    comparisons
}

/// A failure preventing report orchestration.
#[derive(Debug, Error)]
pub enum RunnerError {
    /// Repository discovery or Git operations failed.
    #[error("Git error: {0}")]
    Git(#[from] GitError),
    /// Environment information could not be collected.
    #[error("environment error: {0}")]
    Environment(#[from] crate::environment::EnvironmentError),
    /// The benchmark definition could not be loaded or used.
    #[error("benchmark definition error: {0}")]
    Definition(#[from] crate::blb::BlbError),
    /// The requested checkpoints or measurement modes are invalid.
    #[error("invalid benchmark selection: {0}")]
    Selection(String),
    /// Report construction or validation failed.
    #[error("report error: {0}")]
    Report(String),
    /// Report persistence or history handling failed.
    #[error("history error: {0}")]
    History(#[from] history::HistoryError),
    /// A filesystem operation failed.
    #[error("filesystem error: {0}")]
    Io(#[from] std::io::Error),
}
