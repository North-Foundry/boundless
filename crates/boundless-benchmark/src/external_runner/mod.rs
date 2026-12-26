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
    EXTERNAL_PROTOCOL_VERSION, ExternalRequest, MEASUREMENT_METHODOLOGY_VERSION, ResultStatus,
};
use crate::git::{GitError, GitRepository};
use crate::history::{self, WrittenReport};
use crate::measurement::{AdaptiveSamplingRecord, AdaptiveStopReason, relative_standard_error};
use crate::metadata::{
    BuildMetadata, SourceMetadata, display_path, normalize_environment, source_status,
};
use crate::metric::{MetricAggregation, MetricMode, MetricReliability, MetricSummary, MetricValue};
use crate::report::{
    ADAPTIVE_SAMPLING_POLICY, ALLOCATION_POLICY, BenchmarkIdentity, BenchmarkReport,
    COMPARABILITY_POLICY, CheckpointError, ComparisonKind, ErrorKind, ExecutionMetadata,
    MethodologyMetadata, PERCENTILE_POLICY, RELIABILITY_POLICY, REPORT_SCHEMA_VERSION,
    ReplayCheckpoint, ReplayMetadata, ReplayReproducibility, ReportCheckpoint,
    ReportCheckpointStatus, ReportComparison, ReportError, SAMPLE_POLICY, TIMER_POLICY,
    ToolkitMetadata, Validity, compare_checkpoints, replay_command, report_id,
};
use crate::revision::format_utc;
use crate::settings::WorkloadSettings;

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
    /// Optional exact replacement for the effective workload settings.
    pub settings_override: Option<WorkloadSettings>,
    /// Optional historical source snapshot prepared for a replay.
    pub source_override: Option<BenchmarkSource>,
    /// Force pairwise comparison semantics (including order-balanced passes)
    /// when replay restores a recorded comparison by immutable commit IDs.
    pub pairwise_override: Option<bool>,
}

/// Source snapshot used to compile a crate-owned benchmark.
///
/// Normal runs use the current checkout. Replay builds a snapshot from
/// temporary Git worktrees containing the original benchmark implementation
/// and measurement toolkit.
#[derive(Clone, Debug)]
pub struct BenchmarkSource {
    /// Parsed benchmark definition from the source snapshot.
    pub definition: BlbDefinition,
    /// Rust benchmark source text from the source snapshot.
    pub implementation_source: String,
    /// Fingerprint recorded for the benchmark implementation.
    pub implementation_fingerprint: String,
    /// Toolkit-independent fingerprint of the definition and workload source.
    pub workload_fingerprint: String,
    /// Commit of the implementation repository.
    pub implementation_commit: Option<String>,
    /// Reference or description of the implementation snapshot.
    pub implementation_ref: Option<String>,
    /// Repository containing the benchmark implementation.
    pub implementation_repository_root: PathBuf,
    /// Display path of the benchmark implementation recorded in reports.
    pub implementation_path_display: String,
    /// Whether the implementation snapshot contains uncommitted source.
    pub implementation_dirty: bool,
    /// Paths contributing to implementation dirtiness.
    pub implementation_dirty_paths: Vec<String>,
    /// Directory where report logs are written.
    pub logs_dir: PathBuf,
    /// Path of the measurement toolkit crate used for the harness build.
    pub toolkit_path: PathBuf,
    /// Expected toolkit provenance for this source snapshot.
    pub toolkit: ToolkitMetadata,
    /// Optional historical lockfile used to seed harness resolution.
    pub lockfile_source: Option<PathBuf>,
    /// Subject crate features restored for the harness build.
    pub subject_features: Vec<String>,
    /// Toolkit crate features restored for the harness build.
    pub toolkit_features: Vec<String>,
    /// Optional explicit compilation target restored for the harness build.
    pub target: Option<String>,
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
    let status = source_status(&repository)?;
    let implementation_source = definition.implementation_source()?;
    let implementation_fingerprint = definition.implementation_fingerprint()?;
    let workload_fingerprint = definition.workload_fingerprint()?;
    let source = BenchmarkSource {
        definition: definition.clone(),
        implementation_source,
        implementation_fingerprint,
        workload_fingerprint,
        implementation_commit: Some(head),
        implementation_ref: repository.branch().or_else(|| Some("detached".to_owned())),
        implementation_repository_root: repository_root.clone(),
        implementation_path_display: definition
            .implementation_path
            .strip_prefix(&repository_root)
            .map(display_path)
            .unwrap_or_else(|_| display_path(&definition.implementation_path)),
        implementation_dirty: status.dirty,
        implementation_dirty_paths: status.dirty_paths,
        logs_dir: definition.logs_dir.clone(),
        toolkit_path: PathBuf::from(env!("CARGO_MANIFEST_DIR")),
        toolkit: ToolkitMetadata::current(),
        lockfile_source: None,
        subject_features: definition.subject_features.clone(),
        toolkit_features: Vec::new(),
        target: None,
    };
    run_benchmark_with_source(options, source)
}

/// Run one benchmark from an explicit source snapshot. Normal runs use the
/// current checkout; true replay passes a snapshot prepared from temporary Git
/// worktrees containing the original implementation and toolkit.
pub fn run_benchmark_with_source(
    options: &BlbRunOptions,
    source: BenchmarkSource,
) -> Result<BlbRunOutcome, RunnerError> {
    let repository = GitRepository::discover(&source.implementation_repository_root)?;
    let repository_root = repository.root().to_path_buf();
    let definition = &source.definition;
    let head = source.implementation_commit.clone().ok_or_else(|| {
        RunnerError::Selection("source snapshot has no committed implementation".to_owned())
    })?;
    let current_source_fingerprint = repository
        .source_fingerprint()
        .unwrap_or_else(|_| "unknown".to_owned());
    let started_at = format_utc(SystemTime::now());
    let started = Instant::now();
    let settings = options
        .settings_override
        .clone()
        .unwrap_or_else(|| definition.measurement.resolve_settings(&options.config));
    let modes = resolve_modes(
        &options.modes_override,
        &definition.measurement,
        &options.config,
    )?;
    let timeout_ms = options
        .timeout_ms_override
        .or(definition.measurement.timeout_ms)
        .unwrap_or(options.config.process_timeout_ms.max(1));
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
        implementation_path: source.implementation_path_display.clone(),
        target_name: definition.target_name.clone(),
        title: definition.title.clone(),
        description: definition.description.clone(),
    };
    let parameters = options
        .parameters_override
        .clone()
        .unwrap_or_else(|| definition.parameters.clone());
    let request = ExternalRequest {
        protocol_version: EXTERNAL_PROTOCOL_VERSION,
        benchmark_id: identity.benchmark_id.clone(),
        benchmark_version: identity.benchmark_version,
        implementation_version: identity.implementation_version,
        parameters: parameters.clone(),
        settings: settings.clone(),
        modes: modes.clone(),
    };

    let mut builds = ExternalBuildManager::new(
        &repository_root,
        source.toolkit_path.clone(),
        source.lockfile_source.clone(),
        source.subject_features.clone(),
        source.toolkit_features.clone(),
        source.target.clone(),
        options.env_overrides.clone(),
    );
    let pairwise = options
        .pairwise_override
        .unwrap_or(matches!(&options.selection, BlbSelection::Revisions { .. }));
    let order_balanced = pairwise && targets.len() >= 2;
    let pass_count = if order_balanced { 2 } else { 1 };
    let mut collected: Vec<Vec<ReportCheckpoint>> =
        (0..targets.len()).map(|_| Vec::new()).collect();
    let mut executed_order = Vec::new();
    let mut runner_processes = 0_u32;
    for pass in 0..pass_count {
        let indices: Vec<usize> = if pass == 0 {
            (0..targets.len()).collect()
        } else {
            (0..targets.len()).rev().collect()
        };
        for index in indices {
            let target = &targets[index];
            let mut checkpoint = execute_target(
                &repository,
                definition,
                &source.implementation_source,
                target,
                &request,
                &settings,
                timeout_ms,
                &mut builds,
                &source.implementation_dirty,
                &source.implementation_dirty_paths,
            )?;
            if checkpoint.status == ReportCheckpointStatus::Measured
                && let Some(actual) = checkpoint.details.get("response_toolkit_fingerprint")
                && actual != &source.toolkit.fingerprint
            {
                checkpoint.status = ReportCheckpointStatus::Failed;
                checkpoint.benchmark_status = Some(ResultStatus::Failed);
                checkpoint.metrics.clear();
                checkpoint.notes.clear();
                checkpoint.error = Some(CheckpointError::new(
                    ErrorKind::Incompatible,
                    format!(
                        "benchmark executable used toolkit fingerprint {} instead of the expected {}",
                        actual, source.toolkit.fingerprint
                    ),
                ));
            }
            if checkpoint.runner_duration_ns.is_some() {
                runner_processes += 1;
            }
            executed_order.push(target.name.clone());
            collected[index].push(checkpoint);
        }
    }
    let checkpoints: Vec<ReportCheckpoint> = collected
        .into_iter()
        .map(merge_order_balanced_runs)
        .collect();
    let cleanup_errors = builds.finish();

    let mut implementation_dirty = source.implementation_dirty;
    let mut dirty_paths = source.implementation_dirty_paths.clone();
    // The caller's checkout is never modified by a replay. For normal runs,
    // re-check the working tree so concurrent edits cannot be promoted.
    if options.source_override.is_none() {
        let end_status = source_status(&repository)?;
        implementation_dirty |= end_status.dirty;
        for path in end_status.dirty_paths {
            if !dirty_paths.contains(&path) {
                dirty_paths.push(path);
            }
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

    let comparisons = build_comparisons(pairwise, &options.selection, &checkpoints);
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
    let toolkit = toolkit_from_checkpoints(&checkpoints, &source.toolkit);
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
        implementation_commit: source.implementation_commit.clone(),
        definition_path: Some(definition.display_path.clone()),
        toolkit_commit: toolkit.commit.clone(),
        toolkit_fingerprint: Some(toolkit.fingerprint.clone()),
        implementation_fingerprint: source.implementation_fingerprint.clone(),
        workload_fingerprint: source.workload_fingerprint.clone(),
        implementation_dirty,
        methodology_version: MEASUREMENT_METHODOLOGY_VERSION,
        parameters: parameters.clone(),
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
    let source_metadata = SourceMetadata {
        repository_root: display_path(&repository_root),
        implementation_commit: source.implementation_commit.clone(),
        implementation_ref: source.implementation_ref.clone(),
        implementation_dirty,
        implementation_dirty_paths: dirty_paths,
        definition_fingerprint: definition.fingerprint.clone(),
        implementation_fingerprint: source.implementation_fingerprint.clone(),
        workload_fingerprint: source.workload_fingerprint.clone(),
        definition_path: Some(definition.display_path.clone()),
        benchmark_version: definition.benchmark_version,
        implementation_version: identity.implementation_version,
        methodology_version: MEASUREMENT_METHODOLOGY_VERSION,
    };
    let calibration = checkpoints
        .iter()
        .find_map(|checkpoint| checkpoint.calibration.clone());
    let methodology = MethodologyMetadata {
        toolkit_version: toolkit.version.clone(),
        protocol_version: EXTERNAL_PROTOCOL_VERSION,
        methodology_version: MEASUREMENT_METHODOLOGY_VERSION,
        timer: TIMER_POLICY.to_owned(),
        sample_policy: SAMPLE_POLICY.to_owned(),
        percentile_policy: PERCENTILE_POLICY.to_owned(),
        allocation_policy: ALLOCATION_POLICY.to_owned(),
        comparability_policy: COMPARABILITY_POLICY.to_owned(),
        calibration,
        adaptive_sampling_policy: format!("{ADAPTIVE_SAMPLING_POLICY}; {RELIABILITY_POLICY}"),
    };
    let execution = ExecutionMetadata {
        started_at: started_at.clone(),
        finished_at,
        environment_id: options.config.environment_id.clone(),
        environment,
        profile: options.profile.as_str().to_owned(),
        settings,
        parameters,
        modes,
        sequential: true,
        runner_processes,
        checkpoint_order: executed_order,
        order_balanced,
    };
    let report = BenchmarkReport {
        schema_version: REPORT_SCHEMA_VERSION,
        report_id: report_id(
            &identity.benchmark_id,
            &source.implementation_fingerprint,
            SystemTime::now(),
        ),
        created_at: started_at,
        benchmark: identity,
        validity,
        source: source_metadata,
        toolkit: Some(toolkit),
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
        Some(history::write_report_pair(&report, &source.logs_dir)?)
    } else {
        None
    };
    let _ = started.elapsed();
    Ok(BlbRunOutcome { report, written })
}

fn toolkit_from_checkpoints(
    checkpoints: &[ReportCheckpoint],
    expected: &ToolkitMetadata,
) -> ToolkitMetadata {
    for checkpoint in checkpoints {
        let Some(version) = checkpoint.details.get("response_toolkit_version") else {
            continue;
        };
        return ToolkitMetadata {
            name: expected.name.clone(),
            version: version.clone(),
            repository_root: expected.repository_root.clone(),
            commit: checkpoint
                .details
                .get("response_toolkit_commit")
                .filter(|value| value.as_str() != "unavailable")
                .cloned()
                .or_else(|| expected.commit.clone()),
            dirty: expected.dirty,
            fingerprint: checkpoint
                .details
                .get("response_toolkit_fingerprint")
                .filter(|value| value.as_str() != "unavailable")
                .cloned()
                .unwrap_or_else(|| expected.fingerprint.clone()),
            methodology_version: checkpoint
                .details
                .get("response_methodology_version")
                .and_then(|value| value.parse().ok())
                .unwrap_or(expected.methodology_version),
            methodology_fingerprint: checkpoint
                .details
                .get("response_methodology_fingerprint")
                .cloned()
                .unwrap_or_else(|| expected.methodology_fingerprint.clone()),
        };
    }
    expected.clone()
}

fn merge_order_balanced_runs(runs: Vec<ReportCheckpoint>) -> ReportCheckpoint {
    if runs.len() <= 1 {
        return runs
            .into_iter()
            .next()
            .expect("at least one checkpoint run is always collected");
    }
    if let Some(failed) = runs
        .iter()
        .find(|run| run.status != ReportCheckpointStatus::Measured)
    {
        return failed.clone();
    }
    let mut merged = runs[0].clone();
    merged.runner_duration_ns = runs
        .iter()
        .map(|run| run.runner_duration_ns.unwrap_or(0))
        .try_fold(0_u64, u64::checked_add);
    let mut notes = Vec::new();
    let metrics = merge_metric_runs(&runs, &mut notes);
    merged.metrics = metrics;
    merged.notes.extend(notes);
    merged
        .details
        .insert("order_balanced_passes".to_owned(), runs.len().to_string());
    merged
}

fn merge_metric_runs(runs: &[ReportCheckpoint], notes: &mut Vec<String>) -> Vec<MetricValue> {
    let mut ids = Vec::new();
    for run in runs {
        for metric in &run.metrics {
            if !ids.contains(&metric.definition.id) {
                ids.push(metric.definition.id.clone());
            }
        }
    }
    let mut merged_metrics = Vec::new();
    for id in ids {
        let values: Vec<&MetricValue> = runs
            .iter()
            .filter_map(|run| run.metrics.iter().find(|metric| metric.definition.id == id))
            .collect();
        if values.is_empty() {
            continue;
        }
        if values.len() != runs.len() {
            notes.push(format!(
                "order-balanced merge kept one pass for {id} because another pass omitted it"
            ));
            merged_metrics.push(values[0].clone());
            continue;
        }
        let first = values[0];
        if values
            .iter()
            .any(|value| value.definition != first.definition)
        {
            merged_metrics.push(first.clone());
            continue;
        }
        let aggregation = first.definition.comparability.aggregation;
        if aggregation == MetricAggregation::Single
            || first.definition.comparability.reliability == MetricReliability::Deterministic
        {
            let values_equal = values
                .iter()
                .all(|value| value.summary.value == first.summary.value);
            if !values_equal {
                notes.push(format!(
                    "deterministic or single-observation metric {id} differed between order-balanced passes; first pass retained"
                ));
            }
            merged_metrics.push(first.clone());
            continue;
        }
        let observations: Vec<f64> = if values.iter().all(|value| value.observations.is_some()) {
            values
                .iter()
                .flat_map(|value| value.observations.clone().unwrap_or_default())
                .collect()
        } else {
            values.iter().map(|value| value.summary.value).collect()
        };
        let Ok(summary) = MetricSummary::from_samples(&observations, aggregation) else {
            merged_metrics.push(first.clone());
            continue;
        };
        let Ok(mut value) = MetricValue::new(first.definition.clone(), summary) else {
            merged_metrics.push(first.clone());
            continue;
        };
        value = value.with_observations(observations.clone());
        if let Some(record) = merged_sampling_record(&values, &observations) {
            value = value.with_sampling(record);
        }
        merged_metrics.push(value);
    }
    merged_metrics
}

fn merged_sampling_record(
    values: &[&MetricValue],
    observations: &[f64],
) -> Option<AdaptiveSamplingRecord> {
    let records: Vec<&AdaptiveSamplingRecord> = values
        .iter()
        .map(|value| value.sampling.as_ref())
        .collect::<Option<Vec<_>>>()?;
    if records.is_empty() {
        return None;
    }
    let samples_taken = u32::try_from(observations.len()).ok()?;
    let stop_reason = if records
        .iter()
        .all(|record| record.stop_reason == AdaptiveStopReason::TargetReached)
    {
        AdaptiveStopReason::TargetReached
    } else if records
        .iter()
        .any(|record| record.stop_reason == AdaptiveStopReason::BudgetExhausted)
    {
        AdaptiveStopReason::BudgetExhausted
    } else {
        AdaptiveStopReason::MaxSamples
    };
    Some(AdaptiveSamplingRecord {
        min_samples: records.iter().map(|record| record.min_samples).sum(),
        max_samples: records.iter().map(|record| record.max_samples).sum(),
        samples_taken,
        relative_standard_error: relative_standard_error(observations),
        target_relative_standard_error: records[0].target_relative_standard_error,
        budget_ns: records.iter().map(|record| record.budget_ns).sum(),
        elapsed_ns: records.iter().map(|record| record.elapsed_ns).sum(),
        stop_reason,
    })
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
    pairwise: bool,
    selection: &BlbSelection,
    checkpoints: &[ReportCheckpoint],
) -> Vec<ReportComparison> {
    let mut comparisons = Vec::new();
    if pairwise && checkpoints.len() == 2 {
        comparisons.push(compare_checkpoints(
            &checkpoints[0],
            &checkpoints[1],
            ComparisonKind::Pairwise,
        ));
        return comparisons;
    }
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
