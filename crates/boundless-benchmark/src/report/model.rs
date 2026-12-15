use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};
use thiserror::Error;

use super::REPORT_SCHEMA_VERSION;
use super::markdown::{filename_timestamp, render_markdown};
use crate::environment::Environment;
use crate::external::{MEASUREMENT_METHODOLOGY_VERSION, ResultStatus};
use crate::measurement::TimerCalibration;
use crate::metadata::{BuildMetadata, SourceMetadata};
use crate::metric::{
    MetricComparison, MetricDefinition, MetricMode, MetricStatus, MetricUnit, MetricValue,
};
use crate::revision::format_utc;
use crate::settings::{BenchmarkParameters, WorkloadSettings};

/// Stable identity and human description of one benchmark.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BenchmarkIdentity {
    /// Cargo package containing the benchmark.
    pub crate_name: String,
    /// Name of the benchmark within the package.
    pub benchmark_name: String,
    /// Stable identifier used to match reports and definitions.
    pub benchmark_id: String,
    /// Version of the benchmark workload contract.
    pub benchmark_version: u32,
    /// Version of the benchmark implementation contract.
    pub implementation_version: u32,
    /// Path to the benchmark implementation source.
    pub implementation_path: String,
    /// Cargo executable target used to run the benchmark.
    pub target_name: String,
    /// Human readable benchmark title.
    pub title: String,
    /// Explanation of the workload and measurement scope.
    pub description: String,
}

/// Validity status for a saved benchmark result.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Validity {
    /// Whether the result is eligible for official history.
    pub valid: bool,
    /// Reasons the result was marked invalid.
    pub reasons: Vec<String>,
}

/// Provenance of the measurement toolkit that compiled and orchestrated the
/// benchmark. Kept separate from the subject code and benchmark implementation.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ToolkitMetadata {
    /// Cargo package name of the toolkit.
    pub name: String,
    /// Toolkit package version.
    pub version: String,
    /// Repository root recorded when the toolkit was compiled, if known.
    pub repository_root: Option<String>,
    /// Commit containing the toolkit source, if known.
    pub commit: Option<String>,
    /// Whether the toolkit source had uncommitted changes when compiled.
    pub dirty: bool,
    /// Content fingerprint of the toolkit sources and manifest.
    pub fingerprint: String,
    /// Measurement methodology version compiled into the toolkit.
    pub methodology_version: u32,
    /// Fingerprint of the methodology constants and sampling policy.
    pub methodology_fingerprint: String,
}

impl ToolkitMetadata {
    /// Capture the provenance compiled into this toolkit executable.
    pub fn current() -> Self {
        let commit = option_env!("BOUNDLESS_BENCHMARK_GIT_COMMIT")
            .map(str::trim)
            .filter(|value| !value.is_empty() && *value != "unknown")
            .map(str::to_owned);
        let repository_root = option_env!("BOUNDLESS_BENCHMARK_GIT_ROOT")
            .map(str::trim)
            .filter(|value| !value.is_empty() && *value != "unknown")
            .map(str::to_owned);
        Self {
            name: env!("CARGO_PKG_NAME").to_owned(),
            version: env!("CARGO_PKG_VERSION").to_owned(),
            repository_root,
            commit,
            dirty: option_env!("BOUNDLESS_BENCHMARK_GIT_DIRTY") == Some("true"),
            fingerprint: nonempty_build_value(option_env!(
                "BOUNDLESS_BENCHMARK_TOOLKIT_FINGERPRINT"
            )),
            methodology_version: MEASUREMENT_METHODOLOGY_VERSION,
            methodology_fingerprint: super::methodology_fingerprint(),
        }
    }
}

fn nonempty_build_value(value: Option<&str>) -> String {
    value
        .map(str::trim)
        .filter(|value| !value.is_empty())
        .unwrap_or("unavailable")
        .to_owned()
}

impl Validity {
    /// Create a valid report status with no invalidation reasons.
    pub fn valid() -> Self {
        Self {
            valid: true,
            reasons: Vec::new(),
        }
    }
    /// Create an invalid status with the supplied reason.
    pub fn invalid(reason: impl Into<String>) -> Self {
        Self {
            valid: false,
            reasons: vec![reason.into()],
        }
    }
    /// Mark the report invalid and record the reason once.
    pub fn invalidate(&mut self, reason: impl Into<String>) {
        self.valid = false;
        let reason = reason.into();
        if !self.reasons.contains(&reason) {
            self.reasons.push(reason);
        }
    }
}

/// Execution outcome of one checkpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ReportCheckpointStatus {
    /// The checkpoint completed measurement successfully.
    Measured,
    /// Execution or another required step failed.
    Failed,
    /// The selected revision lacks the required subject.
    Unsupported,
    /// The current benchmark cannot compile against the revision.
    Incompatible,
}

impl ReportCheckpointStatus {
    /// Return the stable textual label used in reports.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Measured => "measured",
            Self::Failed => "failed",
            Self::Unsupported => "unsupported",
            Self::Incompatible => "incompatible",
        }
    }
}

/// Coarse error category for a checkpoint or report.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ErrorKind {
    /// The selected subject is unavailable at this revision.
    Unsupported,
    /// The historical API is incompatible with the current benchmark.
    Incompatible,
    /// The build failed before the benchmark could run.
    Build,
    /// The compiler rejected the benchmark or subject source.
    Compilation,
    /// The process exceeded its time limit.
    Timeout,
    /// The benchmark process terminated unexpectedly.
    Crash,
    /// The runner and benchmark exchanged an invalid message.
    Protocol,
    /// The workload failed a correctness check.
    Correctness,
    /// The benchmark request was invalid or unsupported.
    Request,
    /// A runner or system operation failed.
    Infrastructure,
    /// Required results were not produced.
    Incomplete,
    /// The returned result failed validation.
    InvalidResult,
}

impl ErrorKind {
    /// Return the stable textual label used in reports.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Unsupported => "unsupported",
            Self::Incompatible => "incompatible",
            Self::Build => "build",
            Self::Compilation => "compilation",
            Self::Timeout => "timeout",
            Self::Crash => "crash",
            Self::Protocol => "protocol",
            Self::Correctness => "correctness",
            Self::Request => "request",
            Self::Infrastructure => "infrastructure",
            Self::Incomplete => "incomplete",
            Self::InvalidResult => "invalid_result",
        }
    }
}

/// Structured checkpoint failure description.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CheckpointError {
    /// Category of failure for programmatic handling.
    pub kind: ErrorKind,
    /// Human readable explanation of the failure.
    pub message: String,
    /// Optional additional output, such as compiler diagnostics.
    #[serde(default)]
    pub diagnostics: Option<String>,
}

impl CheckpointError {
    /// Construct a value from the supplied fields.
    pub fn new(kind: ErrorKind, message: impl Into<String>) -> Self {
        Self {
            kind,
            message: message.into(),
            diagnostics: None,
        }
    }
    /// Attach optional diagnostic output to the failure.
    pub fn with_diagnostics(mut self, diagnostics: Option<String>) -> Self {
        self.diagnostics = diagnostics;
        self
    }
}

/// One measured or skipped historical checkpoint.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReportCheckpoint {
    /// Unique checkpoint label within this report.
    pub name: String,
    /// Git selector requested for this checkpoint.
    pub git_reference: String,
    /// Full resolved commit identifier, if available.
    pub resolved_commit: Option<String>,
    /// Optional description from the checkpoint definition.
    pub description: Option<String>,
    /// Runner outcome for this checkpoint.
    pub status: ReportCheckpointStatus,
    /// Status returned by the benchmark, when available.
    pub benchmark_status: Option<ResultStatus>,
    /// Whether the measured source snapshot was clean.
    pub source_clean: bool,
    /// Paths contributing to a dirty source snapshot.
    pub source_dirty_paths: Vec<String>,
    /// Build settings for the checkpoint executable, if available.
    pub build: Option<BuildMetadata>,
    /// Timer calibration recorded by the benchmark, if available.
    pub calibration: Option<TimerCalibration>,
    /// Process wall time observed by the runner, in nanoseconds.
    pub runner_duration_ns: Option<u64>,
    /// Time spent building the checkpoint, in nanoseconds.
    pub build_duration_ns: Option<u64>,
    /// Process exit code, if one was obtained.
    pub process_exit_code: Option<i32>,
    /// Validated metric observations recorded for this checkpoint.
    pub metrics: Vec<MetricValue>,
    /// Human readable workload or execution notes.
    pub notes: Vec<String>,
    /// Additional workload details keyed by name.
    pub details: BTreeMap<String, String>,
    /// Failure information for an unsuccessful checkpoint.
    pub error: Option<CheckpointError>,
}

impl ReportCheckpoint {
    /// Return whether measurement completed and the benchmark passed.
    pub fn measured(&self) -> bool {
        self.status == ReportCheckpointStatus::Measured
            && self.benchmark_status == Some(ResultStatus::Passed)
    }
}

/// Scope of a comparison stored in a report.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ComparisonKind {
    /// Compare a checkpoint with the preceding checkpoint.
    Previous,
    /// Compare a checkpoint with the first checkpoint.
    FirstBaseline,
    /// Compare an explicitly selected pair of revisions.
    Pairwise,
    /// Compare results associated with a replay.
    Replay,
}

impl ComparisonKind {
    /// Return the stable textual label used in reports.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Previous => "versus_previous",
            Self::FirstBaseline => "versus_first",
            Self::Pairwise => "pairwise",
            Self::Replay => "replay",
        }
    }
}

/// Deterministic counts of metric comparison outcomes.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ComparisonSummary {
    /// Number of metrics classified as improved.
    pub improved: usize,
    /// Number of metrics classified as regressed.
    pub regressed: usize,
    /// Number of metrics within tolerance.
    pub unchanged: usize,
    /// Number of metrics with insufficient evidence of change.
    pub inconclusive: usize,
    /// Number of metrics with incompatible definitions.
    pub not_comparable: usize,
    /// Number of metrics missing an observation.
    pub unavailable: usize,
    /// Number of metrics reported without performance polarity.
    pub informational: usize,
}

impl ComparisonSummary {
    /// Count each metric classification in the supplied comparisons.
    pub fn from_metrics(metrics: &[MetricComparison]) -> Self {
        let mut summary = Self::default();
        for metric in metrics {
            match metric.status {
                MetricStatus::Improved => summary.improved += 1,
                MetricStatus::Regressed => summary.regressed += 1,
                MetricStatus::Unchanged => summary.unchanged += 1,
                MetricStatus::Inconclusive => summary.inconclusive += 1,
                MetricStatus::NotComparable => summary.not_comparable += 1,
                MetricStatus::Unavailable => summary.unavailable += 1,
                MetricStatus::Informational => summary.informational += 1,
            }
        }
        summary
    }
}

/// Overall status derived deterministically from metric counts.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OverallComparisonStatus {
    /// At least one metric improved and none regressed.
    Improved,
    /// At least one metric regressed and none improved.
    Regressed,
    /// Some metrics improved and others regressed.
    Mixed,
    /// No metric showed a classified performance change.
    Unchanged,
    /// Available evidence does not establish a change.
    Inconclusive,
    /// Metric or build compatibility requirements were not met.
    NotComparable,
    /// A required checkpoint did not complete successfully.
    Failed,
}

impl OverallComparisonStatus {
    /// Return the stable textual label used in reports.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Improved => "improved",
            Self::Regressed => "regressed",
            Self::Mixed => "mixed",
            Self::Unchanged => "unchanged",
            Self::Inconclusive => "inconclusive",
            Self::NotComparable => "not_comparable",
            Self::Failed => "failed",
        }
    }
}

/// One computed comparison between two checkpoints.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReportComparison {
    /// Name of the reference checkpoint.
    pub baseline_checkpoint: String,
    /// Resolved reference commit, when known.
    pub baseline_commit: Option<String>,
    /// Name of the checkpoint compared with the reference.
    pub candidate_checkpoint: String,
    /// Resolved candidate commit, when known.
    pub candidate_commit: Option<String>,
    /// Selection rule used to choose the checkpoint pair.
    pub kind: ComparisonKind,
    /// Whether the checkpoints permit comparison.
    pub comparable: bool,
    /// Aggregate classification of the metric results.
    pub status: OverallComparisonStatus,
    /// Counts of metric classifications.
    pub summary: ComparisonSummary,
    /// Individual metric comparisons and their evidence.
    pub metrics: Vec<MetricComparison>,
    /// Reason the checkpoint comparison could not be made.
    pub error: Option<String>,
}

/// Metric tolerance entry persisted in the report.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ToleranceRecord {
    /// Identifier of the metric governed by this tolerance.
    pub metric_id: String,
    /// Unit used for the absolute tolerance.
    pub unit: MetricUnit,
    /// Relative, absolute and noise thresholds for this metric.
    pub tolerance: crate::metric::MetricTolerance,
}

/// Execution metadata for identifying and comparing the run.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ExecutionMetadata {
    /// UTC timestamp when the run started.
    pub started_at: String,
    /// UTC timestamp when the run finished.
    pub finished_at: String,
    /// User or runner supplied environment label.
    pub environment_id: String,
    /// Observed machine and operating system information.
    pub environment: Environment,
    /// Name of the measurement configuration profile.
    pub profile: String,
    /// Effective warmup, sampling and repetition settings.
    pub settings: WorkloadSettings,
    /// Effective workload parameters.
    pub parameters: BenchmarkParameters,
    /// Measurement modes requested for this run.
    pub modes: Vec<MetricMode>,
    /// Whether runner processes were executed sequentially.
    pub sequential: bool,
    /// Number of benchmark runner processes launched.
    pub runner_processes: u32,
    /// Checkpoint execution order, recorded to expose potential order bias.
    #[serde(default)]
    pub checkpoint_order: Vec<String>,
    /// Whether two-checkpoint comparisons alternated execution order.
    #[serde(default)]
    pub order_balanced: bool,
}

/// Shared measurement methodology recorded with every report.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MethodologyMetadata {
    /// Version of the benchmark toolkit producing the report.
    pub toolkit_version: String,
    /// Version of the runner communication protocol.
    pub protocol_version: u32,
    /// Version of the measurement methodology.
    pub methodology_version: u32,
    /// Description of the clock and timing boundary.
    pub timer: String,
    /// Policy for warmup, sampling and aggregation.
    pub sample_policy: String,
    /// Percentile calculation and sample count gates.
    pub percentile_policy: String,
    /// Allocation instrumentation and isolation policy.
    pub allocation_policy: String,
    /// Requirements for comparing measurements.
    pub comparability_policy: String,
    /// Optional timer calibration measurements.
    pub calibration: Option<TimerCalibration>,
    /// Central adaptive timing sampling and reliability policy.
    #[serde(default)]
    pub adaptive_sampling_policy: String,
}

/// Replay instructions and original configuration stored with a report.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReplayMetadata {
    /// Command template for replaying the saved report.
    pub command: String,
    /// Identity of the benchmark to restore.
    pub benchmark: BenchmarkIdentity,
    /// Original checkpoint selectors and resolved commits.
    pub checkpoints: Vec<ReplayCheckpoint>,
    /// Commit containing the benchmark implementation, if known.
    pub implementation_commit: Option<String>,
    /// Path of the benchmark definition relative to the implementation root.
    #[serde(default)]
    pub definition_path: Option<String>,
    /// Commit containing the measurement toolkit, if known.
    #[serde(default)]
    pub toolkit_commit: Option<String>,
    /// Content fingerprint of the measurement toolkit, if known.
    #[serde(default)]
    pub toolkit_fingerprint: Option<String>,
    /// Fingerprint of the original implementation source.
    pub implementation_fingerprint: String,
    /// Toolkit-independent fingerprint of the definition and workload source.
    #[serde(default)]
    pub workload_fingerprint: String,
    /// Whether the implementation had uncommitted changes.
    pub implementation_dirty: bool,
    /// Measurement methodology required for replay.
    pub methodology_version: u32,
    /// Original workload parameters.
    pub parameters: BenchmarkParameters,
    /// Original effective measurement settings.
    pub settings: WorkloadSettings,
    /// Process timeout in milliseconds.
    #[serde(default = "default_replay_timeout_ms")]
    pub timeout_ms: u64,
    /// Original measurement modes.
    pub modes: Vec<MetricMode>,
    /// Original environment label.
    pub environment_id: String,
    /// Recorded Rust compiler version, if known.
    pub rustc_version: Option<String>,
    /// Recorded compiler host triple, if known.
    pub rustc_host: Option<String>,
    /// Recorded Cargo version, if known.
    pub cargo_version: Option<String>,
    /// Compilation target triple, if known.
    pub target_triple: Option<String>,
    /// Cargo profile used to build the executable.
    pub cargo_profile: String,
    /// Recorded compiler optimization level, if known.
    #[serde(default)]
    pub optimization_level: Option<String>,
    /// Recorded debug information setting, if known.
    #[serde(default)]
    pub debug_info: Option<String>,
    /// Whether debug assertions were enabled, if known.
    #[serde(default)]
    pub debug_assertions: Option<bool>,
    /// Recorded link time optimization setting, if known.
    #[serde(default)]
    pub lto: Option<String>,
    /// Recorded number of code generation units, if known.
    #[serde(default)]
    pub codegen_units: Option<u64>,
    /// Recorded panic strategy, if known.
    #[serde(default)]
    pub panic_strategy: Option<String>,
    /// Recorded compiler target features, if known.
    #[serde(default)]
    pub target_features: Option<String>,
    /// Fingerprint of Cargo configuration inputs, if known.
    #[serde(default)]
    pub cargo_config_fingerprint: Option<String>,
    /// Cargo features enabled for the build.
    pub features: Vec<String>,
    /// Recorded Rust compiler flags, if present.
    pub rustflags: Option<String>,
    /// Identifier of the original report when this is a replay.
    #[serde(default)]
    pub replay_of_report: Option<String>,
    /// Assessment of differences found during replay.
    #[serde(default)]
    pub reproducibility: Option<ReplayReproducibility>,
}

fn default_replay_timeout_ms() -> u64 {
    600_000
}

/// Status of an attempted replay of a saved report.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ReplayStatus {
    /// Recorded software configuration was restored and the environment is compatible.
    Restored,
    /// Software configuration was restored but the environment differs.
    EnvironmentDiffers,
    /// Replay permits or records a difference from the original configuration.
    PartiallyRestored,
    /// A required part of the original configuration cannot be restored.
    NotReproducible,
}

impl ReplayStatus {
    /// Return the stable textual label used in reports.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Restored => "configuration_restored",
            Self::EnvironmentDiffers => "environment_differs",
            Self::PartiallyRestored => "partially_restored",
            Self::NotReproducible => "not_reproducible",
        }
    }
}

/// Structured replay assessment carried by a replay report.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReplayReproducibility {
    /// Outcome of the replay configuration assessment.
    pub status: ReplayStatus,
    /// Path or identifier of the report being replayed.
    pub original_report: String,
    /// Implementation fingerprint recorded in the original report.
    pub original_implementation_fingerprint: String,
    /// Fingerprint of the available implementation, if known.
    pub current_implementation_fingerprint: Option<String>,
    /// Explanations of restored, changed or unavailable settings.
    pub reasons: Vec<String>,
    /// Observed differences from the original execution environment.
    pub environment_mismatches: Vec<String>,
    /// Advisory environment observations that may affect timing comparisons.
    #[serde(default)]
    pub environment_warnings: Vec<String>,
}

/// One checkpoint identifier recorded in replay metadata.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReplayCheckpoint {
    /// Checkpoint label to preserve in the replay.
    pub name: String,
    /// Original Git selector for the checkpoint.
    pub git_reference: String,
    /// Full commit identifier to restore, if recorded.
    pub resolved_commit: Option<String>,
}

/// Structured report error entry (derived from checkpoint errors).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ReportError {
    /// Checkpoint name associated with the error, if applicable.
    pub checkpoint: Option<String>,
    /// Structured category of the failure.
    pub kind: ErrorKind,
    /// Human readable explanation of the failure.
    pub message: String,
    /// Optional detailed output associated with the failure.
    #[serde(default)]
    pub diagnostics: Option<String>,
}

/// Complete standardized report. Both JSON and Markdown are generated from it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BenchmarkReport {
    /// Version of the serialized report schema.
    pub schema_version: u32,
    /// Identifier for this report instance.
    pub report_id: String,
    /// UTC timestamp used for report identification and filenames.
    pub created_at: String,
    /// Identity and description of the benchmark.
    pub benchmark: BenchmarkIdentity,
    /// Whether the report is eligible for official history and why.
    pub validity: Validity,
    /// Source revisions, fingerprints and cleanliness information.
    pub source: SourceMetadata,
    /// Measurement toolkit provenance, kept separate from all measured code.
    #[serde(default)]
    pub toolkit: Option<ToolkitMetadata>,
    /// Build configuration of the benchmark executable.
    pub build: BuildMetadata,
    /// Effective run settings and observed environment.
    pub execution: ExecutionMetadata,
    /// Measurement policies and timer calibration.
    pub methodology: MethodologyMetadata,
    /// Results in the selected checkpoint order.
    pub checkpoints: Vec<ReportCheckpoint>,
    /// Canonical metric declarations collected from checkpoints.
    pub metric_definitions: Vec<MetricDefinition>,
    /// Precomputed comparisons between checkpoint pairs.
    pub comparisons: Vec<ReportComparison>,
    /// Persisted tolerance settings for each metric.
    pub tolerances: Vec<ToleranceRecord>,
    /// Structured errors collected from checkpoints.
    pub errors: Vec<ReportError>,
    /// Configuration and instructions for reproducing this run.
    pub replay: ReplayMetadata,
}

impl BenchmarkReport {
    /// Validate schema, identities, checkpoint data, definitions, and errors.
    pub fn validate(&self) -> Result<(), ReportFormatError> {
        if self.schema_version == 0 || self.schema_version > REPORT_SCHEMA_VERSION {
            return Err(ReportFormatError::new(format!(
                "unsupported report schema {}",
                self.schema_version
            )));
        }
        if self.schema_version >= 2 && self.toolkit.is_none() {
            return Err(ReportFormatError::new(
                "schema 2 reports require toolkit provenance",
            ));
        }
        if self.report_id.is_empty()
            || self.benchmark.benchmark_id.is_empty()
            || self.benchmark.benchmark_version == 0
            || self.benchmark.implementation_version == 0
            || self.benchmark.title.trim().is_empty()
        {
            return Err(ReportFormatError::new("report identity is incomplete"));
        }
        if self.checkpoints.is_empty() {
            return Err(ReportFormatError::new("report has no checkpoints"));
        }
        if !self.validity.valid && self.validity.reasons.is_empty() {
            return Err(ReportFormatError::new(
                "invalid report requires at least one reason",
            ));
        }
        let mut checkpoint_names = BTreeSet::new();
        let mut metric_ids = BTreeSet::new();
        for checkpoint in &self.checkpoints {
            if checkpoint.name.is_empty() {
                return Err(ReportFormatError::new("checkpoint name must not be empty"));
            }
            if !checkpoint_names.insert(checkpoint.name.clone()) {
                return Err(ReportFormatError::new(format!(
                    "duplicate checkpoint name {}",
                    checkpoint.name
                )));
            }
            match checkpoint.status {
                ReportCheckpointStatus::Measured => {
                    if checkpoint.benchmark_status != Some(ResultStatus::Passed)
                        || checkpoint.error.is_some()
                    {
                        return Err(ReportFormatError::new(format!(
                            "measured checkpoint {} must have passed without error",
                            checkpoint.name
                        )));
                    }
                }
                _ => {
                    if checkpoint.error.is_none() {
                        return Err(ReportFormatError::new(format!(
                            "failed checkpoint {} must include an error",
                            checkpoint.name
                        )));
                    }
                }
            }
            let mut ids = BTreeSet::new();
            for metric in &checkpoint.metrics {
                metric.validate().map_err(|error| {
                    ReportFormatError::new(format!("{}: {error}", checkpoint.name))
                })?;
                if !ids.insert(metric.definition.id.clone()) {
                    return Err(ReportFormatError::new(format!(
                        "{}: duplicate metric {}",
                        checkpoint.name, metric.definition.id
                    )));
                }
                metric_ids.insert(metric.definition.id.clone());
            }
        }
        for metric in &self.metric_definitions {
            metric
                .validate()
                .map_err(|error| ReportFormatError::new(error.to_string()))?;
            if !metric_ids.contains(&metric.id) {
                return Err(ReportFormatError::new(format!(
                    "metric definition {} has no observed values",
                    metric.id
                )));
            }
        }
        for comparison in &self.comparisons {
            if !checkpoint_names.contains(&comparison.baseline_checkpoint)
                || !checkpoint_names.contains(&comparison.candidate_checkpoint)
            {
                return Err(ReportFormatError::new(
                    "comparison references an unknown checkpoint",
                ));
            }
        }
        Ok(())
    }

    /// Serialize validated report JSON.
    pub fn to_json_pretty(&self) -> Result<String, ReportFormatError> {
        self.validate()?;
        serde_json::to_string_pretty(self)
            .map_err(|error| ReportFormatError::new(error.to_string()))
    }

    /// Parse and validate report JSON.
    pub fn from_json_str(text: &str) -> Result<Self, ReportFormatError> {
        let report: Self = serde_json::from_str(text)
            .map_err(|error| ReportFormatError::new(format!("invalid report JSON: {error}")))?;
        report.validate()?;
        Ok(report)
    }

    /// Derive canonical metric definitions and tolerances from checkpoint data.
    pub fn canonical_metric_metadata(
        checkpoints: &[ReportCheckpoint],
    ) -> (Vec<MetricDefinition>, Vec<ToleranceRecord>) {
        let mut definitions: Vec<MetricDefinition> = Vec::new();
        let mut seen = BTreeSet::new();
        let mut tolerances = Vec::new();
        for checkpoint in checkpoints {
            for metric in &checkpoint.metrics {
                let id = metric.definition.id.clone();
                if seen.insert(id.clone()) {
                    tolerances.push(ToleranceRecord {
                        metric_id: id,
                        unit: metric.definition.unit.clone(),
                        tolerance: metric.definition.tolerance,
                    });
                    definitions.push(metric.definition.clone());
                }
            }
        }
        (definitions, tolerances)
    }

    /// Derive report errors from checkpoint failures.
    pub fn errors_from_checkpoints(checkpoints: &[ReportCheckpoint]) -> Vec<ReportError> {
        checkpoints
            .iter()
            .filter_map(|checkpoint| {
                checkpoint.error.as_ref().map(|error| ReportError {
                    checkpoint: Some(checkpoint.name.clone()),
                    kind: error.kind,
                    message: error.message.clone(),
                    diagnostics: error.diagnostics.clone(),
                })
            })
            .collect()
    }

    /// Render deterministic Markdown from this structured report.
    pub fn render_markdown(&self) -> String {
        render_markdown(self)
    }

    /// Default report file base; `.invalid` is inserted for invalid results.
    pub fn file_base_name(&self) -> String {
        let timestamp = filename_timestamp(&self.created_at);
        if self.validity.valid {
            timestamp
        } else {
            format!("{timestamp}.invalid")
        }
    }
}

/// Build the stable default replay command for one benchmark report path.
pub fn replay_command(benchmark: &BenchmarkIdentity) -> String {
    format!(
        "boundless-benchmark replay <report-json-path> --crate {} --benchmark {}",
        benchmark.crate_name, benchmark.benchmark_name
    )
}

/// Construct metadata for the current report time.
pub fn report_id(
    benchmark_id: &str,
    implementation_fingerprint: &str,
    now: std::time::SystemTime,
) -> String {
    format!(
        "{}-{}-{}",
        format_utc(now).replace([':', '-'], ""),
        benchmark_id.replace([':', '/'], "-"),
        &implementation_fingerprint[..implementation_fingerprint.len().min(12)]
    )
}

/// Report rendering/form model error.
#[derive(Clone, Debug, Error, PartialEq)]
#[error("{message}")]
pub struct ReportFormatError {
    /// Explanation of the report format or validation failure.
    pub message: String,
}

impl ReportFormatError {
    /// Construct a value from the supplied fields.
    pub fn new(message: impl Into<String>) -> Self {
        Self {
            message: message.into(),
        }
    }
}

/// Sanity-check methodology version constant is surfaced in markdown source.
pub fn methodology_version() -> u32 {
    MEASUREMENT_METHODOLOGY_VERSION
}
