//! Canonical, versioned historical benchmark result schema.

use std::collections::BTreeSet;

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::build::BuildProvenance;
use crate::config::{BenchmarkConfig, MeasurementMode, PolicyMode};
use crate::definition::ResolvedMeasurement;
use crate::environment::Environment;
use crate::measurement::TimerCalibration;
use crate::measurement::allocations::AllocationCounters;
use crate::measurement::throughput::ThroughputMeasurement;
use crate::registry::{BenchmarkParameters, MEASUREMENT_IMPLEMENTATION_VERSION, WorkloadDetails};
use crate::revision::Revision;
use crate::statistics::{BudgetSummary, LatencyStatistics};

/// Supported canonical result schema version.
pub const SCHEMA_VERSION: u32 = 1;

/// Whether one measurement workload passed correctness verification.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ResultStatus {
    Passed,
    Failed,
}

/// Outcome of executing one historical checkpoint.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CheckpointStatus {
    Measured,
    Unsupported,
    Failed,
}

/// Global execution configuration recorded with the run.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RunConfiguration {
    pub profile: String,
    pub default_modes: Vec<MeasurementMode>,
    pub warmup_operations: u64,
    pub iterations: u64,
    pub repetitions: u32,
    pub batch_size: u64,
    pub seed: u64,
    pub logical_tick_ns: u64,
    pub execution_budget_ns: u64,
    pub max_workload_duration_ns: u64,
    pub filters: Vec<String>,
    pub policy_mode: PolicyMode,
}

impl From<&BenchmarkConfig> for RunConfiguration {
    fn from(config: &BenchmarkConfig) -> Self {
        Self {
            profile: config.profile.as_str().to_owned(),
            default_modes: config.modes.clone(),
            warmup_operations: config.warmup_operations,
            iterations: config.iterations,
            repetitions: config.repetitions,
            batch_size: config.batch_size,
            seed: config.seed,
            logical_tick_ns: config.logical_tick_ns,
            execution_budget_ns: config.execution_budget_ns,
            max_workload_duration_ns: config.max_workload_duration_ns,
            filters: config.filters.clone(),
            policy_mode: config.policy.mode,
        }
    }
}

/// Aggregate throughput for all measured repetitions.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ThroughputSummary {
    pub total_operations: u64,
    pub total_duration_ns: u64,
    pub operations_per_second: f64,
    pub mean_ns_per_operation: f64,
    pub simulated_motion_ns: Option<u64>,
    pub realtime_ratio: Option<f64>,
}

/// Allocation activity and per-operation maxima.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AllocationSummary {
    pub measurement_operations: u64,
    pub allocation_count: u64,
    pub zero_initialized_count: u64,
    pub reallocation_count: u64,
    pub deallocation_count: u64,
    pub allocated_bytes: u64,
    pub reallocated_bytes: u64,
    pub deallocated_bytes: u64,
    pub net_requested_bytes: i64,
    pub max_allocations_per_operation: u64,
    pub max_bytes_per_operation: u64,
}

impl AllocationSummary {
    /**
     * Assemble an aggregate summary from counters and per-operation maxima.
     */
    pub fn from_parts(
        measurement_operations: u64,
        counters: AllocationCounters,
        max_allocations_per_operation: u64,
        max_bytes_per_operation: u64,
    ) -> Self {
        Self {
            measurement_operations,
            allocation_count: counters.allocation_count,
            zero_initialized_count: counters.zero_initialized_count,
            reallocation_count: counters.reallocation_count,
            deallocation_count: counters.deallocation_count,
            allocated_bytes: counters.allocated_bytes,
            reallocated_bytes: counters.reallocated_bytes,
            deallocated_bytes: counters.deallocated_bytes,
            net_requested_bytes: counters.net_requested_bytes(),
            max_allocations_per_operation,
            max_bytes_per_operation,
        }
    }

    /**
     * Return average allocations per measured operation.
     */
    pub fn allocations_per_operation(&self) -> f64 {
        self.allocation_count as f64 / self.measurement_operations.max(1) as f64
    }

    /**
     * Return average requested bytes per measured operation.
     */
    pub fn bytes_per_operation(&self) -> f64 {
        (self.allocated_bytes + self.reallocated_bytes) as f64
            / self.measurement_operations.max(1) as f64
    }
}

/// One repetition of one measurement mode.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case", deny_unknown_fields)]
pub enum RepetitionRecord {
    Latency {
        repetition: u32,
        warmup_operations: u64,
        measured_operations: u64,
        statistics: LatencyStatistics,
    },
    Throughput {
        repetition: u32,
        warmup_operations: u64,
        measurement: ThroughputMeasurement,
        simulated_motion_ns: Option<u64>,
    },
    Allocations {
        repetition: u32,
        warmup_operations: u64,
        summary: AllocationSummary,
    },
}

/// One measured workload execution inside a worker.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BenchmarkResult {
    pub workload_id: String,
    pub workload_version: u32,
    pub category: String,
    pub name: String,
    pub parameters: BenchmarkParameters,
    pub measurement_implementation_version: u32,
    pub status: ResultStatus,
    pub error: Option<String>,
    pub latency: Option<LatencyStatistics>,
    pub throughput: Option<ThroughputSummary>,
    pub allocations: Option<AllocationSummary>,
    pub budget: Option<BudgetSummary>,
    pub repetitions: Vec<RepetitionRecord>,
    pub workload: Option<WorkloadDetails>,
}

impl BenchmarkResult {
    /**
     * Return the identity key for matching a measurement to a definition.
     */
    pub fn identity_key(&self) -> String {
        format!(
            "{}@{}|{}",
            self.workload_id,
            self.workload_version,
            self.parameters.canonical_json()
        )
    }

    /**
     * Return average allocations per operation when measured.
     */
    pub fn allocations_per_operation(&self) -> Option<f64> {
        self.allocations
            .as_ref()
            .map(AllocationSummary::allocations_per_operation)
    }

    /**
     * Return average requested bytes per operation when measured.
     */
    pub fn bytes_per_operation(&self) -> Option<f64> {
        self.allocations
            .as_ref()
            .map(AllocationSummary::bytes_per_operation)
    }

    /**
     * Validate metrics and repetition counts.
     */
    pub fn validate(&self) -> Result<(), ResultError> {
        if self.workload_id.is_empty() || self.workload_version == 0 {
            return Err(ResultError::InvalidBenchmark(
                "missing workload identity".to_owned(),
            ));
        }
        self.parameters.validate().map_err(|error| {
            ResultError::InvalidBenchmark(format!("{}: {error}", self.workload_id))
        })?;
        if self.measurement_implementation_version == 0 {
            return Err(ResultError::InvalidBenchmark(
                "measurement implementation version must be positive".to_owned(),
            ));
        }
        match (&self.status, &self.error) {
            (ResultStatus::Failed, None) => {
                return Err(ResultError::InvalidBenchmark(format!(
                    "{} failed without an error message",
                    self.workload_id
                )));
            }
            (ResultStatus::Passed, Some(_)) => {
                return Err(ResultError::InvalidBenchmark(format!(
                    "{} passed with an error message",
                    self.workload_id
                )));
            }
            _ => {}
        }
        if let Some(latency) = &self.latency {
            validate_latency(latency, &self.workload_id)?;
        }
        if let Some(throughput) = &self.throughput {
            validate_throughput(throughput, &self.workload_id)?;
        }
        if let Some(allocations) = &self.allocations {
            validate_allocations(allocations, &self.workload_id)?;
        }
        if let (Some(budget), Some(latency)) = (&self.budget, &self.latency) {
            validate_budget(budget, latency, &self.workload_id)?;
        }
        if let Some(workload) = &self.workload
            && workload
                .final_position
                .as_ref()
                .is_some_and(|position| position.iter().any(|coordinate| !coordinate.is_finite()))
        {
            return Err(ResultError::InvalidBenchmark(format!(
                "{} has a nonfinite final position",
                self.workload_id
            )));
        }
        self.validate_repetitions()
    }

    fn validate_repetitions(&self) -> Result<(), ResultError> {
        let mut latency_samples = 0u64;
        let mut latency_repetitions = 0u32;
        let mut throughput_operations = 0u64;
        let mut throughput_duration = 0u64;
        let mut throughput_repetitions = 0u32;
        let mut allocation_operations = 0u64;
        let mut allocation_repetitions = 0u32;
        for repetition in &self.repetitions {
            match repetition {
                RepetitionRecord::Latency {
                    repetition,
                    measured_operations,
                    statistics,
                    ..
                } => {
                    latency_repetitions += 1;
                    if *measured_operations == 0 || statistics.sample_count != *measured_operations
                    {
                        return Err(ResultError::InconsistentCounts(format!(
                            "{} latency repetition {repetition} counts disagree",
                            self.workload_id
                        )));
                    }
                    latency_samples = latency_samples.saturating_add(*measured_operations);
                }
                RepetitionRecord::Throughput {
                    measurement,
                    repetition,
                    ..
                } => {
                    throughput_repetitions += 1;
                    if measurement.operations == 0 || measurement.duration_ns == 0 {
                        return Err(ResultError::InconsistentCounts(format!(
                            "{} throughput repetition {repetition} has no work",
                            self.workload_id
                        )));
                    }
                    throughput_operations =
                        throughput_operations.saturating_add(measurement.operations);
                    throughput_duration =
                        throughput_duration.saturating_add(measurement.duration_ns);
                }
                RepetitionRecord::Allocations {
                    summary,
                    repetition,
                    ..
                } => {
                    allocation_repetitions += 1;
                    if summary.measurement_operations == 0 {
                        return Err(ResultError::InconsistentCounts(format!(
                            "{} allocation repetition {repetition} has no work",
                            self.workload_id
                        )));
                    }
                    allocation_operations =
                        allocation_operations.saturating_add(summary.measurement_operations);
                }
            }
        }
        if let Some(latency) = &self.latency
            && (latency_repetitions == 0 || latency.sample_count != latency_samples)
        {
            return Err(ResultError::InconsistentCounts(format!(
                "{} latency aggregate does not match repetitions",
                self.workload_id
            )));
        }
        if let Some(throughput) = &self.throughput
            && (throughput_repetitions == 0
                || throughput.total_operations != throughput_operations
                || throughput.total_duration_ns != throughput_duration)
        {
            return Err(ResultError::InconsistentCounts(format!(
                "{} throughput aggregate does not match repetitions",
                self.workload_id
            )));
        }
        if let Some(allocations) = &self.allocations
            && (allocation_repetitions == 0
                || allocations.measurement_operations != allocation_operations)
        {
            return Err(ResultError::InconsistentCounts(format!(
                "{} allocation aggregate does not match repetitions",
                self.workload_id
            )));
        }
        Ok(())
    }
}

/// One historical checkpoint row for one definition.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CheckpointResult {
    pub name: String,
    pub git_reference: String,
    pub resolved_commit: Option<String>,
    pub annotation: Option<String>,
    pub comment: Option<String>,
    pub status: CheckpointStatus,
    pub provenance: Option<BuildProvenance>,
    pub measurement: Option<BenchmarkResult>,
    pub error: Option<String>,
}

impl CheckpointResult {
    /**
     * Validate status, provenance, measurement, and error consistency.
     */
    pub fn validate(&self) -> Result<(), ResultError> {
        if self.name.is_empty() || self.git_reference.is_empty() {
            return Err(ResultError::InvalidCheckpoint(
                "checkpoint name and Git reference are required".to_owned(),
            ));
        }
        match self.status {
            CheckpointStatus::Measured => {
                let measurement = self.measurement.as_ref().ok_or_else(|| {
                    ResultError::InvalidCheckpoint(format!(
                        "checkpoint {} is measured without a measurement",
                        self.name
                    ))
                })?;
                if self.error.is_some() {
                    return Err(ResultError::InvalidCheckpoint(format!(
                        "checkpoint {} is measured with an error",
                        self.name
                    )));
                }
                if self.provenance.is_none() {
                    return Err(ResultError::InvalidCheckpoint(format!(
                        "checkpoint {} is measured without build provenance",
                        self.name
                    )));
                }
                measurement.validate()?;
            }
            CheckpointStatus::Unsupported | CheckpointStatus::Failed => {
                if self.measurement.is_some() || self.error.is_none() {
                    return Err(ResultError::InvalidCheckpoint(format!(
                        "checkpoint {} must record an error without a measurement",
                        self.name
                    )));
                }
            }
        }
        if let Some(commit) = &self.resolved_commit
            && (commit.len() < 4
                || commit.len() > 128
                || !commit
                    .chars()
                    .all(|character| character.is_ascii_hexdigit()))
        {
            return Err(ResultError::InvalidCheckpoint(format!(
                "checkpoint {} has an invalid resolved commit",
                self.name
            )));
        }
        Ok(())
    }
}

/// All checkpoint rows for one definition file.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DefinitionResult {
    pub file: String,
    pub digest: String,
    pub title: String,
    pub description: String,
    pub workload_id: String,
    pub workload_version: u32,
    pub parameters: BenchmarkParameters,
    pub measurement: ResolvedMeasurement,
    pub checkpoints: Vec<CheckpointResult>,
}

impl DefinitionResult {
    /**
     * Return the canonical definition identity.
     */
    pub fn identity_key(&self) -> String {
        let measurement = serde_json::to_string(&self.measurement).unwrap_or_default();
        format!(
            "{}|{}@{}|{}|{}",
            self.file,
            self.workload_id,
            self.workload_version,
            self.parameters.canonical_json(),
            measurement
        )
    }

    /**
     * Validate checkpoint ordering, uniqueness, and rows.
     */
    pub fn validate(&self) -> Result<(), ResultError> {
        if self.file.is_empty() || self.checkpoints.is_empty() {
            return Err(ResultError::InvalidDefinition(
                "definition file and at least one checkpoint are required".to_owned(),
            ));
        }
        let mut names = BTreeSet::new();
        for checkpoint in &self.checkpoints {
            if !names.insert(checkpoint.name.clone()) {
                return Err(ResultError::InvalidDefinition(format!(
                    "{} repeats checkpoint {}",
                    self.file, checkpoint.name
                )));
            }
            checkpoint.validate()?;
        }
        Ok(())
    }
}

/// A complete persisted orchestration run.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BenchmarkRun {
    pub schema_version: u32,
    pub run_id: String,
    pub created_at: String,
    pub benchmark_tool_version: String,
    pub orchestrator_revision: Revision,
    pub environment: Environment,
    pub configuration: RunConfiguration,
    pub calibration: Option<TimerCalibration>,
    pub definitions: Vec<DefinitionResult>,
}

impl BenchmarkRun {
    /**
     * Serialize to canonical pretty-printed JSON after validation.
     */
    pub fn to_json_pretty(&self) -> Result<String, ResultError> {
        self.validate()?;
        Ok(serde_json::to_string_pretty(self)?)
    }

    /**
     * Serialize to compact JSON after validation.
     */
    pub fn to_json(&self) -> Result<String, ResultError> {
        self.validate()?;
        Ok(serde_json::to_string(self)?)
    }

    /**
     * Parse and validate a canonical result document.
     */
    pub fn from_json_str(text: &str) -> Result<Self, ResultError> {
        let run: Self = serde_json::from_str(text)?;
        run.validate()?;
        Ok(run)
    }

    /**
     * Find one definition result by its file path.
     */
    pub fn definition(&self, file: &str) -> Option<&DefinitionResult> {
        self.definitions
            .iter()
            .find(|definition| definition.file == file)
    }

    /**
     * Validate schema, identities, and every checkpoint row.
     */
    pub fn validate(&self) -> Result<(), ResultError> {
        if self.schema_version != SCHEMA_VERSION {
            return Err(ResultError::UnsupportedSchema(self.schema_version));
        }
        if self.run_id.is_empty() || self.run_id.len() > 200 {
            return Err(ResultError::InvalidRunId(self.run_id.clone()));
        }
        if self.created_at.is_empty() {
            return Err(ResultError::MissingTimestamp);
        }
        if self.definitions.is_empty() {
            return Err(ResultError::NoResults);
        }
        self.orchestrator_revision.validate()?;
        self.environment.validate()?;
        if self.configuration.default_modes.is_empty() {
            return Err(ResultError::InvalidConfiguration(
                "at least one default measurement mode is required".to_owned(),
            ));
        }
        let mut identities = BTreeSet::new();
        for definition in &self.definitions {
            if !identities.insert(definition.identity_key()) {
                return Err(ResultError::DuplicateDefinition(definition.identity_key()));
            }
            definition.validate()?;
        }
        Ok(())
    }
}

fn validate_latency(latency: &LatencyStatistics, benchmark: &str) -> Result<(), ResultError> {
    if latency.sample_count == 0 {
        return Err(ResultError::InvalidMetric(format!(
            "{benchmark} has zero latency samples"
        )));
    }
    if !latency.mean_ns.is_finite()
        || !latency.stddev_ns.is_finite()
        || latency.stddev_ns < 0.0
        || latency.mean_ns < 0.0
    {
        return Err(ResultError::InvalidMetric(format!(
            "{benchmark} has invalid latency statistics"
        )));
    }
    if latency.min_ns > latency.median_ns || latency.median_ns > latency.max_observed_ns {
        return Err(ResultError::InvalidMetric(format!(
            "{benchmark} has inconsistent latency ordering"
        )));
    }
    let thresholds = [
        (latency.p90_ns, 90.0),
        (latency.p95_ns, 95.0),
        (latency.p99_ns, 99.0),
        (latency.p999_ns, 99.9),
    ];
    let mut previous = latency.median_ns;
    for (value, percentile) in thresholds {
        if let Some(value) = value {
            if value < previous || value > latency.max_observed_ns {
                return Err(ResultError::InvalidMetric(format!(
                    "{benchmark} has an inconsistent P{percentile} value"
                )));
            }
            if !crate::statistics::percentile_available(percentile, latency.sample_count) {
                return Err(ResultError::InvalidMetric(format!(
                    "{benchmark} reports P{percentile} without enough samples"
                )));
            }
            previous = value;
        }
    }
    Ok(())
}

fn validate_throughput(throughput: &ThroughputSummary, benchmark: &str) -> Result<(), ResultError> {
    if throughput.total_operations == 0 || throughput.total_duration_ns == 0 {
        return Err(ResultError::InvalidMetric(format!(
            "{benchmark} has empty throughput measurements"
        )));
    }
    if !throughput.operations_per_second.is_finite()
        || throughput.operations_per_second <= 0.0
        || !throughput.mean_ns_per_operation.is_finite()
        || throughput.mean_ns_per_operation < 0.0
    {
        return Err(ResultError::InvalidMetric(format!(
            "{benchmark} has invalid throughput values"
        )));
    }
    if let Some(ratio) = throughput.realtime_ratio
        && (!ratio.is_finite() || ratio < 0.0)
    {
        return Err(ResultError::InvalidMetric(format!(
            "{benchmark} has an invalid real-time ratio"
        )));
    }
    Ok(())
}

fn validate_allocations(
    allocations: &AllocationSummary,
    benchmark: &str,
) -> Result<(), ResultError> {
    if allocations.measurement_operations == 0 {
        return Err(ResultError::InvalidMetric(format!(
            "{benchmark} measured no allocation operations"
        )));
    }
    if allocations.reallocation_count > allocations.allocation_count
        || allocations.zero_initialized_count > allocations.allocation_count
        || allocations.max_allocations_per_operation > allocations.allocation_count
        || allocations.max_bytes_per_operation
            > allocations
                .allocated_bytes
                .saturating_add(allocations.reallocated_bytes)
    {
        return Err(ResultError::InvalidMetric(format!(
            "{benchmark} has inconsistent allocation counters"
        )));
    }
    let net = allocations
        .allocated_bytes
        .saturating_add(allocations.reallocated_bytes);
    let expected = i128::from(net) - i128::from(allocations.deallocated_bytes);
    if expected != i128::from(allocations.net_requested_bytes) {
        return Err(ResultError::InvalidMetric(format!(
            "{benchmark} has an inconsistent allocation balance"
        )));
    }
    Ok(())
}

fn validate_budget(
    budget: &BudgetSummary,
    latency: &LatencyStatistics,
    benchmark: &str,
) -> Result<(), ResultError> {
    if budget.limit_ns == 0
        || budget.overrun_count > latency.sample_count
        || !budget.overrun_ratio.is_finite()
        || !(0.0..=1.0).contains(&budget.overrun_ratio)
    {
        return Err(ResultError::InvalidMetric(format!(
            "{benchmark} has an invalid execution budget summary"
        )));
    }
    for utilization in [
        Some(budget.p50_utilization_percent),
        budget.p95_utilization_percent,
        budget.p99_utilization_percent,
        budget.p999_utilization_percent,
        Some(budget.max_utilization_percent),
    ]
    .into_iter()
    .flatten()
    {
        if !utilization.is_finite() || utilization < 0.0 {
            return Err(ResultError::InvalidMetric(format!(
                "{benchmark} has an invalid budget utilization"
            )));
        }
    }
    Ok(())
}

/// A malformed, unsupported, or internally inconsistent result document.
#[derive(Debug, Error)]
pub enum ResultError {
    #[error("invalid JSON result document: {0}")]
    Json(#[from] serde_json::Error),
    #[error("unsupported result schema version {0}")]
    UnsupportedSchema(u32),
    #[error("invalid run identifier: {0:?}")]
    InvalidRunId(String),
    #[error("result document has no definitions")]
    NoResults,
    #[error("result document is missing a creation timestamp")]
    MissingTimestamp,
    #[error("duplicate definition identity: {0}")]
    DuplicateDefinition(String),
    #[error("invalid definition: {0}")]
    InvalidDefinition(String),
    #[error("invalid checkpoint: {0}")]
    InvalidCheckpoint(String),
    #[error("invalid benchmark result: {0}")]
    InvalidBenchmark(String),
    #[error("invalid metric: {0}")]
    InvalidMetric(String),
    #[error("inconsistent measurement counts: {0}")]
    InconsistentCounts(String),
    #[error("invalid run configuration: {0}")]
    InvalidConfiguration(String),
    #[error("invalid revision metadata: {0}")]
    InvalidRevision(String),
    #[error("invalid environment metadata: {0}")]
    InvalidEnvironment(String),
}

impl From<crate::revision::RevisionError> for ResultError {
    fn from(error: crate::revision::RevisionError) -> Self {
        Self::InvalidRevision(error.to_string())
    }
}

impl From<crate::environment::EnvironmentError> for ResultError {
    fn from(error: crate::environment::EnvironmentError) -> Self {
        Self::InvalidEnvironment(error.to_string())
    }
}

/**
 * Measurement implementation version exposed in every result.
 */
pub fn measurement_version() -> u32 {
    MEASUREMENT_IMPLEMENTATION_VERSION
}
