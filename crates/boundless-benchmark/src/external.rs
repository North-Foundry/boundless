//! Self-contained benchmark protocol for crate-owned benchmark executables.
//!
//! A benchmark under `crates/<crate>/benches/performance/<name>/` installs its
//! own allocator when needed, constructs fixtures through the public crate API,
//! uses shared timing and allocation primitives, and returns defined metrics.
//! The central runner supplies a request, captures failures and timing, and
//! never links the benchmarked crate.

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::Path;

use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::config::{BenchmarkConfig, Profile};
use crate::measurement::TimerCalibration;
use crate::measurement::calibrate;
use crate::metric::{MetricError, MetricMode, MetricValue};
use crate::settings::{BenchmarkParameters, WorkloadSettings};

/// Version of the external benchmark request/response protocol.
pub const EXTERNAL_PROTOCOL_VERSION: u32 = 2;
/// Version of the shared timing/statistics/allocation methodology.
pub const MEASUREMENT_METHODOLOGY_VERSION: u32 = 2;

/// Whether one benchmark execution passed its correctness checks.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ResultStatus {
    /// The benchmark completed and its correctness checks passed.
    Passed,
    /// The benchmark ran but failed a correctness check or could not produce a valid result.
    Failed,
}

impl ResultStatus {
    /// Return the lowercase status used in reports and the wire format.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Passed => "passed",
            Self::Failed => "failed",
        }
    }
}

/// Stable benchmark identity declared by a crate-owned executable.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ExternalBenchmarkIdentity {
    /// Stable identifier for the crate and benchmark workload.
    pub benchmark_id: String,
    /// Positive version of the workload definition.
    pub benchmark_version: u32,
    /// Positive version of the benchmark implementation.
    pub implementation_version: u32,
    /// Measurement modes this executable can run.
    pub supported_modes: Vec<MetricMode>,
}

/// One request sent from the central runner to a benchmark executable.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ExternalRequest {
    /// Version of the request and response wire format.
    pub protocol_version: u32,
    /// Stable identifier of the requested workload.
    pub benchmark_id: String,
    /// Version of the workload definition to execute.
    pub benchmark_version: u32,
    /// Version of the benchmark implementation to execute.
    pub implementation_version: u32,
    /// Named workload parameters supplied by the runner.
    pub parameters: BenchmarkParameters,
    /// Iteration counts, timing budgets, and seed for this execution.
    pub settings: WorkloadSettings,
    /// Measurement modes requested for this execution; duplicates are invalid.
    pub modes: Vec<MetricMode>,
}

impl ExternalRequest {
    /// Validate the protocol version, identity shape, settings, and requested modes.
    /// Reject empty or duplicate modes; executable compatibility is checked
    /// when the request is dispatched.
    pub fn validate(&self) -> Result<(), ExternalError> {
        if self.protocol_version != EXTERNAL_PROTOCOL_VERSION {
            return Err(ExternalError::ProtocolVersion {
                expected: EXTERNAL_PROTOCOL_VERSION,
                actual: self.protocol_version,
            });
        }
        if self.benchmark_id.is_empty()
            || self.benchmark_version == 0
            || self.implementation_version == 0
        {
            return Err(ExternalError::InvalidIdentity(
                "benchmark identifier and positive versions are required".to_owned(),
            ));
        }
        self.parameters
            .validate()
            .map_err(|error| ExternalError::InvalidRequest(error.to_string()))?;
        self.settings
            .validate()
            .map_err(|error| ExternalError::InvalidRequest(error.to_string()))?;
        if self.modes.is_empty() {
            return Err(ExternalError::InvalidRequest(
                "at least one measurement mode is required".to_owned(),
            ));
        }
        let mut modes = BTreeSet::new();
        for mode in &self.modes {
            if !modes.insert(*mode) {
                return Err(ExternalError::InvalidRequest(format!(
                    "measurement mode {} is repeated",
                    mode.as_str()
                )));
            }
        }
        Ok(())
    }
}

/// Identity of the shared toolkit and benchmark executable that produced a
/// response. Source revision and build provenance are captured by the runner.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ExternalIdentity {
    /// Stable identifier of the compiled workload.
    pub benchmark_id: String,
    /// Version of the compiled workload definition.
    pub benchmark_version: u32,
    /// Version of the compiled benchmark implementation.
    pub implementation_version: u32,
    /// Version of the shared benchmark crate.
    pub toolkit_version: String,
    /// Commit of the toolkit sources compiled into the benchmark executable.
    #[serde(default)]
    pub toolkit_commit: Option<String>,
    /// Content fingerprint of the toolkit sources compiled into the executable.
    #[serde(default)]
    pub toolkit_fingerprint: Option<String>,
    /// Version of the shared measurement methodology.
    pub methodology_version: u32,
    /// Fingerprint of the methodology policy constants.
    #[serde(default)]
    pub methodology_fingerprint: String,
    /// Version of the external wire protocol.
    pub protocol_version: u32,
    /// Compile-time target triple, if recorded by the build.
    pub target: Option<String>,
    /// Cargo profile used to compile the executable, if recorded.
    pub profile: Option<String>,
    /// Features recorded when compiling the executable.
    pub features: Vec<String>,
}

impl ExternalIdentity {
    /// Construct the identity of the currently compiled benchmark executable.
    pub fn current(benchmark: &ExternalBenchmarkIdentity) -> Self {
        let toolkit = crate::report::ToolkitMetadata::current();
        Self {
            benchmark_id: benchmark.benchmark_id.clone(),
            benchmark_version: benchmark.benchmark_version,
            implementation_version: benchmark.implementation_version,
            toolkit_version: env!("CARGO_PKG_VERSION").to_owned(),
            toolkit_commit: toolkit.commit,
            toolkit_fingerprint: Some(toolkit.fingerprint),
            methodology_version: MEASUREMENT_METHODOLOGY_VERSION,
            methodology_fingerprint: toolkit.methodology_fingerprint,
            protocol_version: EXTERNAL_PROTOCOL_VERSION,
            target: optional_env(option_env!("BOUNDLESS_BENCHMARK_TARGET")),
            profile: optional_env(option_env!("BOUNDLESS_BENCHMARK_PROFILE")),
            features: optional_env(option_env!("BOUNDLESS_BENCHMARK_FEATURES"))
                .map(|features| {
                    features
                        .split(',')
                        .filter(|feature| !feature.is_empty())
                        .map(str::to_owned)
                        .collect()
                })
                .unwrap_or_default(),
        }
    }
}

/// Concrete metric observations produced by one benchmark execution.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ExternalResult {
    /// Stable identifier of the workload that produced the result.
    pub benchmark_id: String,
    /// Version of the workload definition used.
    pub benchmark_version: u32,
    /// Version of the implementation that ran.
    pub implementation_version: u32,
    /// Outcome of the benchmark and its correctness checks.
    pub status: ResultStatus,
    /// Failure description; required for a failed result and absent for a passing result.
    pub error: Option<String>,
    /// Validated observations, with identifiers unique within the result.
    pub metrics: Vec<MetricValue>,
    /// Human readable observations for report readers.
    pub notes: Vec<String>,
    /// Named workload details for interpretation or replay.
    pub details: BTreeMap<String, String>,
}

impl ExternalResult {
    /// Construct a passing result after validating metric definitions.
    pub fn passed(
        benchmark: &ExternalBenchmarkIdentity,
        metrics: Vec<MetricValue>,
    ) -> Result<Self, MetricError> {
        let result = Self {
            benchmark_id: benchmark.benchmark_id.clone(),
            benchmark_version: benchmark.benchmark_version,
            implementation_version: benchmark.implementation_version,
            status: ResultStatus::Passed,
            error: None,
            metrics,
            notes: Vec::new(),
            details: BTreeMap::new(),
        };
        result.validate()?;
        Ok(result)
    }

    /// Construct a failed result without inventing metric values.
    pub fn failed(benchmark: &ExternalBenchmarkIdentity, error: impl Into<String>) -> Self {
        Self {
            benchmark_id: benchmark.benchmark_id.clone(),
            benchmark_version: benchmark.benchmark_version,
            implementation_version: benchmark.implementation_version,
            status: ResultStatus::Failed,
            error: Some(error.into()),
            metrics: Vec::new(),
            notes: Vec::new(),
            details: BTreeMap::new(),
        }
    }

    /// Attach a human-readable note that is not parsed for machine decisions.
    pub fn with_note(mut self, note: impl Into<String>) -> Self {
        self.notes.push(note.into());
        self
    }

    /// Attach one stable workload detail used for replay or interpretation.
    pub fn with_detail(mut self, key: impl Into<String>, value: impl Into<String>) -> Self {
        self.details.insert(key.into(), value.into());
        self
    }

    /// Validate status/error consistency and unique metric definitions.
    /// Metrics must match the result workload and implementation version.
    pub fn validate(&self) -> Result<(), MetricError> {
        match (&self.status, &self.error) {
            (ResultStatus::Passed, Some(_)) => {
                return Err(MetricError::InvalidComparability(
                    "passed result contains an error".to_owned(),
                ));
            }
            (ResultStatus::Failed, None) => {
                return Err(MetricError::InvalidComparability(
                    "failed result requires an error message".to_owned(),
                ));
            }
            _ => {}
        }
        let mut ids = BTreeSet::new();
        for metric in &self.metrics {
            metric.validate()?;
            if metric.definition.comparability.workload_id != self.benchmark_id {
                return Err(MetricError::InvalidComparability(format!(
                    "metric {} belongs to workload {} instead of {}",
                    metric.definition.id,
                    metric.definition.comparability.workload_id,
                    self.benchmark_id
                )));
            }
            if metric.definition.comparability.implementation_version != self.implementation_version
            {
                return Err(MetricError::InvalidComparability(format!(
                    "metric {} implementation version differs from its result",
                    metric.definition.id
                )));
            }
            if !ids.insert(metric.definition.id.clone()) {
                return Err(MetricError::InvalidComparability(format!(
                    "duplicate metric identifier {}",
                    metric.definition.id
                )));
            }
        }
        Ok(())
    }
}

/// Structured failure returned when a request cannot be executed.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ExternalFailure {
    /// Category of the protocol or execution failure.
    pub kind: ExternalFailureKind,
    /// Human readable explanation of the failure.
    pub message: String,
}

/// Why a benchmark executable rejected or could not execute a request.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ExternalFailureKind {
    /// The request is malformed or asks for an unsupported measurement mode.
    InvalidRequest,
    /// The requested identity or version differs from this executable.
    UnsupportedBenchmark,
    /// The benchmark produced an invalid or inconsistent result.
    Internal,
}

/// One versioned response returned by a benchmark executable.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ExternalResponse {
    /// Version of the response wire format.
    pub protocol_version: u32,
    /// Identity of the executable that handled the request.
    pub identity: ExternalIdentity,
    /// Timing infrastructure observations for this process, in nanoseconds.
    pub calibration: TimerCalibration,
    /// Benchmark result, present only when no protocol failure occurred.
    pub result: Option<ExternalResult>,
    /// Protocol or execution failure, present only when no result is available.
    pub error: Option<ExternalFailure>,
}

impl ExternalResponse {
    /// Construct a structured failure response.
    pub fn failure(
        identity: ExternalIdentity,
        calibration: TimerCalibration,
        kind: ExternalFailureKind,
        message: impl Into<String>,
    ) -> Self {
        Self {
            protocol_version: EXTERNAL_PROTOCOL_VERSION,
            identity,
            calibration,
            result: None,
            error: Some(ExternalFailure {
                kind,
                message: message.into(),
            }),
        }
    }

    /// Validate the protocol version, exclusive result or error, and metrics.
    /// An embedded result must match the response identity.
    pub fn validate(&self) -> Result<(), ExternalError> {
        if self.protocol_version != EXTERNAL_PROTOCOL_VERSION {
            return Err(ExternalError::ProtocolVersion {
                expected: EXTERNAL_PROTOCOL_VERSION,
                actual: self.protocol_version,
            });
        }
        match (&self.result, &self.error) {
            (None, None) | (Some(_), Some(_)) => {
                return Err(ExternalError::InvalidResponse(
                    "response must contain exactly one result or error".to_owned(),
                ));
            }
            _ => {}
        }
        if let Some(result) = &self.result {
            result
                .validate()
                .map_err(|error| ExternalError::Metric(error.to_string()))?;
            if result.benchmark_id != self.identity.benchmark_id
                || result.benchmark_version != self.identity.benchmark_version
                || result.implementation_version != self.identity.implementation_version
            {
                return Err(ExternalError::InvalidResponse(
                    "result identity does not match response identity".to_owned(),
                ));
            }
        }
        Ok(())
    }
}

/// A benchmark executable implemented in a crate's `benches/performance/`.
pub trait ExternalBenchmark {
    /// Return the stable benchmark identity compiled into this executable.
    fn identity(&self) -> ExternalBenchmarkIdentity;

    /// Execute one validated request in the benchmark process.
    fn run(&self, request: &ExternalRequest) -> ExternalResult;
}

/// Validate a request, run the matching benchmark, and return a structured response.
/// Invalid requests and inconsistent results are returned as response errors.
pub fn execute_external_request<B: ExternalBenchmark>(
    benchmark: &B,
    request: &ExternalRequest,
) -> ExternalResponse {
    let identity = benchmark.identity();
    let external_identity = ExternalIdentity::current(&identity);
    let calibration = calibrate(2_000);
    if let Err(error) = request.validate() {
        return ExternalResponse::failure(
            external_identity,
            calibration,
            ExternalFailureKind::InvalidRequest,
            error.to_string(),
        );
    }
    if request.benchmark_id != identity.benchmark_id
        || request.benchmark_version != identity.benchmark_version
        || request.implementation_version != identity.implementation_version
    {
        return ExternalResponse::failure(
            external_identity,
            calibration,
            ExternalFailureKind::UnsupportedBenchmark,
            format!(
                "requested {}@{} implementation {} but this executable implements {}@{} implementation {}",
                request.benchmark_id,
                request.benchmark_version,
                request.implementation_version,
                identity.benchmark_id,
                identity.benchmark_version,
                identity.implementation_version
            ),
        );
    }
    if request
        .modes
        .iter()
        .any(|mode| !identity.supported_modes.contains(mode))
    {
        return ExternalResponse::failure(
            external_identity,
            calibration,
            ExternalFailureKind::InvalidRequest,
            "requested measurement mode is not supported by this benchmark".to_owned(),
        );
    }
    let result = benchmark.run(request);
    if let Err(error) = result.validate() {
        return ExternalResponse::failure(
            external_identity,
            calibration,
            ExternalFailureKind::Internal,
            error.to_string(),
        );
    }
    if result.benchmark_id != identity.benchmark_id
        || result.benchmark_version != identity.benchmark_version
        || result.implementation_version != identity.implementation_version
    {
        return ExternalResponse::failure(
            external_identity,
            calibration,
            ExternalFailureKind::Internal,
            "benchmark result identity differs from benchmark descriptor".to_owned(),
        );
    }
    ExternalResponse {
        protocol_version: EXTERNAL_PROTOCOL_VERSION,
        identity: external_identity,
        calibration,
        result: Some(result),
        error: None,
    }
}

/// Standard entry point used by crate-owned benchmark executables.
///
/// With `--request <file> --response <file>`, the executable runs as a worker
/// for the central historical runner. Without those flags it constructs a
/// local request for `cargo bench` and prints a concise deterministic result.
pub fn run_main<B: ExternalBenchmark>(benchmark: B) {
    let arguments: Vec<String> = std::env::args().skip(1).collect();
    let request_path = flag_value(&arguments, "--request");
    let response_path = flag_value(&arguments, "--response");
    match (request_path, response_path) {
        (Some(request_path), Some(response_path)) => {
            let request_text = fs::read_to_string(&request_path).unwrap_or_else(|error| {
                eprintln!("boundless benchmark: cannot read request: {error}");
                std::process::exit(2);
            });
            let request: ExternalRequest =
                serde_json::from_str(&request_text).unwrap_or_else(|error| {
                    eprintln!("boundless benchmark: invalid request: {error}");
                    std::process::exit(2);
                });
            let response = execute_external_request(&benchmark, &request);
            let text = serde_json::to_string_pretty(&response).unwrap_or_else(|error| {
                eprintln!("boundless benchmark: cannot serialize response: {error}");
                std::process::exit(3);
            });
            if let Err(error) = fs::write(&response_path, text) {
                eprintln!("boundless benchmark: cannot write response: {error}");
                std::process::exit(3);
            }
        }
        (None, None) => {
            let profile = flag_value(&arguments, "--profile")
                .and_then(|value| Profile::parse(&value))
                .unwrap_or(Profile::Standard);
            let identity = benchmark.identity();
            let request = default_request(&identity, profile);
            let response = execute_external_request(&benchmark, &request);
            let failed = response
                .result
                .as_ref()
                .is_none_or(|result| result.status == ResultStatus::Failed);
            if has_flag(&arguments, "--json") {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&response).unwrap_or_else(|_| "{}".to_owned())
                );
            } else {
                print!("{}", render_response(&response));
            }
            if let Some(output) = flag_value(&arguments, "--output") {
                let text = serde_json::to_string_pretty(&response).unwrap_or_default();
                if let Err(error) = fs::write(output, text) {
                    eprintln!("boundless benchmark: cannot write output: {error}");
                    std::process::exit(3);
                }
            }
            if failed {
                std::process::exit(1);
            }
        }
        _ => {
            eprintln!("boundless benchmark: --request and --response must be supplied together");
            std::process::exit(2);
        }
    }
}

/// Build a local standard request for direct `cargo bench` execution.
pub fn default_request(identity: &ExternalBenchmarkIdentity, profile: Profile) -> ExternalRequest {
    let config = BenchmarkConfig::for_profile(profile);
    ExternalRequest {
        protocol_version: EXTERNAL_PROTOCOL_VERSION,
        benchmark_id: identity.benchmark_id.clone(),
        benchmark_version: identity.benchmark_version,
        implementation_version: identity.implementation_version,
        parameters: BenchmarkParameters::new(),
        settings: WorkloadSettings {
            logical_tick_ns: config.logical_tick_ns,
            execution_budget_ns: config.execution_budget_ns,
            warmup_operations: config.warmup_operations,
            iterations: config.iterations,
            repetitions: config.repetitions,
            batch_size: config.batch_size,
            seed: config.seed,
            max_workload_duration_ns: config.max_workload_duration_ns,
            max_samples: config.max_samples,
            sampling_budget_ns: config.sampling_budget_ns,
            relative_sample_error: config.relative_sample_error,
        },
        modes: if identity.supported_modes.is_empty() {
            vec![
                MetricMode::Latency,
                MetricMode::Throughput,
                MetricMode::Allocations,
                MetricMode::Memory,
            ]
        } else {
            identity.supported_modes.clone()
        },
    }
}

/// Read, execute, and write one worker request/response pair.
/// Return an error for file or JSON failures; rejected requests are written
/// as structured response errors.
pub fn run_worker_file<B: ExternalBenchmark>(
    benchmark: &B,
    request_path: &Path,
    response_path: &Path,
) -> Result<(), ExternalError> {
    let request_text =
        fs::read_to_string(request_path).map_err(|error| ExternalError::Io(error.to_string()))?;
    let request: ExternalRequest = serde_json::from_str(&request_text)
        .map_err(|error| ExternalError::InvalidRequest(error.to_string()))?;
    let response = execute_external_request(benchmark, &request);
    let response_text = serde_json::to_string_pretty(&response)
        .map_err(|error| ExternalError::InvalidResponse(error.to_string()))?;
    fs::write(response_path, response_text).map_err(|error| ExternalError::Io(error.to_string()))
}

fn render_response(response: &ExternalResponse) -> String {
    let mut output = String::new();
    output.push_str(&format!("benchmark: {}\n", response.identity.benchmark_id));
    output.push_str(&format!(
        "methodology: {}\n",
        response.identity.methodology_version
    ));
    if let Some(error) = &response.error {
        output.push_str(&format!("error: {}\n", error.message));
        return output;
    }
    let Some(result) = &response.result else {
        output.push_str("error: missing result\n");
        return output;
    };
    output.push_str(&format!(
        "status: {}\n",
        match result.status {
            ResultStatus::Passed => "passed",
            ResultStatus::Failed => "failed",
        }
    ));
    if let Some(error) = &result.error {
        output.push_str(&format!("error: {error}\n"));
    }
    for metric in &result.metrics {
        output.push_str(&format!(
            "{}: {:.6} {} (samples={}, direction={:?})\n",
            metric.definition.id,
            metric.summary.value,
            metric.definition.unit,
            metric.summary.sample_count,
            metric.definition.direction
        ));
    }
    for note in &result.notes {
        output.push_str(&format!("note: {note}\n"));
    }
    output
}

fn flag_value(arguments: &[String], flag: &str) -> Option<String> {
    arguments
        .iter()
        .position(|argument| argument == flag)
        .and_then(|index| arguments.get(index + 1))
        .cloned()
}

fn has_flag(arguments: &[String], flag: &str) -> bool {
    arguments.iter().any(|argument| argument == flag)
}

fn optional_env(value: Option<&str>) -> Option<String> {
    value
        .map(str::trim)
        .filter(|value| !value.is_empty())
        .map(str::to_owned)
}

/// Failure reading, serializing, or validating the external benchmark protocol.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum ExternalError {
    #[error("external benchmark protocol mismatch: expected {expected}, got {actual}")]
    /// The received protocol version differs from the supported version.
    ProtocolVersion {
        /// Protocol version supported by this toolkit.
        expected: u32,
        /// Protocol version received from the peer.
        actual: u32,
    },
    #[error("invalid external benchmark request: {0}")]
    /// Request data failed validation.
    InvalidRequest(
        /// Validation error description.
        String,
    ),
    #[error("invalid external benchmark response: {0}")]
    /// Response data has an invalid shape or identity.
    InvalidResponse(
        /// Response validation error description.
        String,
    ),
    #[error("invalid external benchmark identity: {0}")]
    /// The benchmark identifier or version is invalid.
    InvalidIdentity(
        /// Identity validation error description.
        String,
    ),
    #[error("metric error: {0}")]
    /// An embedded metric failed validation.
    Metric(
        /// Metric validation error description.
        String,
    ),
    #[error("external benchmark I/O failed: {0}")]
    /// Reading or writing a protocol file failed.
    Io(
        /// Filesystem error description.
        String,
    ),
}

impl From<MetricError> for ExternalError {
    fn from(error: MetricError) -> Self {
        Self::Metric(error.to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::metric::{
        MetricComparability, MetricDefinition, MetricDirection, MetricSummary, MetricTolerance,
        MetricUnit,
    };

    struct Example {
        identity: ExternalBenchmarkIdentity,
    }

    impl Example {
        fn new() -> Self {
            Self {
                identity: ExternalBenchmarkIdentity {
                    benchmark_id: "example:metrics".to_owned(),
                    benchmark_version: 1,
                    implementation_version: 1,
                    supported_modes: vec![MetricMode::Latency],
                },
            }
        }
    }

    impl ExternalBenchmark for Example {
        fn identity(&self) -> ExternalBenchmarkIdentity {
            self.identity.clone()
        }

        fn run(&self, _request: &ExternalRequest) -> ExternalResult {
            let definition = MetricDefinition::new(
                "latency_median",
                "Median latency",
                MetricUnit::Nanoseconds,
                MetricDirection::LowerIsBetter,
                MetricTolerance::noisy(0.10),
                MetricComparability::new(
                    self.identity.benchmark_id.clone(),
                    1,
                    1,
                    MEASUREMENT_METHODOLOGY_VERSION,
                    MetricMode::Latency,
                    crate::metric::MetricAggregation::Median,
                ),
            )
            .expect("definition");
            let value = MetricValue::new(
                definition,
                MetricSummary::from_samples(
                    &[10.0, 11.0, 12.0],
                    crate::metric::MetricAggregation::Median,
                )
                .expect("summary"),
            )
            .expect("value");
            ExternalResult::passed(&self.identity, vec![value]).expect("result")
        }
    }

    #[test]
    fn request_and_response_round_trip_through_protocol() {
        let benchmark = Example::new();
        let request = default_request(&benchmark.identity(), Profile::Smoke);
        let response = execute_external_request(&benchmark, &request);
        response.validate().expect("valid response");
        let json = serde_json::to_string(&response).expect("serialize");
        let decoded: ExternalResponse = serde_json::from_str(&json).expect("deserialize");
        assert_eq!(decoded, response);
    }

    #[test]
    fn rejects_incompatible_identity_and_modes() {
        let benchmark = Example::new();
        let mut request = default_request(&benchmark.identity(), Profile::Smoke);
        request.implementation_version = 2;
        let response = execute_external_request(&benchmark, &request);
        assert_eq!(
            response.error.as_ref().map(|error| error.kind),
            Some(ExternalFailureKind::UnsupportedBenchmark)
        );

        let mut request = default_request(&benchmark.identity(), Profile::Smoke);
        request.modes = vec![MetricMode::Allocations];
        let response = execute_external_request(&benchmark, &request);
        assert_eq!(
            response.error.as_ref().map(|error| error.kind),
            Some(ExternalFailureKind::InvalidRequest)
        );
    }
}
