//! Standardized structured and Markdown benchmark reports.
//!
//! A single `BenchmarkReport` value is computed first, validated, serialized as
//! JSON, and rendered as Markdown. The Markdown renderer never recomputes
//! comparisons or classifications.

mod comparison;
mod markdown;
mod model;

#[cfg(test)]
mod tests;

pub use comparison::{build_compatibility_issue, compare_checkpoints};
pub use model::{
    BenchmarkIdentity, BenchmarkReport, CheckpointError, ComparisonKind, ComparisonSummary,
    ErrorKind, ExecutionMetadata, MethodologyMetadata, OverallComparisonStatus, ReplayCheckpoint,
    ReplayMetadata, ReplayReproducibility, ReplayStatus, ReportCheckpoint, ReportCheckpointStatus,
    ReportComparison, ReportError, ReportFormatError, ToleranceRecord, ToolkitMetadata, Validity,
    methodology_version, replay_command, report_id,
};

/// Supported report schema version.
pub const REPORT_SCHEMA_VERSION: u32 = 2;
/// Minimum schema version carrying toolkit and workload provenance for replay.
pub const REPLAY_SCHEMA_MINIMUM: u32 = 2;

/// Toolchain/default methodology labels used in reports.
pub const TIMER_POLICY: &str = "std::time::Instant monotonic clock; preallocated sample storage; calibration values are metadata and are never subtracted from samples";
/// Description of warmup and sample aggregation policy.
pub const SAMPLE_POLICY: &str = "warm-up runs outside timing; per-repetition summaries preserve the declared aggregation and sample count";
/// Description of the centralized adaptive timing sampler.
pub const ADAPTIVE_SAMPLING_POLICY: &str = "timing starts at the configured minimum samples and adds samples until the relative standard error target, the maximum sample count, or the elapsed-time budget is reached; deterministic allocation and memory metrics are not adaptively resampled";
/// Description of statistical significance independent of performance tolerance.
pub const RELIABILITY_POLICY: &str = "timing changes require at least 3 observations and at most 10% relative standard error on both sides; otherwise the comparison is inconclusive regardless of tolerance";
/// Description of percentile calculation and minimum sample counts.
pub const PERCENTILE_POLICY: &str =
    "nearest-rank percentiles gated at P90=10, P95=20, P99=100, P99.9=1000 observations";
/// Description of allocation instrumentation and timing isolation.
pub const ALLOCATION_POLICY: &str = "thread-local counting allocator installed only by benchmark executables; counting disabled during latency/throughput loops";
/// Description of requirements for comparing measurements.
pub const COMPARABILITY_POLICY: &str = "deltas require matching units, directions, tolerances, parameters, methodology, instrumentation, build settings, and compatible environments";

/// Stable fingerprint of the methodology constants compiled into the toolkit.
pub fn methodology_fingerprint() -> String {
    let material = format!(
        "{MEASUREMENT_METHODOLOGY_VERSION}|{TIMER_POLICY}|{SAMPLE_POLICY}|{ADAPTIVE_SAMPLING_POLICY}|{PERCENTILE_POLICY}|{ALLOCATION_POLICY}|{COMPARABILITY_POLICY}|{RELIABILITY_POLICY}",
        MEASUREMENT_METHODOLOGY_VERSION = crate::external::MEASUREMENT_METHODOLOGY_VERSION,
    );
    format!("{:016x}", crate::metadata::fnv1a(material.as_bytes()))
}
