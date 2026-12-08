//! Versioned orchestrator/worker protocol.
//!
//! The orchestrator never measures a subprocess launch as interpolation cost.
//! It sends one concrete workload request to a worker; the worker performs all
//! warm-up, operation-level timing, allocation counting, and verification in
//! its own process and returns structured observations.

use serde::{Deserialize, Serialize};

use crate::config::MeasurementMode;
use crate::measurement::TimerCalibration;
use crate::registry::{
    BenchmarkParameters, MEASUREMENT_IMPLEMENTATION_VERSION, WORKLOAD_REGISTRY_VERSION,
    WorkloadSettings,
};
use crate::results::BenchmarkResult;
use crate::revision::Revision;

/// Protocol version shared by compatible orchestrators and workers.
pub const WORKER_PROTOCOL_VERSION: u32 = 1;

/// One workload request sent to a worker.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WorkerRequest {
    pub protocol_version: u32,
    pub workload_id: String,
    pub workload_version: u32,
    pub parameters: BenchmarkParameters,
    pub settings: WorkloadSettings,
    pub modes: Vec<MeasurementMode>,
}

/// Worker build and contract identity returned with every response.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WorkerIdentity {
    pub crate_version: String,
    pub workload_registry_version: u32,
    pub measurement_implementation_version: u32,
    pub worker_fingerprint: String,
    pub revision: Revision,
    pub target: Option<String>,
    pub profile: Option<String>,
}

impl WorkerIdentity {
    /**
     * Discover the identity of this executable from build-time metadata.
     */
    pub fn current(worker_fingerprint: impl Into<String>) -> Self {
        Self {
            crate_version: env!("CARGO_PKG_VERSION").to_owned(),
            workload_registry_version: WORKLOAD_REGISTRY_VERSION,
            measurement_implementation_version: MEASUREMENT_IMPLEMENTATION_VERSION,
            worker_fingerprint: worker_fingerprint.into(),
            revision: Revision::from_build(),
            target: optional(env!("BOUNDLESS_BENCHMARK_TARGET")),
            profile: optional(env!("BOUNDLESS_BENCHMARK_PROFILE")),
        }
    }
}

/// Successful worker response, including correctness failures.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WorkerResponse {
    pub protocol_version: u32,
    pub identity: WorkerIdentity,
    pub calibration: TimerCalibration,
    pub result: Option<BenchmarkResult>,
    pub error: Option<WorkerFailure>,
}

/// Structured failure that prevented a measurement.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WorkerFailure {
    pub kind: WorkerFailureKind,
    pub message: String,
}

/// Why a worker could not produce a measurement.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WorkerFailureKind {
    /// The historical worker does not implement the requested workload/version.
    UnsupportedWorkload,
    /// The request is malformed or uses an incompatible protocol version.
    InvalidRequest,
    /// Measurement infrastructure failed unexpectedly.
    Internal,
}

impl WorkerResponse {
    /**
     * Build a response that reports an unsupported or invalid request.
     */
    pub fn failure(
        identity: WorkerIdentity,
        calibration: TimerCalibration,
        kind: WorkerFailureKind,
        message: impl Into<String>,
    ) -> Self {
        Self {
            protocol_version: WORKER_PROTOCOL_VERSION,
            identity,
            calibration,
            result: None,
            error: Some(WorkerFailure {
                kind,
                message: message.into(),
            }),
        }
    }
}

/**
 * Convert an empty build-script value into an unavailable observation.
 */
fn optional(value: &str) -> Option<String> {
    let trimmed = value.trim();
    (!trimmed.is_empty()).then(|| trimmed.to_owned())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn request_and_response_round_trip() {
        let request = WorkerRequest {
            protocol_version: WORKER_PROTOCOL_VERSION,
            workload_id: "execution.steady".to_owned(),
            workload_version: 1,
            parameters: BenchmarkParameters::new().with("axis_count", 3_i64),
            settings: WorkloadSettings {
                logical_tick_ns: 1_000_000,
                execution_budget_ns: 250_000,
                warmup_operations: 10,
                iterations: 100,
                repetitions: 2,
                batch_size: 10,
                seed: 1,
                max_workload_duration_ns: 60_000_000_000,
            },
            modes: vec![MeasurementMode::Latency],
        };
        let json = serde_json::to_string(&request).expect("serialize");
        let decoded: WorkerRequest = serde_json::from_str(&json).expect("deserialize");
        assert_eq!(decoded, request);
    }

    #[test]
    fn worker_identity_reports_registry_versions() {
        let identity = WorkerIdentity::current("fingerprint");
        assert_eq!(
            identity.workload_registry_version,
            WORKLOAD_REGISTRY_VERSION
        );
        assert_eq!(
            identity.measurement_implementation_version,
            MEASUREMENT_IMPLEMENTATION_VERSION
        );
    }
}
