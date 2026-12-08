use boundless_benchmark::config::MeasurementMode;
use boundless_benchmark::protocol::{WORKER_PROTOCOL_VERSION, WorkerFailureKind, WorkerRequest};
use boundless_benchmark::registry::{BenchmarkParameters, WorkloadSettings};
use boundless_benchmark::results::ResultStatus;
use boundless_benchmark::worker;

fn request(workload_id: &str, version: u32) -> WorkerRequest {
    WorkerRequest {
        protocol_version: WORKER_PROTOCOL_VERSION,
        workload_id: workload_id.to_owned(),
        workload_version: version,
        parameters: BenchmarkParameters::new()
            .with("operation", "add")
            .with("dimension", 3_i64),
        settings: WorkloadSettings {
            logical_tick_ns: 1_000_000,
            execution_budget_ns: 1_000_000,
            warmup_operations: 0,
            iterations: 5,
            repetitions: 1,
            batch_size: 5,
            seed: 1,
            max_workload_duration_ns: 60_000_000_000,
        },
        modes: vec![MeasurementMode::Latency],
    }
}

#[test]
fn executes_a_known_workload() {
    let response = worker::execute_request(&request("mathematics.vector", 1));
    assert!(response.error.is_none());
    let result = response.result.expect("measurement");
    assert_eq!(result.status, ResultStatus::Passed);
    assert_eq!(result.workload_id, "mathematics.vector");
    assert_eq!(response.identity.workload_registry_version, 1);
}

#[test]
fn reports_unsupported_workloads() {
    let response = worker::execute_request(&request("execution.missing", 1));
    let failure = response.error.expect("failure");
    assert_eq!(failure.kind, WorkerFailureKind::UnsupportedWorkload);
    assert!(response.result.is_none());
}

#[test]
fn rejects_incompatible_protocol_versions() {
    let mut request = request("mathematics.vector", 1);
    request.protocol_version = WORKER_PROTOCOL_VERSION + 1;
    let response = worker::execute_request(&request);
    let failure = response.error.expect("failure");
    assert_eq!(failure.kind, WorkerFailureKind::InvalidRequest);
}

#[test]
fn rejects_invalid_parameters() {
    let mut request = request("mathematics.vector", 1);
    request.parameters.insert("typo", 1_i64);
    let response = worker::execute_request(&request);
    let failure = response.error.expect("failure");
    assert_eq!(failure.kind, WorkerFailureKind::InvalidRequest);
}
