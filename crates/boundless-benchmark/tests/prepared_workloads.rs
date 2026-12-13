//! Correctness coverage for the prepared execution comparison workloads.

use boundless_benchmark::config::MeasurementMode;
use boundless_benchmark::protocol::{WORKER_PROTOCOL_VERSION, WorkerRequest};
use boundless_benchmark::registry::{BenchmarkParameters, WorkloadSettings};
use boundless_benchmark::results::ResultStatus;
use boundless_benchmark::worker::{execute_request, standard_registry};

/**
 * Verify the registered sampling workloads on each supported geometry and profile.
 */
#[test]
fn owned_and_prepared_samples_preserve_motion_observations() {
    for case in ["uniform", "trapezoidal", "s_curve", "circular"] {
        for interface in ["owned", "prepared"] {
            run("profiles.timed_movement_sampling", case, interface, 6, true);
        }
    }
}

/**
 * Verify lifecycle events, position, velocity, faults and committed time on both APIs.
 */
#[test]
fn owned_and_prepared_tick_fixtures_exercise_the_requested_boundaries() {
    for interface in ["owned", "prepared"] {
        for (case, axes) in [
            ("steady", 1),
            ("validated", 12),
            ("custom", 6),
            ("s_curve_phase", 3),
            ("linear_boundary", 3),
            ("line_to_arc", 3),
            ("arc_to_line", 3),
            ("activation", 3),
            ("completion", 3),
            ("group_boundary", 3),
            ("multiple", 3),
            ("final_completion", 3),
            ("validation_failure", 3),
            ("fault_reporting", 3),
        ] {
            run("execution.prepared_cycle", case, interface, axes, true);
        }
    }
}

/**
 * Verify the prepared-only early stops, reclamation and velocity opt-out.
 */
#[test]
fn prepared_tick_fixtures_exercise_capacity_and_reclamation() {
    for case in [
        "event_capacity",
        "proposal_capacity",
        "retirement_capacity",
        "transition_limit",
        "reclaim",
    ] {
        run("execution.prepared_cycle", case, "prepared", 3, true);
    }
    run("execution.prepared_cycle", "steady", "prepared", 12, false);
}

/**
 * Reject an oversized fixture pool before constructing a fleet of executors.
 */
#[test]
fn rejects_an_oversized_pool() {
    let registry = standard_registry().expect("workload registry");
    let workload = registry
        .get("execution.prepared_cycle", 1)
        .expect("execution workload");
    let settings = WorkloadSettings {
        iterations: 4096,
        ..settings()
    };
    let result = workload.prepare(&parameters("steady", "prepared", 12), &settings);
    assert!(matches!(result, Err(error) if error.message.contains("4096")));
}

/**
 * Run the real benchmark worker on a small correctness fixture and exercise warm-up and verification.
 */
fn run(id: &str, case: &str, interface: &str, axes: usize, velocity: bool) {
    let mut parameters = parameters(case, interface, axes);
    if !velocity {
        parameters.insert("velocity", false);
    }
    let response = execute_request(&WorkerRequest {
        protocol_version: WORKER_PROTOCOL_VERSION,
        workload_id: id.to_owned(),
        workload_version: 1,
        parameters,
        settings: settings(),
        modes: vec![MeasurementMode::Latency, MeasurementMode::Throughput],
    });
    let result = response.result.unwrap_or_else(|| {
        panic!("{case} ({interface}) worker failed: {:?}", response.error);
    });
    assert_eq!(
        result.status,
        ResultStatus::Passed,
        "{case} ({interface}): {:?}",
        result.error
    );
    assert_eq!(result.latency.expect("latency").sample_count, 4);
    assert_eq!(result.throughput.expect("throughput").total_operations, 4);
}

/**
 * Select a case and interface using the public versioned parameter schema.
 */
fn parameters(case: &str, interface: &str, axes: usize) -> BenchmarkParameters {
    BenchmarkParameters::new()
        .with("case", case)
        .with("interface", interface)
        .with("axis_count", axes)
}

/**
 * Use small fixture counts for testing and the same logical interval as release definitions.
 */
fn settings() -> WorkloadSettings {
    WorkloadSettings {
        logical_tick_ns: 1_000_000,
        execution_budget_ns: 250_000,
        warmup_operations: 2,
        iterations: 4,
        repetitions: 1,
        batch_size: 2,
        seed: 1,
        max_workload_duration_ns: 1_000_000_000,
    }
}
