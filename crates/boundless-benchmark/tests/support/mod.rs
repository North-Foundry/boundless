//! Shared typed result fixtures for benchmark infrastructure tests.

use boundless_benchmark::build::BuildProvenance;
use boundless_benchmark::config::{BenchmarkConfig, MeasurementMode, Profile};
use boundless_benchmark::definition::{HEAD_CHECKPOINT, ResolvedMeasurement};
use boundless_benchmark::environment::Environment;
use boundless_benchmark::measurement::throughput::ThroughputMeasurement;
use boundless_benchmark::registry::{
    BenchmarkParameters, MEASUREMENT_IMPLEMENTATION_VERSION, WorkloadSettings,
};
use boundless_benchmark::results::{
    AllocationSummary, BenchmarkResult, BenchmarkRun, CheckpointResult, CheckpointStatus,
    DefinitionResult, RepetitionRecord, ResultStatus, RunConfiguration, SCHEMA_VERSION,
    ThroughputSummary,
};
use boundless_benchmark::revision::Revision;
use boundless_benchmark::statistics::{BudgetSummary, LatencyStatistics};

pub const COMMIT: &str = "0123456789abcdef0123456789abcdef01234567";

pub fn configuration(commit: &str, dirty: bool) -> BuildProvenance {
    BuildProvenance {
        base_commit: commit.to_owned(),
        dirty_fingerprint: dirty.then(|| "dirty-fingerprint".to_owned()),
        worker_fingerprint: "worker-fingerprint".to_owned(),
        worker_protocol_version: 1,
        toolchain: Some("rustc test".to_owned()),
        target: Some("test-target".to_owned()),
        profile: "release".to_owned(),
        features: Vec::new(),
    }
}

pub fn measurement(
    workload_id: &str,
    median_ns: u64,
    allocations_per_operation: u64,
    operations_per_second: f64,
) -> BenchmarkResult {
    let statistics = LatencyStatistics {
        sample_count: 100,
        min_ns: median_ns.saturating_sub(100),
        mean_ns: median_ns as f64,
        stddev_ns: 10.0,
        median_ns,
        p90_ns: Some(median_ns + 10),
        p95_ns: Some(median_ns + 20),
        p99_ns: Some(median_ns + 30),
        p999_ns: None,
        max_observed_ns: median_ns + 100,
    };
    let allocation_count = allocations_per_operation * 100;
    let allocations = AllocationSummary {
        measurement_operations: 100,
        allocation_count,
        zero_initialized_count: 0,
        reallocation_count: 0,
        deallocation_count: 0,
        allocated_bytes: allocation_count * 32,
        reallocated_bytes: 0,
        deallocated_bytes: 0,
        net_requested_bytes: (allocation_count * 32) as i64,
        max_allocations_per_operation: allocations_per_operation,
        max_bytes_per_operation: allocations_per_operation * 32,
    };
    let throughput_measurement = ThroughputMeasurement {
        operations: 100,
        duration_ns: ((100.0 / operations_per_second) * 1_000_000_000.0) as u64,
    };
    BenchmarkResult {
        workload_id: workload_id.to_owned(),
        workload_version: 1,
        category: "mathematics".to_owned(),
        name: "test measurement".to_owned(),
        parameters: BenchmarkParameters::new().with("axis_count", 3_i64),
        measurement_implementation_version: MEASUREMENT_IMPLEMENTATION_VERSION,
        status: ResultStatus::Passed,
        error: None,
        latency: Some(statistics.clone()),
        throughput: Some(ThroughputSummary {
            total_operations: 100,
            total_duration_ns: throughput_measurement.duration_ns,
            operations_per_second,
            mean_ns_per_operation: throughput_measurement.duration_ns as f64 / 100.0,
            simulated_motion_ns: None,
            realtime_ratio: None,
        }),
        allocations: Some(allocations.clone()),
        budget: Some(BudgetSummary {
            limit_ns: 1_000_000,
            overrun_count: 0,
            overrun_ratio: 0.0,
            p50_utilization_percent: median_ns as f64 / 10_000.0,
            p95_utilization_percent: Some((median_ns + 20) as f64 / 10_000.0),
            p99_utilization_percent: Some((median_ns + 30) as f64 / 10_000.0),
            p999_utilization_percent: None,
            max_utilization_percent: (median_ns + 100) as f64 / 10_000.0,
            p50_remaining_ns: 1_000_000 - median_ns,
            p95_remaining_ns: Some(1_000_000 - median_ns - 20),
            p99_remaining_ns: Some(1_000_000 - median_ns - 30),
            p999_remaining_ns: None,
            max_remaining_ns: 1_000_000 - median_ns - 100,
        }),
        repetitions: vec![
            RepetitionRecord::Latency {
                repetition: 0,
                warmup_operations: 10,
                measured_operations: 100,
                statistics,
            },
            RepetitionRecord::Throughput {
                repetition: 0,
                warmup_operations: 10,
                measurement: throughput_measurement,
                simulated_motion_ns: None,
            },
            RepetitionRecord::Allocations {
                repetition: 0,
                warmup_operations: 10,
                summary: allocations,
            },
        ],
        workload: None,
    }
}

pub fn definition(measurement: BenchmarkResult) -> DefinitionResult {
    DefinitionResult {
        file: "testing/benchmarks/test.bldb".to_owned(),
        digest: "0123456789abcdef".to_owned(),
        title: "Test definition".to_owned(),
        description: "Synthetic fixture for infrastructure tests.".to_owned(),
        workload_id: measurement.workload_id.clone(),
        workload_version: measurement.workload_version,
        parameters: measurement.parameters.clone(),
        measurement: ResolvedMeasurement {
            settings: WorkloadSettings {
                logical_tick_ns: 1_000_000,
                execution_budget_ns: 1_000_000,
                warmup_operations: 10,
                iterations: 100,
                repetitions: 1,
                batch_size: 10,
                seed: 1,
                max_workload_duration_ns: 60_000_000_000,
            },
            modes: vec![
                MeasurementMode::Latency,
                MeasurementMode::Throughput,
                MeasurementMode::Allocations,
            ],
        },
        checkpoints: vec![CheckpointResult {
            name: HEAD_CHECKPOINT.to_owned(),
            git_reference: HEAD_CHECKPOINT.to_owned(),
            resolved_commit: Some(COMMIT.to_owned()),
            annotation: None,
            comment: None,
            status: CheckpointStatus::Measured,
            provenance: Some(configuration(COMMIT, false)),
            measurement: Some(measurement),
            error: None,
        }],
    }
}

pub fn run(run_id: &str, definition: DefinitionResult) -> BenchmarkRun {
    let config = BenchmarkConfig::for_profile(Profile::Smoke);
    BenchmarkRun {
        schema_version: SCHEMA_VERSION,
        run_id: run_id.to_owned(),
        created_at: "2026-12-08T12:00:00Z".to_owned(),
        benchmark_tool_version: "test".to_owned(),
        orchestrator_revision: Revision {
            commit: COMMIT.to_owned(),
            object_format: Some("sha1".to_owned()),
            branch: Some("main".to_owned()),
            dirty: false,
            known: true,
        },
        environment: Environment::collect("test-environment").expect("environment"),
        configuration: RunConfiguration::from(&config),
        calibration: None,
        definitions: vec![definition],
    }
}
