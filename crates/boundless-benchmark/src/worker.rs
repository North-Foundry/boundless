//! Measurement worker: executes one request entirely inside its process.

use std::fs;
use std::path::Path;

use crate::build::worker_fingerprint;
use crate::config::MeasurementMode;
use crate::measurement::allocations::{self, AllocationCounters};
use crate::measurement::calibrate;
use crate::measurement::latency::measure_latency;
use crate::measurement::throughput::measure_throughput;
use crate::protocol::{
    WORKER_PROTOCOL_VERSION, WorkerFailureKind, WorkerIdentity, WorkerRequest, WorkerResponse,
};
use crate::registry::{
    BenchmarkParameters, BenchmarkRegistry, BenchmarkWorkload, MEASUREMENT_IMPLEMENTATION_VERSION,
    WorkloadSettings,
};
use crate::results::{BenchmarkResult, RepetitionRecord, ResultStatus, ThroughputSummary};
use crate::statistics::{analyze_budget, summarize};
use crate::workloads;

/// Build the registry of workloads compiled into this worker.
pub fn standard_registry() -> Result<BenchmarkRegistry, crate::registry::RegistryError> {
    let mut registry = BenchmarkRegistry::new();
    workloads::register_all(&mut registry)?;
    Ok(registry)
}

/// Execute one request and always return a structured response.
pub fn execute_request(request: &WorkerRequest) -> WorkerResponse {
    let revision = crate::revision::Revision::from_build();
    let identity = WorkerIdentity::current(worker_fingerprint(&revision.commit, None));
    let calibration = calibrate(2_000);
    if request.protocol_version != WORKER_PROTOCOL_VERSION {
        return WorkerResponse::failure(
            identity,
            calibration,
            WorkerFailureKind::InvalidRequest,
            format!(
                "worker protocol {} cannot accept orchestrator protocol {}",
                WORKER_PROTOCOL_VERSION, request.protocol_version
            ),
        );
    }
    let settings = request.settings.clone();
    if let Err(error) = settings.validate() {
        return WorkerResponse::failure(
            identity,
            calibration,
            WorkerFailureKind::InvalidRequest,
            error.to_string(),
        );
    }
    let registry = match standard_registry() {
        Ok(registry) => registry,
        Err(error) => {
            return WorkerResponse::failure(
                identity,
                calibration,
                WorkerFailureKind::Internal,
                error.to_string(),
            );
        }
    };
    let Some(workload) = registry.get(&request.workload_id, request.workload_version) else {
        return WorkerResponse::failure(
            identity,
            calibration,
            WorkerFailureKind::UnsupportedWorkload,
            format!(
                "workload {} version {} is not registered in this worker",
                request.workload_id, request.workload_version
            ),
        );
    };
    if let Err(error) = request
        .parameters
        .validate_against(&workload.descriptor().parameters)
    {
        return WorkerResponse::failure(
            identity,
            calibration,
            WorkerFailureKind::InvalidRequest,
            error.to_string(),
        );
    }
    if request.modes.is_empty()
        || request
            .modes
            .iter()
            .any(|mode| !workload.descriptor().modes.contains(mode))
    {
        return WorkerResponse::failure(
            identity,
            calibration,
            WorkerFailureKind::InvalidRequest,
            "requested measurement mode is not supported by this workload".to_owned(),
        );
    }
    let measurement = measure_workload(
        workload,
        &request.parameters,
        &WorkloadSettings {
            logical_tick_ns: settings.logical_tick_ns,
            execution_budget_ns: settings.execution_budget_ns,
            warmup_operations: settings.warmup_operations,
            iterations: settings.iterations,
            repetitions: settings.repetitions,
            batch_size: settings.batch_size,
            seed: settings.seed,
            max_workload_duration_ns: settings.max_workload_duration_ns,
        },
        &request.modes,
    );
    WorkerResponse {
        protocol_version: WORKER_PROTOCOL_VERSION,
        identity,
        calibration,
        result: Some(measurement),
        error: None,
    }
}

/// Measure one workload across all requested modes.
pub fn measure_workload(
    workload: &dyn BenchmarkWorkload,
    parameters: &BenchmarkParameters,
    settings: &WorkloadSettings,
    modes: &[MeasurementMode],
) -> BenchmarkResult {
    let descriptor = workload.descriptor();
    let mut result = BenchmarkResult {
        workload_id: descriptor.id.clone(),
        workload_version: descriptor.version,
        category: descriptor.category.as_str().to_owned(),
        name: descriptor.name.clone(),
        parameters: parameters.clone(),
        measurement_implementation_version: MEASUREMENT_IMPLEMENTATION_VERSION,
        status: ResultStatus::Passed,
        error: None,
        latency: None,
        throughput: None,
        allocations: None,
        budget: None,
        repetitions: Vec::new(),
        workload: None,
    };
    let mut latency_samples = Vec::new();
    let mut throughput_total_ns = 0u64;
    let mut throughput_total_operations = 0u64;
    let mut allocation_counters = AllocationCounters::default();
    let mut allocation_operations = 0u64;
    let mut max_allocations = 0u64;
    let mut max_bytes = 0u64;
    let mut motion_ns = None;

    for mode in modes {
        if let Err(error) = execute_mode(
            workload,
            parameters,
            settings,
            *mode,
            &mut result,
            &mut latency_samples,
            &mut throughput_total_ns,
            &mut throughput_total_operations,
            &mut allocation_counters,
            &mut allocation_operations,
            &mut max_allocations,
            &mut max_bytes,
            &mut motion_ns,
        ) {
            result.status = ResultStatus::Failed;
            result.error = Some(format!("{mode} measurement failed: {error}"));
            return result;
        }
    }

    if !latency_samples.is_empty() {
        match summarize(&latency_samples) {
            Ok(statistics) => {
                if settings.execution_budget_ns > 0 {
                    result.budget =
                        analyze_budget(&latency_samples, &statistics, settings.execution_budget_ns)
                            .ok();
                }
                result.latency = Some(statistics);
            }
            Err(error) => {
                result.status = ResultStatus::Failed;
                result.error = Some(error.to_string());
                return result;
            }
        }
    }
    if throughput_total_operations > 0 {
        let simulated = motion_ns.map(|motion| motion.saturating_mul(throughput_total_operations));
        result.throughput = Some(ThroughputSummary {
            total_operations: throughput_total_operations,
            total_duration_ns: throughput_total_ns.max(1),
            operations_per_second: throughput_total_operations as f64 * 1_000_000_000.0
                / throughput_total_ns.max(1) as f64,
            mean_ns_per_operation: throughput_total_ns as f64 / throughput_total_operations as f64,
            simulated_motion_ns: simulated,
            realtime_ratio: simulated
                .map(|simulated| simulated as f64 / throughput_total_ns.max(1) as f64),
        });
    }
    if allocation_operations > 0 {
        result.allocations = Some(crate::results::AllocationSummary::from_parts(
            allocation_operations,
            allocation_counters,
            max_allocations,
            max_bytes,
        ));
    }
    result
}

#[allow(clippy::too_many_arguments)]
fn execute_mode(
    workload: &dyn BenchmarkWorkload,
    parameters: &BenchmarkParameters,
    settings: &WorkloadSettings,
    mode: MeasurementMode,
    result: &mut BenchmarkResult,
    latency_samples: &mut Vec<u64>,
    throughput_total_ns: &mut u64,
    throughput_total_operations: &mut u64,
    allocation_counters: &mut AllocationCounters,
    allocation_operations: &mut u64,
    max_allocations: &mut u64,
    max_bytes: &mut u64,
    motion_ns: &mut Option<u64>,
) -> Result<(), crate::registry::BenchmarkError> {
    for repetition in 0..settings.repetitions {
        let mut prepared = workload.prepare(parameters, settings)?;
        for _ in 0..settings.warmup_operations {
            prepared.operation()?;
        }
        if settings.warmup_operations > 0 {
            prepared.verify()?;
        }
        if motion_ns.is_none() {
            *motion_ns = prepared.motion_duration_per_operation_ns();
        }
        let iterations = settings
            .iterations
            .min(prepared.operation_limit().unwrap_or(u64::MAX));
        if iterations == 0 {
            return Err(crate::registry::BenchmarkError::new(
                "workload reports a zero operation limit",
            ));
        }
        match mode {
            MeasurementMode::Latency => {
                let samples = measure_latency(prepared.as_mut(), iterations)?;
                prepared.verify()?;
                let statistics = summarize(&samples)
                    .map_err(|error| crate::registry::BenchmarkError::new(error.to_string()))?;
                latency_samples.extend_from_slice(&samples);
                result.repetitions.push(RepetitionRecord::Latency {
                    repetition,
                    warmup_operations: settings.warmup_operations,
                    measured_operations: iterations,
                    statistics,
                });
            }
            MeasurementMode::Throughput => {
                let measurement =
                    measure_throughput(prepared.as_mut(), iterations, settings.batch_size)?;
                prepared.verify()?;
                *throughput_total_ns = throughput_total_ns.saturating_add(measurement.duration_ns);
                *throughput_total_operations =
                    throughput_total_operations.saturating_add(measurement.operations);
                result.repetitions.push(RepetitionRecord::Throughput {
                    repetition,
                    warmup_operations: settings.warmup_operations,
                    measurement,
                    simulated_motion_ns: motion_ns
                        .map(|motion| motion.saturating_mul(measurement.operations)),
                });
            }
            MeasurementMode::Allocations => {
                let mut summary_counters = AllocationCounters::default();
                let mut operations = 0u64;
                let mut maximum = 0u64;
                let mut maximum_bytes = 0u64;
                for _ in 0..iterations {
                    let (outcome, delta) = allocations::measure_operation(|| prepared.operation());
                    outcome?;
                    summary_counters.allocation_count = summary_counters
                        .allocation_count
                        .saturating_add(delta.allocation_count);
                    summary_counters.zero_initialized_count = summary_counters
                        .zero_initialized_count
                        .saturating_add(delta.zero_initialized_count);
                    summary_counters.reallocation_count = summary_counters
                        .reallocation_count
                        .saturating_add(delta.reallocation_count);
                    summary_counters.deallocation_count = summary_counters
                        .deallocation_count
                        .saturating_add(delta.deallocation_count);
                    summary_counters.allocated_bytes = summary_counters
                        .allocated_bytes
                        .saturating_add(delta.allocated_bytes);
                    summary_counters.reallocated_bytes = summary_counters
                        .reallocated_bytes
                        .saturating_add(delta.reallocated_bytes);
                    summary_counters.deallocated_bytes = summary_counters
                        .deallocated_bytes
                        .saturating_add(delta.deallocated_bytes);
                    operations += 1;
                    maximum = maximum.max(delta.allocation_count);
                    maximum_bytes = maximum_bytes.max(
                        delta
                            .allocated_bytes
                            .saturating_add(delta.reallocated_bytes),
                    );
                }
                prepared.verify()?;
                allocation_counters.allocation_count = allocation_counters
                    .allocation_count
                    .saturating_add(summary_counters.allocation_count);
                allocation_counters.zero_initialized_count = allocation_counters
                    .zero_initialized_count
                    .saturating_add(summary_counters.zero_initialized_count);
                allocation_counters.reallocation_count = allocation_counters
                    .reallocation_count
                    .saturating_add(summary_counters.reallocation_count);
                allocation_counters.deallocation_count = allocation_counters
                    .deallocation_count
                    .saturating_add(summary_counters.deallocation_count);
                allocation_counters.allocated_bytes = allocation_counters
                    .allocated_bytes
                    .saturating_add(summary_counters.allocated_bytes);
                allocation_counters.reallocated_bytes = allocation_counters
                    .reallocated_bytes
                    .saturating_add(summary_counters.reallocated_bytes);
                allocation_counters.deallocated_bytes = allocation_counters
                    .deallocated_bytes
                    .saturating_add(summary_counters.deallocated_bytes);
                *allocation_operations = allocation_operations.saturating_add(operations);
                *max_allocations = (*max_allocations).max(maximum);
                *max_bytes = (*max_bytes).max(maximum_bytes);
                result.repetitions.push(RepetitionRecord::Allocations {
                    repetition,
                    warmup_operations: settings.warmup_operations,
                    summary: crate::results::AllocationSummary::from_parts(
                        operations,
                        summary_counters,
                        maximum,
                        maximum_bytes,
                    ),
                });
            }
        }
        if let Some(details) = prepared.details() {
            result.workload = Some(details);
        }
    }
    Ok(())
}

/// Read, execute, and write one worker request/response pair.
pub fn run_worker_file(request_path: &Path, response_path: &Path) -> Result<(), WorkerIoError> {
    let request_text = fs::read_to_string(request_path)?;
    let request: WorkerRequest = serde_json::from_str(&request_text)?;
    let response = execute_request(&request);
    let response_text = serde_json::to_string_pretty(&response)?;
    fs::write(response_path, response_text)?;
    Ok(())
}

/// Failure to exchange a worker request or response document.
#[derive(Debug, thiserror::Error)]
pub enum WorkerIoError {
    #[error("worker request/response I/O failed: {0}")]
    Io(#[from] std::io::Error),
    #[error("worker protocol document is invalid: {0}")]
    Json(#[from] serde_json::Error),
}

impl Default for WorkerIdentity {
    fn default() -> Self {
        let revision = crate::revision::Revision::from_build();
        Self::current(worker_fingerprint(&revision.commit, None))
    }
}
