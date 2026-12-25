//! Measure command production through the runtime's public API.

extern crate boundless_standard;

use std::{
    error::Error,
    hint::black_box,
    sync::Arc,
    time::{Duration, Instant},
};

use boundless_benchmark::external::{
    ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult,
    MEASUREMENT_METHODOLOGY_VERSION, run_main,
};
use boundless_benchmark::measurement::allocations::{CountingAllocator, sample_allocations};
use boundless_benchmark::measurement::sampling::{elapsed_ns, validate_plan};
use boundless_benchmark::measurement::{SamplingPlan, sample_adaptive_average_ns};
use boundless_benchmark::metric::{
    MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
    MetricSummary, MetricTolerance, MetricUnit, MetricValue,
};
use boundless_runtime::{Limits, Program, Runtime, run};
use boundless_standard::dialects::standard;

const BENCHMARK_IDENTIFIER: &str = "boundless-runtime:motion_producer";
const INITIAL_POSITION: [f64; 3] = [0.0; 3];
const LIMITS: Limits = Limits {
    velocity: 50.0,
    acceleration: 200.0,
    jerk: 4000.0,
    cycle: Duration::from_millis(1),
};

#[global_allocator]
static COUNTING_ALLOCATOR: CountingAllocator = CountingAllocator;

struct MotionProducerBenchmark;

impl ExternalBenchmark for MotionProducerBenchmark {
    /**
     * Describe the producer workload and the supported measurement modes.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: BENCHMARK_IDENTIFIER.into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Allocations],
        }
    }

    /**
     * Verify fixtures before measuring both program sizes.
     */
    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        let identity = self.identity();
        match measure_workloads(request, &identity) {
            Ok(metrics) => ExternalResult::passed(&identity, metrics).expect("valid metrics"),
            Err(error) => ExternalResult::failed(&identity, error.to_string()),
        }
    }
}

/**
 * Verify ordered, finite commands and the exact endpoint outside sampling.
 */
fn verify_program(program: &Arc<Program>, move_count: usize) -> Result<usize, Box<dyn Error>> {
    let mut command_count = 0;
    let mut previous = INITIAL_POSITION;
    let mut valid = true;
    run(
        Arc::clone(program),
        &INITIAL_POSITION,
        LIMITS,
        |positions| {
            command_count += 1;
            if positions.len() != previous.len()
                || positions
                    .iter()
                    .zip(previous)
                    .any(|(&current, previous)| !current.is_finite() || current < previous - 1e-10)
            {
                valid = false;
                return false;
            }
            previous.copy_from_slice(positions);
            command_count < 100_000
        },
    )?;
    let distance = move_count as f64;
    if !valid
        || command_count <= move_count
        || command_count == 100_000
        || previous != [distance, distance * 0.5, 0.0]
    {
        return Err(format!("invalid command sequence for {move_count} moves").into());
    }
    Ok(command_count)
}

/**
 * Timestamp public callback entries in a separate pass. Keep the first
 * command and intervals between consecutive commands in distinct samples.
 */
fn record_command_times(
    program: &Arc<Program>,
    expected_commands: usize,
    first_commands: &mut Vec<f64>,
    command_intervals: &mut Vec<f64>,
) -> Result<(), Box<dyn Error>> {
    let start = Instant::now();
    let mut previous = None;
    let mut command_count = 0;
    run(
        Arc::clone(program),
        &INITIAL_POSITION,
        LIMITS,
        |positions| {
            let timestamp = elapsed_ns(start);
            match previous.replace(timestamp) {
                Some(previous) => command_intervals.push((timestamp - previous) as f64),
                None => first_commands.push(timestamp as f64),
            }
            command_count += 1;
            black_box(positions);
            command_count <= expected_commands
        },
    )?;
    if command_count != expected_commands {
        return Err("command count changed during interval measurement".into());
    }
    Ok(())
}

/**
 * Report independent per-repetition medians for startup and upper percentiles
 * for callback intervals. Use a smaller plan for this instrumented pass.
 */
fn measure_command_delivery(
    program: &Arc<Program>,
    command_count: usize,
    workload: &str,
    plan: &SamplingPlan,
    comparability: MetricComparability,
) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let plan = plan.scaled(1, 8);
    validate_plan(plan.warmup_operations, plan.iterations, plan.min_samples)?;
    let interval_capacity = usize::try_from(plan.iterations)?
        .max(usize::try_from(plan.warmup_operations)?)
        .checked_mul(command_count - 1)
        .ok_or("command interval capacity overflow")?;
    let mut first_commands = Vec::new();
    let mut command_intervals = Vec::new();
    first_commands.try_reserve_exact(interval_capacity / (command_count - 1))?;
    command_intervals.try_reserve_exact(interval_capacity)?;
    let mut first_observations = Vec::new();
    let mut interval_p95_observations = Vec::new();
    let mut interval_p99_observations = Vec::new();
    for _ in 0..plan.min_samples {
        for _ in 0..plan.warmup_operations {
            record_command_times(
                program,
                command_count,
                &mut first_commands,
                &mut command_intervals,
            )?;
        }
        first_commands.clear();
        command_intervals.clear();
        for _ in 0..plan.iterations {
            record_command_times(
                program,
                command_count,
                &mut first_commands,
                &mut command_intervals,
            )?;
        }
        let first = MetricSummary::from_samples(&first_commands, MetricAggregation::Median)?;
        let intervals = MetricSummary::from_samples(&command_intervals, MetricAggregation::Median)?;
        first_observations.push(first.median);
        if let Some(percentile) = intervals.p95 {
            interval_p95_observations.push(percentile);
        }
        if let Some(percentile) = intervals.p99 {
            interval_p99_observations.push(percentile);
        }
        first_commands.clear();
        command_intervals.clear();
    }

    let comparability = comparability
        .with_parameter("warmup", plan.warmup_operations.to_string())
        .with_parameter("iterations", plan.iterations.to_string())
        .with_parameter("repetitions", plan.min_samples.to_string())
        .with_parameter("run_scale", "1/8")
        .with_parameter("instrumentation", "callback_entry_monotonic_clock");
    let mut metrics = Vec::new();
    for (identifier, name, observations) in [
        (
            "first_command_ns",
            "time to first command",
            first_observations,
        ),
        (
            "command_interval_p95_ns",
            "p95 callback interval",
            interval_p95_observations,
        ),
        (
            "command_interval_p99_ns",
            "p99 callback interval",
            interval_p99_observations,
        ),
    ] {
        if !observations.is_empty() {
            let definition = MetricDefinition::new(
                format!("{workload}_{identifier}"),
                format!("{workload} {name}"),
                MetricUnit::Nanoseconds,
                MetricDirection::LowerIsBetter,
                MetricTolerance::default_timing(),
                comparability.clone(),
            )?;
            metrics.push(MetricValue::from_samples(definition, &observations)?);
        }
    }
    Ok(metrics)
}

/**
 * Measure complete producer calls against precompiled programs.
 */
fn measure_workloads(
    request: &ExternalRequest,
    identity: &ExternalBenchmarkIdentity,
) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    let mut metrics = Vec::new();
    let axes = ["X", "Y", "Z"].map(str::to_owned);
    let runtime = Runtime::new(&axes, standard)?;

    for (workload, default_move_count) in [("short", 3), ("long", 96)] {
        let parameter_name = format!("{workload}_moves");
        let move_count = match request.parameters.get(&parameter_name) {
            None => default_move_count,
            Some(value) => value
                .as_integer()
                .and_then(|count| usize::try_from(count).ok())
                .filter(|count| (1..=512).contains(count))
                .ok_or_else(|| format!("{parameter_name} must be an integer in 1..=512"))?,
        };
        let source = format!(
            "G91\nG01 X1 Y0.5 F1200\n{}",
            "X1 Y0.5\n".repeat(move_count - 1)
        );
        let program = Arc::new(runtime.compile(&source)?);
        let command_count = verify_program(&program, move_count)?;
        let produce_commands = || {
            run(
                Arc::clone(&program),
                &INITIAL_POSITION,
                LIMITS,
                |positions| {
                    black_box(positions);
                    true
                },
            )
            .expect("verified producer workload");
        };
        let comparability = |mode, aggregation| {
            MetricComparability::new(
                BENCHMARK_IDENTIFIER,
                identity.benchmark_version,
                identity.implementation_version,
                MEASUREMENT_METHODOLOGY_VERSION,
                mode,
                aggregation,
            )
            .with_parameter("geometry", "incremental_collinear_xy")
            .with_parameter("axes", axes.len().to_string())
            .with_parameter("moves", move_count.to_string())
            .with_parameter("commands", command_count.to_string())
            .with_parameter("feed_mm_per_minute", "1200")
            .with_parameter("cycle_ns", LIMITS.cycle.as_nanos().to_string())
            .with_parameter("velocity", LIMITS.velocity.to_string())
            .with_parameter("acceleration", LIMITS.acceleration.to_string())
            .with_parameter("jerk", LIMITS.jerk.to_string())
            .with_parameter("warmup", plan.warmup_operations.to_string())
            .with_parameter("iterations", plan.iterations.to_string())
        };
        if request.modes.contains(&MetricMode::Latency) {
            let timing = sample_adaptive_average_ns(&plan, produce_commands)?;
            let timing_comparability =
                comparability(MetricMode::Latency, MetricAggregation::Median)
                    .with_parameter("repetitions", plan.min_samples.to_string())
                    .with_parameter("max_samples", plan.max_samples.to_string())
                    .with_parameter("sampling_budget_ns", plan.budget.as_nanos().to_string())
                    .with_parameter(
                        "relative_sample_error_target",
                        plan.relative_sample_error.to_string(),
                    );
            for (identifier, name, divisor) in [
                ("run_ns", "complete producer run time", 1.0),
                (
                    "amortized_command_ns",
                    "amortized time per command",
                    command_count as f64,
                ),
            ] {
                let definition = MetricDefinition::new(
                    format!("{workload}_{identifier}"),
                    format!("{workload} {name}"),
                    MetricUnit::Nanoseconds,
                    MetricDirection::LowerIsBetter,
                    MetricTolerance::default_timing(),
                    timing_comparability.clone(),
                )?;
                let observations: Vec<_> = timing
                    .samples
                    .iter()
                    .map(|sample| sample / divisor)
                    .collect();
                metrics.push(
                    MetricValue::from_samples(definition, &observations)?
                        .with_sampling(timing.record.clone()),
                );
            }
            metrics.extend(measure_command_delivery(
                &program,
                command_count,
                workload,
                &plan,
                comparability(MetricMode::Latency, MetricAggregation::Median),
            )?);
        }
        if request.modes.contains(&MetricMode::Allocations) {
            let allocations =
                sample_allocations(plan.warmup_operations, plan.iterations, produce_commands)?;
            for (identifier, name, unit, value) in [
                (
                    "allocation_calls",
                    "allocation calls",
                    MetricUnit::Count,
                    allocations.allocations_per_operation(plan.iterations),
                ),
                (
                    "requested_bytes",
                    "requested bytes",
                    MetricUnit::Bytes,
                    allocations.bytes_per_operation(plan.iterations),
                ),
            ] {
                let definition = MetricDefinition::new(
                    format!("{workload}_{identifier}"),
                    format!("{workload} {name} per run"),
                    unit,
                    MetricDirection::LowerIsBetter,
                    MetricTolerance::exact(),
                    comparability(MetricMode::Allocations, MetricAggregation::Single)
                        .deterministic(),
                )?;
                metrics.push(MetricValue::from_value(definition, value)?);
            }
        }
    }
    Ok(metrics)
}

/**
 * Run this benchmark through the shared worker protocol.
 */
fn main() {
    run_main(MotionProducerBenchmark);
}
