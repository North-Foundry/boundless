//! Benchmark compilation from a pre-parsed G-code program.

use std::{error::Error, hint::black_box};

use boundless_benchmark::external::{
    ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult,
    MEASUREMENT_METHODOLOGY_VERSION, run_main,
};
use boundless_benchmark::measurement::allocations::{CountingAllocator, sample_allocations};
use boundless_benchmark::measurement::{SamplingPlan, sample_adaptive_average_ns};
use boundless_benchmark::metric::{
    MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
    MetricSummary, MetricTolerance, MetricUnit, MetricValue,
};
use boundless_compiler::compile;
use boundless_compiler::gcode::{
    Arguments, Dialect, Instruction, InstructionDefinition, InstructionError, Parameter, Parser,
};

const BENCHMARK_IDENTIFIER: &str = "boundless-compiler:compile_gcode";
const HOST_IMPORT_NAME: &str = "benchmark.dispatch";

#[global_allocator]
static COUNTING_ALLOCATOR: CountingAllocator = CountingAllocator;

struct ModalEvent(InstructionDefinition);

impl Instruction<()> for ModalEvent {
    /**
     * Return the application-defined modal instruction schema.
     */
    fn definition(&self) -> &InstructionDefinition {
        &self.0
    }

    /**
     * Reject dispatch because this fixture measures compilation only.
     */
    fn execute(&self, _: &Arguments, _: &mut ()) -> Result<(), InstructionError> {
        Err(InstructionError::new(
            "fixture.unexpected_dispatch",
            "compilation must not execute a handler",
        ))
    }
}

struct CompileGcodeBenchmark;

impl ExternalBenchmark for CompileGcodeBenchmark {
    /**
     * Describe the benchmark identity and supported measurement families.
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
     * Collect both program sizes and report fixture or sampling errors.
     */
    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        let identity = self.identity();
        match run_workloads(request, &identity) {
            Ok(metrics) => {
                ExternalResult::passed(&identity, metrics).expect("valid compile metrics")
            }
            Err(error) => ExternalResult::failed(&identity, error.to_string()),
        }
    }
}

/**
 * Compile verified modal fixtures with the request's timing and allocation plan.
 */
fn run_workloads(
    request: &ExternalRequest,
    identity: &ExternalBenchmarkIdentity,
) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let dialect = Dialect::builder("benchmark-events")
        .instruction(ModalEvent(
            InstructionDefinition::builder("M36")
                .modal_group("event")
                .implicit_modal()
                .parameter(Parameter::integer("E").required())
                .parameter(Parameter::decimal("P").required())
                .build()?,
        ))
        .build()?;
    let sampling_plan = SamplingPlan::from_settings(&request.settings);
    let mut metrics = Vec::new();

    for (workload_size, default_block_count) in [("short", 32), ("long", 1024)] {
        let parameter_name = format!("{workload_size}_blocks");
        let block_count = match request.parameters.get(&parameter_name) {
            None => default_block_count,
            Some(value) => value
                .as_integer()
                .and_then(|block_count| usize::try_from(block_count).ok())
                .filter(|block_count| (1..=16_384).contains(block_count))
                .ok_or_else(|| format!("{parameter_name} must be an integer in 1..=16384"))?,
        };
        let source_text = format!("M36 E1 P0.5\n{}", "E2 P1.25\n".repeat(block_count - 1));
        let source_program = Parser::new().parse(&source_text)?;
        let compiled_program = compile(&source_program, &dialect, HOST_IMPORT_NAME)?;
        if compiled_program.invocations().len() != block_count
            || compiled_program.bytecode().instructions().len() != 2 * block_count + 1
            || compiled_program.invocations()[block_count - 1].span.line() != block_count
        {
            return Err(
                format!("unexpected compilation result for {workload_size} fixture").into(),
            );
        }
        drop(compiled_program);

        let compile_program = || {
            black_box(
                compile(
                    black_box(&source_program),
                    black_box(&dialect),
                    HOST_IMPORT_NAME,
                )
                .expect("fixture compiles"),
            );
        };
        let metric_comparability = |mode, aggregation| {
            MetricComparability::new(
                BENCHMARK_IDENTIFIER,
                identity.benchmark_version,
                identity.implementation_version,
                MEASUREMENT_METHODOLOGY_VERSION,
                mode,
                aggregation,
            )
            .with_parameter("fixture", "modal_event_with_integer_and_decimal")
            .with_parameter("source_bytes", source_text.len().to_string())
            .with_parameter("blocks", block_count.to_string())
            .with_parameter("warmup", sampling_plan.warmup_operations.to_string())
            .with_parameter("iterations", sampling_plan.iterations.to_string())
        };

        if request.modes.contains(&MetricMode::Latency) {
            let timings = sample_adaptive_average_ns(&sampling_plan, compile_program)?;
            let definition = MetricDefinition::new(
                format!("{workload_size}_compile_ns"),
                format!("{workload_size} compilation latency"),
                MetricUnit::Nanoseconds,
                MetricDirection::LowerIsBetter,
                MetricTolerance::default_timing(),
                metric_comparability(MetricMode::Latency, MetricAggregation::Median)
                    .with_parameter("repetitions", sampling_plan.min_samples.to_string())
                    .with_parameter("max_samples", sampling_plan.max_samples.to_string())
                    .with_parameter(
                        "sampling_budget_ns",
                        sampling_plan.budget.as_nanos().to_string(),
                    )
                    .with_parameter(
                        "relative_sample_error_target",
                        sampling_plan.relative_sample_error.to_string(),
                    ),
            )?;
            let metric_summary =
                MetricSummary::from_samples(&timings.samples, MetricAggregation::Median)?;
            metrics.push(
                MetricValue::new(definition, metric_summary)?
                    .with_observations(timings.samples)
                    .with_sampling(timings.record),
            );
        }

        if request.modes.contains(&MetricMode::Allocations) {
            let allocation_snapshot = sample_allocations(
                sampling_plan.warmup_operations,
                sampling_plan.iterations,
                compile_program,
            )?;
            for (metric_identifier, name, unit, value) in [
                (
                    "allocation_calls",
                    "allocation calls",
                    MetricUnit::Count,
                    allocation_snapshot.allocations_per_operation(sampling_plan.iterations),
                ),
                (
                    "requested_bytes",
                    "requested bytes",
                    MetricUnit::Bytes,
                    allocation_snapshot.bytes_per_operation(sampling_plan.iterations),
                ),
            ] {
                let definition = MetricDefinition::new(
                    format!("{workload_size}_{metric_identifier}"),
                    format!("{workload_size} compilation {name}"),
                    unit,
                    MetricDirection::LowerIsBetter,
                    MetricTolerance::exact(),
                    metric_comparability(MetricMode::Allocations, MetricAggregation::Single)
                        .deterministic(),
                )?;
                metrics.push(MetricValue::new(
                    definition,
                    MetricSummary::from_value(value)?,
                )?);
            }
        }
    }
    Ok(metrics)
}

/**
 * Run this workload through the shared worker protocol.
 */
fn main() {
    run_main(CompileGcodeBenchmark);
}
