//! Benchmark successful CNC program reads from warm local files.

use std::error::Error;
use std::fs;
use std::hint::black_box;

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
use boundless_benchmark::worktree::TemporaryDirectory;
use boundless_storage::{MAX_SOURCE, Storage};

const BENCHMARK_ID: &str = "boundless-storage:program_read";

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

struct ProgramReadBenchmark;

impl ExternalBenchmark for ProgramReadBenchmark {
    /**
     * Describe the supported measurement families.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: BENCHMARK_ID.into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Allocations],
        }
    }

    /**
     * Collect each workload or report fixture and measurement failures.
     */
    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        let identity = self.identity();
        match run_workloads(request, &identity) {
            Ok(metrics) => ExternalResult::passed(&identity, metrics).expect("valid read metrics"),
            Err(error) => ExternalResult::failed(&identity, error.to_string()),
        }
    }
}

/**
 * Prepare verified UTF-8 fixtures and measure reads through the public API.
 */
fn run_workloads(
    request: &ExternalRequest,
    identity: &ExternalBenchmarkIdentity,
) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let fixtures = TemporaryDirectory::create()?;
    let system = fixtures.path().join("system");
    let user = fixtures.path().join("user");
    fs::create_dir(&system)?;
    fs::create_dir(&user)?;
    let storage = Storage::new(&system, &user)?;
    let plan = SamplingPlan::from_settings(&request.settings);
    let mut metrics = Vec::new();
    for (size, default_bytes) in [("small", 4096), ("large", MAX_SOURCE)] {
        let key = format!("{size}_bytes");
        let bytes = match request.parameters.get(&key) {
            None => default_bytes,
            Some(value) => value
                .as_integer()
                .and_then(|bytes| usize::try_from(bytes).ok())
                .filter(|bytes| (1..=MAX_SOURCE).contains(bytes))
                .ok_or_else(|| format!("{key} must be an integer in 1..={MAX_SOURCE}"))?,
        };
        let mut source = "G90\n".repeat(bytes.div_ceil(4));
        source.truncate(bytes);
        for (layout, directory, depth) in [("direct", "", 0), ("nested", "jobs/day/shift/", 3)] {
            let relative = format!("{directory}{size}.bl");
            let file = user.join(&relative);
            fs::create_dir_all(user.join(directory))?;
            fs::write(file, &source)?;
            let path = format!("user/{relative}");
            if storage.read(&path)? != source {
                return Err(format!("fixture read differs from source for {path}").into());
            }
            let operation = || {
                black_box(
                    storage
                        .read(black_box(&path))
                        .expect("fixture read succeeds"),
                );
            };
            let id = format!("{size}_{layout}");
            let comparability = |mode, aggregation| {
                MetricComparability::new(
                    BENCHMARK_ID,
                    identity.benchmark_version,
                    identity.implementation_version,
                    MEASUREMENT_METHODOLOGY_VERSION,
                    mode,
                    aggregation,
                )
                .with_parameter("source_bytes", bytes.to_string())
                .with_parameter("directory_depth", depth.to_string())
                .with_parameter("relative_path", &relative)
                .with_parameter("fixture", "warm_local_temporary_file")
                .with_parameter("warmup", plan.warmup_operations.to_string())
                .with_parameter("iterations", plan.iterations.to_string())
            };
            if request.modes.contains(&MetricMode::Latency) {
                let samples = sample_adaptive_average_ns(&plan, operation)?;
                let definition = MetricDefinition::new(
                    format!("{id}_read_ns"),
                    format!("{size} {layout} read latency"),
                    MetricUnit::Nanoseconds,
                    MetricDirection::LowerIsBetter,
                    MetricTolerance::default_timing(),
                    comparability(MetricMode::Latency, MetricAggregation::Median)
                        .with_parameter("repetitions", plan.min_samples.to_string())
                        .with_parameter("max_samples", plan.max_samples.to_string())
                        .with_parameter("sampling_budget_ns", plan.budget.as_nanos().to_string())
                        .with_parameter(
                            "relative_sample_error_target",
                            plan.relative_sample_error.to_string(),
                        ),
                )?;
                let summary =
                    MetricSummary::from_samples(&samples.samples, MetricAggregation::Median)?;
                metrics.push(
                    MetricValue::new(definition, summary)?
                        .with_observations(samples.samples)
                        .with_sampling(samples.record),
                );
            }
            if request.modes.contains(&MetricMode::Allocations) {
                let snapshot =
                    sample_allocations(plan.warmup_operations, plan.iterations, operation)?;
                for (suffix, name, unit, value) in [
                    (
                        "allocation_calls",
                        "allocation calls",
                        MetricUnit::Count,
                        snapshot.allocations_per_operation(plan.iterations),
                    ),
                    (
                        "requested_bytes",
                        "requested bytes",
                        MetricUnit::Bytes,
                        snapshot.bytes_per_operation(plan.iterations),
                    ),
                ] {
                    let definition = MetricDefinition::new(
                        format!("{id}_{suffix}"),
                        format!("{size} {layout} {name} per read"),
                        unit,
                        MetricDirection::LowerIsBetter,
                        MetricTolerance::exact(),
                        comparability(MetricMode::Allocations, MetricAggregation::Single)
                            .deterministic(),
                    )?;
                    metrics.push(MetricValue::new(
                        definition,
                        MetricSummary::from_value(value)?,
                    )?);
                }
            }
        }
    }
    Ok(metrics)
}

/**
 * Execute the crate-owned benchmark through the shared worker protocol.
 */
fn main() {
    run_main(ProgramReadBenchmark);
}
