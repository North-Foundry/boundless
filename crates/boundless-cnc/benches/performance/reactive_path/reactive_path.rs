//! Measure one prepared CNC reactive path tick in cruise and at braking entry.

use std::{error::Error, hint::black_box};

use boundless_benchmark::{
    external::{
        ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult,
        MEASUREMENT_METHODOLOGY_VERSION, run_main,
    },
    measurement::{
        SamplingPlan,
        allocations::{CountingAllocator, measure_operation},
        sample_adaptive_prepared_ns,
    },
    metric::{
        MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
        MetricTolerance, MetricUnit, MetricValue,
    },
};
use boundless_cnc::reactive_path_workload::{Fixture, PERIOD, REQUEST};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

struct ReactivePathBenchmark;

impl ExternalBenchmark for ReactivePathBenchmark {
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-cnc:reactive_path".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Allocations],
        }
    }

    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        let identity = self.identity();
        match measure(request) {
            Ok(metrics) => ExternalResult::passed(&identity, metrics).expect("valid metrics"),
            Err(error) => ExternalResult::failed(&identity, error.to_string()),
        }
    }
}

fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    if request.modes.contains(&MetricMode::Latency) && plan.iterations != 1 {
        return Err("single tick latency requires --iterations 1".into());
    }
    let mut metrics = Vec::new();
    for (name, prime, length, brake_seconds) in [
        ("cruise", 30, 0.0405, 0.),
        ("braking_entry", 40, 0.0405, 0.0005),
        ("bisection_diagnostic", 40, 0.04037, 0.00063),
    ] {
        let prepare = || Fixture::prepare(prime, length);
        // Observe independent copies of the actual primed tracker outside timing.
        let mut histogram = [0_u64; 161];
        for _ in 0..request.settings.batch_size {
            if let Some(probes) = Fixture::preflight(prepare(), brake_seconds) {
                histogram[usize::from(probes)] += 1;
            }
        }
        let invocations = histogram.iter().sum::<u64>();
        let distribution = histogram
            .iter()
            .enumerate()
            .filter(|(_, count)| **count != 0)
            .map(|(probes, count)| format!("{probes}={count}"))
            .collect::<Vec<_>>()
            .join(",");

        for &mode in &request.modes {
            let allocation = mode == MetricMode::Allocations;
            let aggregation = if allocation {
                MetricAggregation::Single
            } else {
                MetricAggregation::Median
            };
            let comparison = MetricComparability::new(
                &request.benchmark_id,
                request.benchmark_version,
                request.implementation_version,
                MEASUREMENT_METHODOLOGY_VERSION,
                mode,
                aggregation,
            )
            .with_parameter("scenario", name)
            .with_parameter("diagnostic_ticks", request.settings.batch_size.to_string())
            .with_parameter("search_invocations", invocations.to_string())
            .with_parameter(
                "probe_histogram",
                if distribution.is_empty() {
                    "none"
                } else {
                    &distribution
                },
            )
            .with_parameter("line_length", length.to_string())
            .with_parameter("direction", "0.6,0.8")
            .with_parameter("axis_limits_v_a_j", "0.6,60,6000;0.8,80,8000")
            .with_parameter("request", REQUEST.to_string())
            .with_parameter("period_ns", PERIOD.as_nanos().to_string())
            .with_parameter("prime_ticks", prime.to_string())
            .with_parameter("warmup", plan.warmup_operations.to_string());
            if allocation {
                for _ in 0..plan.warmup_operations {
                    prepare().advance();
                }
                let mut counts = [0_u64; 3];
                for _ in 0..request.settings.batch_size {
                    let mut fixture = prepare();
                    let ((), counters) = measure_operation(|| black_box(&mut fixture).advance());
                    counts[0] += counters.allocation_count;
                    counts[1] += counters.reallocation_count;
                    counts[2] += counters.deallocation_count;
                }
                for (counter, value) in ["allocations", "reallocations", "deallocations"]
                    .into_iter()
                    .zip(counts)
                {
                    if value != 0 {
                        return Err(format!("{name}: unexpected {counter}: {value}").into());
                    }
                    let definition = MetricDefinition::new(
                        format!("{name}_{counter}"),
                        format!("{name} batch {counter}"),
                        MetricUnit::Count,
                        MetricDirection::LowerIsBetter,
                        MetricTolerance::exact(),
                        comparison
                            .clone()
                            .deterministic()
                            .with_parameter("iterations", request.settings.batch_size.to_string()),
                    )?;
                    metrics.push(MetricValue::from_value(definition, value as f64)?);
                }
            } else {
                let samples = sample_adaptive_prepared_ns(&plan, prepare, |fixture| {
                    black_box(fixture).advance()
                })?;
                if !samples.record.reached_minimum() {
                    return Err(format!("{name}: sampling budget exhausted before minimum").into());
                }
                let definition = MetricDefinition::new(
                    format!("{name}_latency"),
                    format!("{name} tick latency"),
                    MetricUnit::Nanoseconds,
                    MetricDirection::LowerIsBetter,
                    MetricTolerance::default_timing(),
                    comparison
                        .with_parameter("repetitions", plan.min_samples.to_string())
                        .with_parameter("max_samples", plan.max_samples.to_string())
                        .with_parameter("sampling_budget_ns", plan.budget.as_nanos().to_string())
                        .with_parameter(
                            "relative_sample_error",
                            plan.relative_sample_error.to_string(),
                        )
                        .with_parameter("iterations", plan.iterations.to_string()),
                )?;
                metrics.push(
                    MetricValue::from_samples(definition, &samples.samples)?
                        .with_sampling(samples.record),
                );
            }
        }
    }
    Ok(metrics)
}

fn main() {
    if std::env::args().any(|arg| arg == "--request") {
        run_main(ReactivePathBenchmark);
    } else {
        println!("Run reactive_path through boundless-benchmark.");
    }
}
