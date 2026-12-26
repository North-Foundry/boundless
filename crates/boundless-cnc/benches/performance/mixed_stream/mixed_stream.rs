//! Measure mixed operation ticks and settled handoffs.

extern crate boundless_runtime;
extern crate boundless_standard;

use boundless_benchmark::{
    external::{
        ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult,
        MEASUREMENT_METHODOLOGY_VERSION, run_main,
    },
    measurement::{SamplingPlan, allocations::CountingAllocator, sample_adaptive_average_ns},
    metric::{
        MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
        MetricTolerance, MetricUnit, MetricValue,
    },
};
mod trial;
use trial::{PAIRS, WINDOW, execute};
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

struct Benchmark;

impl ExternalBenchmark for Benchmark {
    /**
     * Describe the mixed workload and available modes.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-cnc:mixed_stream".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![
                MetricMode::Latency,
                MetricMode::Allocations,
                MetricMode::Memory,
            ],
        }
    }

    /**
     * Report a complete measurement or a protocol failure.
     */
    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        match measure(request) {
            Ok(metrics) => {
                ExternalResult::passed(&self.identity(), metrics).expect("valid metrics")
            }
            Err(error) => ExternalResult::failed(&self.identity(), error),
        }
    }
}

/**
 * Sample the selected exchanges using the shared measurement plan.
 */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, String> {
    let plan = SamplingPlan::from_settings(&request.settings);
    if plan.iterations != 1 {
        return Err("mixed operations requires one complete trial per observation".into());
    }

    let mut metrics = Vec::new();
    for &mode in &request.modes {
        let definition = |name: &str, unit| {
            let comparison = MetricComparability::new(
                &request.benchmark_id,
                request.benchmark_version,
                request.implementation_version,
                MEASUREMENT_METHODOLOGY_VERSION,
                mode,
                if mode.is_timing() {
                    MetricAggregation::Median
                } else {
                    MetricAggregation::Single
                },
            )
            .with_parameter("pairs", PAIRS.to_string())
            .with_parameter("memory_pairs", "1,4,16")
            .with_parameter("window", WINDOW.to_string())
            .with_parameter("pause_ms", "10")
            .with_parameter("period_ms", "10")
            .with_parameter("limits", "20,200,2000")
            .with_parameter(
                "path",
                "XY +X 10mm then 1mm increments F120, reactive +1 at 2mm/s",
            )
            .with_parameter("warmup", plan.warmup_operations.to_string())
            .with_parameter("iterations", plan.iterations.to_string())
            .with_parameter("min_samples", plan.min_samples.to_string())
            .with_parameter("max_samples", plan.max_samples.to_string())
            .with_parameter("budget_ns", plan.budget.as_nanos().to_string())
            .with_parameter(
                "relative_sample_error",
                plan.relative_sample_error.to_string(),
            );
            MetricDefinition::new(
                format!("{name}_{}", mode.as_str()),
                name,
                unit,
                MetricDirection::LowerIsBetter,
                if mode.is_timing() {
                    MetricTolerance::default_timing()
                } else {
                    MetricTolerance::exact()
                },
                if mode.is_timing() {
                    comparison
                } else {
                    comparison.deterministic()
                },
            )
            .map_err(|error| error.to_string())
        };
        match mode {
            MetricMode::Latency => {
                let mut samples: [Vec<f64>; 6] = Default::default();
                let mut run = 0;
                let evidence = sample_adaptive_average_ns(&plan, || {
                    let record =
                        run % (plan.warmup_operations + plan.iterations) >= plan.warmup_operations;
                    run += 1;
                    let (trace, _) = execute(PAIRS, true);
                    if record {
                        samples[0].extend(trace.ticks);
                        samples[1].extend(trace.windows);
                        samples[2].extend(trace.transitions);
                        samples[3].push(trace.production);
                        samples[4].push(trace.build);
                        samples[5].push(trace.recovery);
                    }
                })
                .map_err(|error| error.to_string())?;
                if !evidence.record.reached_minimum() {
                    return Err("incomplete trials".into());
                }
                metrics.push(
                    MetricValue::from_samples(
                        definition("whole_trial", MetricUnit::Nanoseconds)?,
                        &evidence.samples,
                    )
                    .map_err(|error| error.to_string())?
                    .with_sampling(evidence.record),
                );
                for (name, values) in [
                    "tick",
                    "window_mean",
                    "transition_tick",
                    "operation_production",
                    "controller_build",
                    "recovery",
                ]
                .into_iter()
                .zip(samples)
                {
                    metrics.push(
                        MetricValue::from_samples(
                            definition(name, MetricUnit::Nanoseconds)?,
                            &values,
                        )
                        .map_err(|error| error.to_string())?,
                    );
                }
            }
            MetricMode::Memory => {
                for pairs in [1, 4, 16] {
                    for _ in 0..plan.warmup_operations {
                        execute(pairs, false);
                    }
                    let (_, peak) = execute(pairs, false);
                    metrics.push(
                        MetricValue::from_value(
                            definition(
                                &format!("setup_peak_{}_operations", pairs * 2),
                                MetricUnit::Bytes,
                            )?,
                            peak as f64,
                        )
                        .map_err(|error| error.to_string())?,
                    );
                }
            }
            MetricMode::Allocations => {
                for _ in 0..plan.warmup_operations {
                    execute(PAIRS, true);
                }
                let counters = execute(PAIRS, true).0.worker;
                for (name, value) in [
                    ("worker_requests", counters.allocation_count),
                    ("worker_reallocations", counters.reallocation_count),
                    ("worker_releases", counters.deallocation_count),
                ] {
                    metrics.push(
                        MetricValue::from_value(definition(name, MetricUnit::Count)?, value as f64)
                            .map_err(|error| error.to_string())?,
                    );
                }
            }
            _ => return Err(format!("unsupported mode {mode:?}")),
        }
    }
    Ok(metrics)
}

fn main() {
    if std::env::args().any(|arg| arg == "--request") {
        run_main(Benchmark);
    } else {
        execute(PAIRS, true);
    }
}
