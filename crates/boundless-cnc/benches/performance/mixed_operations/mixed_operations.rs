//! Measure mixed operation ticks and settled handoffs.

extern crate boundless_runtime;
extern crate boundless_standard;

use boundless_benchmark::{
    external::{
        ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult,
        MEASUREMENT_METHODOLOGY_VERSION, run_main,
    },
    measurement::{
        SamplingPlan,
        allocations::{AllocationCounters, CountingAllocator, measure_operation},
        sample_adaptive_average_ns,
        sampling::measure_once_ns,
    },
    metric::{
        MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
        MetricTolerance, MetricUnit, MetricValue,
    },
};
use boundless_cnc::mixed_operations_workload;
use boundless_runtime::Runtime;
use boundless_standard::dialects::standard;

/**
 * Select the fixture dialect outside the timed exchange callbacks.
 */
fn trial(exchange: impl FnMut(usize, &mut dyn FnMut())) {
    let runtime = Runtime::new(&["X".into(), "Y".into()], standard).unwrap();
    mixed_operations_workload::trial(std::sync::Arc::new(runtime), exchange);
}

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

struct Benchmark;

impl ExternalBenchmark for Benchmark {
    /**
     * Describe the mixed workload and available modes.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-cnc:mixed_operations".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Allocations],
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
    let parts = [
        "planned_cruise",
        "reactive_cruise",
        "traversal_cruise",
        "handoff_activation",
        "standalone_planned_cruise",
    ];
    let mut metrics = Vec::new();
    for &mode in &request.modes {
        let definition = |part: &str, unit| {
            let comparison = MetricComparability::new(
                &request.benchmark_id,
                request.benchmark_version,
                request.implementation_version,
                MEASUREMENT_METHODOLOGY_VERSION,
                mode,
                if mode == MetricMode::Latency {
                    MetricAggregation::Median
                } else {
                    MetricAggregation::Single
                },
            )
            .with_parameter("operations", "planned,reactive,traversal,planned")
            .with_parameter("period_ns", "1000000")
            .with_parameter("limits", "1,100,10000")
            .with_parameter(
                "probe",
                "first verified 1 mm/s cruise; second boundary prepare with index change",
            )
            .with_parameter(
                "standalone",
                "same planned source and tick as mixed first operation",
            )
            .with_parameter("demand", "+1")
            .with_parameter("x_mm", "0,0.2,0.4,0.5,0.4,0.6")
            .with_parameter("axes", "X,Y")
            .with_parameter("speeds_mm_s", "1,0.75,1")
            .with_parameter("timeout_ms", "500")
            .with_parameter("horizon", "10000")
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
                format!("{part}_{mode:?}").to_lowercase(),
                part,
                unit,
                MetricDirection::LowerIsBetter,
                if mode == MetricMode::Latency {
                    MetricTolerance::default_timing()
                } else {
                    MetricTolerance::exact()
                },
                if mode == MetricMode::Latency {
                    comparison
                } else {
                    comparison.deterministic()
                },
            )
            .map_err(|e| e.to_string())
        };
        match mode {
            MetricMode::Latency => {
                let mut samples: [Vec<f64>; 5] =
                    std::array::from_fn(|_| Vec::with_capacity(plan.max_samples as usize));
                let mut run = 0u64;
                let evidence = sample_adaptive_average_ns(&plan, || {
                    let record =
                        run % (plan.warmup_operations + plan.iterations) >= plan.warmup_operations;
                    run += 1;
                    trial(|slot, step| {
                        if record {
                            samples[slot].push(measure_once_ns(step) as f64);
                        } else {
                            step();
                        }
                    });
                })
                .map_err(|e| e.to_string())?;
                if !evidence.record.reached_minimum()
                    || samples.iter().any(|s| s.len() != evidence.samples.len())
                {
                    return Err("incomplete phase samples".into());
                }
                metrics.push(
                    MetricValue::from_samples(
                        definition("whole_trial", MetricUnit::Nanoseconds)?,
                        &evidence.samples,
                    )
                    .map_err(|e| e.to_string())?
                    .with_sampling(evidence.record),
                );
                for (part, samples) in parts.iter().zip(samples) {
                    metrics.push(
                        MetricValue::from_samples(
                            definition(part, MetricUnit::Nanoseconds)?,
                            &samples,
                        )
                        .map_err(|e| e.to_string())?,
                    );
                }
            }
            MetricMode::Allocations => {
                for _ in 0..plan.warmup_operations {
                    trial(|_, step| step());
                }
                let mut counters = [AllocationCounters::default(); 5];
                trial(|slot, step| {
                    counters[slot] = measure_operation(step).1;
                });
                for (part, counter) in parts.iter().zip(counters) {
                    if counter != AllocationCounters::default() {
                        return Err(format!("{part} heap activity: {counter:?}"));
                    }
                    metrics.push(
                        MetricValue::from_value(definition(part, MetricUnit::Count)?, 0.)
                            .map_err(|e| e.to_string())?,
                    );
                }
            }
            _ => return Err(format!("unsupported mode: {mode:?}")),
        }
    }
    Ok(metrics)
}

/**
 * Run the protocol or perform a functional smoke trial without arguments.
 */
fn main() {
    if std::env::args().any(|arg| arg == "--request") {
        run_main(Benchmark);
    } else {
        trial(|slot, step| {
            assert_eq!(
                measure_operation(step).1,
                AllocationCounters::default(),
                "slot {slot}"
            );
        });
        println!("Mixed operations smoke passed.");
    }
}
