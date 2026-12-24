//! Worker tick distributions and fixed heap checks for a reactive polyline.

use boundless_benchmark::{
    external::{
        ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult,
        MEASUREMENT_METHODOLOGY_VERSION, run_main,
    },
    measurement::{
        SamplingPlan,
        allocations::{AllocationCounters, AllocationTracker, CountingAllocator},
        duration_ns, sample_adaptive_average_ns, validate_plan,
    },
    metric::{
        MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
        MetricTolerance, MetricUnit, MetricValue,
    },
};
use boundless_cnc::{
    CycleScheduler, SchedulingError, SchedulingStatus,
    polyline_workload::{CORNER, END, LIMITS, REVERSE, phases, trial},
};
use std::{
    error::Error,
    time::{Duration, Instant},
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

struct PolylineWorker;

impl ExternalBenchmark for PolylineWorker {
    /**
     * Register independently selectable time and heap measurements.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-cnc:reactive_polyline".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Allocations],
        }
    }

    /**
     * Return a single runner result for both worker configurations.
     */
    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        let identity = self.identity();
        match measure(request) {
            Ok(metrics) => ExternalResult::passed(&identity, metrics).expect("valid metrics"),
            Err(error) => ExternalResult::failed(&identity, error.to_string()),
        }
    }
}

struct Unpaced;

impl CycleScheduler for Unpaced {
    /**
     * Leave the worker at inherited priority with no deadline waits.
     */
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "unpaced",
            fallback: None,
        })
    }

    /**
     * Advance immediately to the next simulated exchange.
     */
    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        Ok(())
    }
}

/**
 * Use the shared trial sampler and retain the actual single-tick durations.
 * Each trial starts a fresh worker. Observation happens after the timed work.
 */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    validate_plan(plan.warmup_operations, plan.iterations, plan.min_samples)?;
    if plan.iterations != 1 {
        return Err("one fresh trial per observation required".into());
    }
    let indices = phases();
    let mut metrics = Vec::new();
    for (name, composed) in [("single", false), ("composite", true)] {
        for &mode in &request.modes {
            let allocation = mode == MetricMode::Allocations;
            let definition = |suffix: &str, tick: usize| {
                let comparison = MetricComparability::new(
                    &request.benchmark_id,
                    request.benchmark_version,
                    request.implementation_version,
                    MEASUREMENT_METHODOLOGY_VERSION,
                    mode,
                    if allocation {
                        MetricAggregation::Single
                    } else {
                        MetricAggregation::Median
                    },
                )
                .with_parameter("scenario", name)
                .with_parameter("period_ns", LIMITS.cycle.as_nanos().to_string())
                .with_parameter("limits_v_a_j", "1,100,10000")
                .with_parameter("legs", format!("{CORNER},0.2"))
                .with_parameter("requests", "1,-1")
                .with_parameter("peer", if composed { "0.5" } else { "held" })
                .with_parameter("reverse_tick", REVERSE.to_string())
                .with_parameter("phase_tick", tick.to_string())
                .with_parameter("first_tick", "2")
                .with_parameter("last_tick", END.to_string())
                .with_parameter("warmup", plan.warmup_operations.to_string())
                .with_parameter("iterations", plan.iterations.to_string())
                .with_parameter(
                    "repetitions",
                    if allocation { 1 } else { plan.min_samples }.to_string(),
                )
                .with_parameter("max_samples", plan.max_samples.to_string())
                .with_parameter("sampling_budget_ns", plan.budget.as_nanos().to_string())
                .with_parameter(
                    "relative_sample_error",
                    plan.relative_sample_error.to_string(),
                );
                MetricDefinition::new(
                    format!("{name}_{suffix}"),
                    format!("{name} {suffix}"),
                    if allocation {
                        MetricUnit::Count
                    } else {
                        MetricUnit::Nanoseconds
                    },
                    MetricDirection::LowerIsBetter,
                    if allocation {
                        MetricTolerance::exact()
                    } else {
                        MetricTolerance::default_timing()
                    },
                    if allocation {
                        comparison.deterministic()
                    } else {
                        comparison
                    },
                )
            };
            if allocation {
                for _ in 0..plan.warmup_operations {
                    trial(composed, Unpaced, |_| {});
                }
                let mut tick = 0;
                let mut tracker = None;
                let mut counters = None;
                trial(composed, Unpaced, |_| {
                    tick += 1;
                    if tick == 1 {
                        tracker = Some(AllocationTracker::start());
                    }
                    if tick == END {
                        counters = Some(tracker.take().unwrap().snapshot().counters);
                    }
                });
                if counters != Some(AllocationCounters::default()) {
                    return Err(format!("{name} unexpected allocator counters {counters:?}").into());
                }
                metrics.push(MetricValue::from_value(definition("heap_calls", 0)?, 0.)?);
            } else {
                let mut work = Vec::with_capacity(plan.max_samples as usize * (END - 1));
                let mut index = 0;
                let trials = sample_adaptive_average_ns(&plan, || {
                    let record = index % (plan.warmup_operations + plan.iterations)
                        >= plan.warmup_operations;
                    index += 1;
                    let mut tick = 0;
                    trial(composed, Unpaced, |timing| {
                        tick += 1;
                        if record && (2..=END).contains(&tick) {
                            work.push(duration_ns(timing.finished - timing.woke) as f64);
                        }
                    });
                })?;
                if !trials.record.reached_minimum()
                    || work.len() != trials.samples.len() * (END - 1)
                {
                    return Err("incomplete worker timing windows".into());
                }
                metrics.push(
                    MetricValue::from_samples(definition("trial", 0)?, &trials.samples)?
                        .with_sampling(trials.record),
                );
                metrics.push(MetricValue::from_samples(definition("worker", 0)?, &work)?);
                for (phase, tick) in ["cruise", "braking", "corner_entry", "reversal"]
                    .into_iter()
                    .zip(indices)
                {
                    let durations = work
                        .as_chunks::<{ END - 1 }>()
                        .0
                        .iter()
                        .map(|window| window[tick - 2])
                        .collect::<Vec<_>>();
                    metrics.push(MetricValue::from_samples(
                        definition(phase, tick)?,
                        &durations,
                    )?);
                }
            }
        }
    }
    Ok(metrics)
}

/**
 * Run under the repository benchmark protocol.
 */
fn main() {
    if std::env::args().any(|arg| arg == "--request") {
        run_main(PolylineWorker);
    } else {
        println!("Run reactive_polyline through boundless-benchmark.");
    }
}
