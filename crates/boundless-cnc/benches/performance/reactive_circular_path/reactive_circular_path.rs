//! Comparable actual-worker timing for reactive line, polyline, and arc paths.

use std::{error::Error, time::Instant};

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
    reactive_circular_path_workload::{
        END, Geometry, LENGTH, LIMITS, RETRACT, REVERSE, effective_limits, phases, trial,
    },
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

struct ReactiveCircularWorker;

impl ExternalBenchmark for ReactiveCircularWorker {
    /**
     * Register latency and deterministic heap measurements.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-cnc:reactive_circular_path".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Allocations],
        }
    }

    /**
     * Return the complete comparison or one runner error.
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
     * Use inherited scheduling without deadline waits.
     */
    fn prepare(&mut self, _: std::time::Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "unpaced",
            fallback: None,
        })
    }

    /**
     * Advance the simulated exchange immediately.
     */
    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        Ok(())
    }
}

/**
 * Sample complete trials and retain individual wake-to-preparation durations.
 */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    validate_plan(plan.warmup_operations, plan.iterations, plan.min_samples)?;
    if plan.iterations != 1 {
        return Err("one fresh worker trial per observation required".into());
    }
    let scalar = effective_limits();
    let caps = format!(
        "{:.17},{:.17},{:.17}",
        scalar.max_velocity().unwrap(),
        scalar.max_acceleration().unwrap(),
        scalar.max_jerk().unwrap()
    );
    let mut metrics = Vec::new();
    for geometry in [Geometry::Line, Geometry::Polyline, Geometry::Arc] {
        let name = match geometry {
            Geometry::Line => "line",
            Geometry::Polyline => "polyline",
            Geometry::Arc => "arc",
        };
        let indices = phases(geometry);
        for composed in [false, true] {
            let scenario = if composed { "composite" } else { "single" };
            for &mode in &request.modes {
                let allocations = mode == MetricMode::Allocations;
                let definition = |metric: &str| {
                    let comparability = MetricComparability::new(
                        &request.benchmark_id,
                        request.benchmark_version,
                        request.implementation_version,
                        MEASUREMENT_METHODOLOGY_VERSION,
                        mode,
                        if allocations {
                            MetricAggregation::Single
                        } else {
                            MetricAggregation::Median
                        },
                    )
                    .with_parameter("geometry", name)
                    .with_parameter("scenario", scenario)
                    .with_parameter("path_length_mm", LENGTH.to_string())
                    .with_parameter("effective_scalar_v_a_j", &caps)
                    .with_parameter("period_ns", LIMITS.cycle.as_nanos().to_string())
                    .with_parameter("phase_ticks", format!("{indices:?}"))
                    .with_parameter("requests", "1,-1,1")
                    .with_parameter("retract_tick", RETRACT.to_string())
                    .with_parameter("reverse_tick", REVERSE.to_string())
                    .with_parameter("first_tick", "2")
                    .with_parameter("last_tick", END.to_string())
                    .with_parameter("peer_velocity", if composed { "0.5" } else { "held" })
                    .with_parameter("warmup", plan.warmup_operations.to_string())
                    .with_parameter("iterations", plan.iterations.to_string())
                    .with_parameter(
                        "repetitions",
                        if allocations { 1 } else { plan.min_samples }.to_string(),
                    )
                    .with_parameter("max_samples", plan.max_samples.to_string())
                    .with_parameter("sampling_budget_ns", plan.budget.as_nanos().to_string())
                    .with_parameter(
                        "relative_sample_error",
                        plan.relative_sample_error.to_string(),
                    );
                    MetricDefinition::new(
                        format!("{name}_{scenario}_{metric}"),
                        format!("{name} {scenario} {metric}"),
                        if allocations {
                            MetricUnit::Count
                        } else {
                            MetricUnit::Nanoseconds
                        },
                        MetricDirection::LowerIsBetter,
                        if allocations {
                            MetricTolerance::exact()
                        } else {
                            MetricTolerance::default_timing()
                        },
                        if allocations {
                            comparability.deterministic()
                        } else {
                            comparability
                        },
                    )
                };
                if allocations {
                    for _ in 0..plan.warmup_operations {
                        trial(geometry, composed, Unpaced, |_| {});
                    }
                    let mut tick = 0;
                    let mut tracker = None;
                    let mut counters = None;
                    trial(geometry, composed, Unpaced, |_| {
                        tick += 1;
                        if tick == 1 {
                            tracker = Some(AllocationTracker::start());
                        }
                        if tick == END {
                            counters = Some(tracker.take().unwrap().snapshot().counters);
                        }
                    });
                    if counters != Some(AllocationCounters::default()) {
                        return Err(format!("{name} {scenario} heap activity: {counters:?}").into());
                    }
                    metrics.push(MetricValue::from_value(definition("heap_calls")?, 0.)?);
                    continue;
                }

                let mut all_ticks = Vec::with_capacity(plan.max_samples as usize * (END - 1));
                let mut run_index = 0;
                let trials = sample_adaptive_average_ns(&plan, || {
                    let record = run_index % (plan.warmup_operations + plan.iterations)
                        >= plan.warmup_operations;
                    run_index += 1;
                    let mut tick = 0;
                    trial(geometry, composed, Unpaced, |timing| {
                        tick += 1;
                        if record && (2..=END).contains(&tick) {
                            all_ticks.push(duration_ns(timing.finished - timing.woke) as f64);
                        }
                    });
                })?;
                if !trials.record.reached_minimum()
                    || all_ticks.len() != trials.samples.len() * (END - 1)
                {
                    return Err(format!("incomplete {name} {scenario} worker samples").into());
                }
                metrics.push(
                    MetricValue::from_samples(definition("trial")?, &trials.samples)?
                        .with_sampling(trials.record),
                );
                metrics.push(MetricValue::from_samples(
                    definition("worker")?,
                    &all_ticks,
                )?);
                for (phase, tick) in [
                    "acceleration",
                    "cruise",
                    "braking",
                    "endpoint_stop",
                    "endpoint_hold",
                    "inversion",
                ]
                .into_iter()
                .zip(indices)
                {
                    let phase_samples = all_ticks
                        .as_chunks::<{ END - 1 }>()
                        .0
                        .iter()
                        .map(|window| window[tick - 2])
                        .collect::<Vec<_>>();
                    metrics.push(MetricValue::from_samples(
                        definition(phase)?,
                        &phase_samples,
                    )?);
                }
            }
        }
    }
    Ok(metrics)
}

/**
 * Run through the external benchmark protocol.
 */
fn main() {
    if std::env::args().any(|arg| arg == "--request") {
        run_main(ReactiveCircularWorker);
    } else {
        println!("Run reactive_circular_path through boundless-benchmark.");
    }
}
