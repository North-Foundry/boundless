//! Unpaced worker time, portable wake delay and separate cyclic heap traffic.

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
    CycleScheduler, PortableScheduler, SchedulingError, SchedulingStatus,
    composite_workload::{LIMITS, PRELUDE, WINDOW, trial},
};
use std::{
    error::Error,
    time::{Duration, Instant},
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

struct CompositeMotion;

impl ExternalBenchmark for CompositeMotion {
    /**
     * Register independently selectable time and heap measurements.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-cnc:composite_motion".into(),
            benchmark_version: 3,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Allocations],
        }
    }

    /**
     * Return a single runner result for all seven worker configurations.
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
 * Capture consecutive ticks with no sleeps. Adaptive sampling chooses
 * whole fresh trials so no observation can extend beyond the transient.
 */
fn unpaced(
    name: &str,
    plan: &SamplingPlan,
) -> Result<(Vec<f64>, boundless_benchmark::measurement::AdaptiveSamples), Box<dyn Error>> {
    let mut work = Vec::new();
    let mut trial_index = 0;
    let samples = sample_adaptive_average_ns(plan, || {
        let record =
            trial_index % (plan.warmup_operations + plan.iterations) >= plan.warmup_operations;
        trial_index += 1;
        let mut tick = 0;
        if record {
            work.reserve(WINDOW);
        }
        trial(name, Unpaced, |timing| {
            tick += 1;
            if record && (PRELUDE + 1..=PRELUDE + WINDOW).contains(&tick) {
                work.push(duration_ns(timing.finished - timing.woke) as f64);
            }
        });
    })?;
    if !samples.record.reached_minimum() || work.len() != samples.samples.len() * WINDOW {
        return Err("incomplete worker timing windows".into());
    }
    Ok((work, samples))
}

/**
 * Use the same portable scheduler and fixed trial count across variants.
 * Count an exchange as late when its work reaches the following deadline.
 */
fn paced(name: &str, plan: &SamplingPlan) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    let mut wake = Vec::new();
    let mut work = Vec::new();
    let mut misses = Vec::new();
    for _ in 0..plan.min_samples {
        for _ in 0..plan.warmup_operations {
            trial(name, PortableScheduler, |_| {});
        }
        let mut tick = 0;
        let mut late = 0;
        wake.reserve(WINDOW);
        work.reserve(WINDOW);
        trial(name, PortableScheduler, |timing| {
            tick += 1;
            if (PRELUDE + 1..=PRELUDE + WINDOW).contains(&tick) {
                wake.push(
                    duration_ns(timing.woke.saturating_duration_since(timing.deadline)) as f64,
                );
                work.push(duration_ns(timing.finished - timing.woke) as f64);
                late += usize::from(timing.finished >= timing.deadline + LIMITS.cycle);
            }
        });
        misses.push(late as f64);
    }
    assert_eq!(wake.len(), plan.min_samples as usize * WINDOW);
    (wake, work, misses)
}

/**
 * Count all allocator calls between the final prelude observation and
 * the end of the last measured preparation. Reclamation follows shutdown.
 */
fn heap(name: &str, plan: &SamplingPlan) -> AllocationCounters {
    for _ in 0..plan.warmup_operations {
        trial(name, Unpaced, |_| {});
    }
    let mut tick = 0;
    let mut tracker = None;
    let mut result = None;
    trial(name, Unpaced, |_| {
        tick += 1;
        if tick == PRELUDE {
            tracker = Some(AllocationTracker::start());
        }
        if tick == PRELUDE + WINDOW {
            result = Some(tracker.take().unwrap().snapshot().counters);
        }
    });
    result.expect("complete allocation window")
}

/**
 * Preserve the raw per-tick observations for centralized summary statistics.
 * The whole-trial metric includes setup and teardown and controls sampling.
 */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    validate_plan(plan.warmup_operations, plan.iterations, plan.min_samples)?;
    if plan.iterations != 1 {
        return Err("one fresh trial per observation required".into());
    }
    let mut metrics = Vec::new();
    for name in [
        "planned",
        "reactive",
        "composite",
        "reversal",
        "braking",
        "streaming",
        "process",
    ] {
        for &mode in &request.modes {
            let allocation = mode == MetricMode::Allocations;
            let definition = |suffix: &str, unit, aggregation| {
                let comparison = MetricComparability::new(
                    &request.benchmark_id,
                    request.benchmark_version,
                    request.implementation_version,
                    MEASUREMENT_METHODOLOGY_VERSION,
                    mode,
                    aggregation,
                )
                .with_parameter("scenario", name)
                .with_parameter(
                    "stream_valid_cycles",
                    if name == "streaming" { "1" } else { "off" },
                )
                .with_parameter("period_ns", LIMITS.cycle.as_nanos().to_string())
                .with_parameter("limits_v_a_j", "4,20,200")
                .with_parameter("planned_feed", "1")
                .with_parameter("reactive_speed", "3")
                .with_parameter("prelude", PRELUDE.to_string())
                .with_parameter("window", WINDOW.to_string())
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
                    unit,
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
            use MetricAggregation::{Median, Single, Sum};
            use MetricUnit::{Count, Nanoseconds};
            if allocation {
                let counters = heap(name, &plan);
                for (id, value) in [
                    ("allocations", counters.allocation_count),
                    ("reallocations", counters.reallocation_count),
                    ("deallocations", counters.deallocation_count),
                ] {
                    metrics.push(MetricValue::from_value(
                        definition(id, Count, Single)?,
                        value as f64,
                    )?);
                }
            } else {
                let (work, trials) = unpaced(name, &plan)?;
                metrics.push(
                    MetricValue::from_samples(
                        definition("unpaced_trial", Nanoseconds, Median)?,
                        &trials.samples,
                    )?
                    .with_sampling(trials.record),
                );
                let (wake, scheduled, misses) = paced(name, &plan);
                for (id, values) in [
                    ("unpaced_work", work),
                    ("portable_wake", wake),
                    ("portable_work", scheduled),
                ] {
                    metrics.push(MetricValue::from_samples(
                        definition(id, Nanoseconds, Median)?,
                        &values,
                    )?);
                }
                metrics.push(MetricValue::from_samples(
                    definition("portable_misses", Count, Sum)?,
                    &misses,
                )?);
            }
        }
    }
    Ok(metrics)
}

/**
 * Use only the Git-aware external request protocol for measurements.
 */
fn main() {
    if std::env::args().any(|arg| arg == "--request") {
        run_main(CompositeMotion);
    } else {
        println!("Run composite_motion through boundless-benchmark.");
    }
}
