//! Measure timed reactive traversal through the CNC worker.

use std::{
    error::Error,
    hint::black_box,
    time::{Duration, Instant},
};

use boundless_benchmark::{
    external::{
        ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult,
        MEASUREMENT_METHODOLOGY_VERSION, run_main,
    },
    measurement::{
        SamplingPlan,
        allocations::{
            AllocationCounters, AllocationTracker, CountingAllocator, measure_operation,
        },
        duration_ns, sample_adaptive_average_ns,
    },
    metric::{
        MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
        MetricTolerance, MetricUnit, MetricValue,
    },
};
use boundless_cnc::{
    CycleScheduler, SchedulingError, SchedulingStatus,
    timed_traversal_workload::{WINDOW, phases, timer_tick, trial},
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

struct Benchmark;
struct Unpaced;

impl CycleScheduler for Unpaced {
    /**
     * Select an unpaced scheduling policy for logical exchanges.
     */
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "unpaced",
            fallback: None,
        })
    }

    /**
     * Advance without waiting for a real deadline.
     */
    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        Ok(())
    }
}

impl ExternalBenchmark for Benchmark {
    /**
     * Identify the workload and its supported measurement modes.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-cnc:timed_traversal".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![
                MetricMode::Latency,
                MetricMode::Allocations,
                MetricMode::Workload,
            ],
        }
    }

    /**
     * Return measurements or a protocol failure.
     */
    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        let identity = self.identity();
        match measure(request) {
            Ok(metrics) => ExternalResult::passed(&identity, metrics).expect("valid metrics"),
            Err(error) => ExternalResult::failed(&identity, error.to_string()),
        }
    }
}

/**
 * Describe the workload and measurement boundary for comparisons.
 */
fn definition(
    request: &ExternalRequest,
    mode: MetricMode,
    scenario: &str,
    part: &str,
    targets: Option<[usize; 4]>,
    unit: MetricUnit,
) -> Result<MetricDefinition, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    let allocation = mode == MetricMode::Allocations;
    let workload = mode == MetricMode::Workload;
    let mut comparison = MetricComparability::new(
        &request.benchmark_id,
        request.benchmark_version,
        request.implementation_version,
        MEASUREMENT_METHODOLOGY_VERSION,
        mode,
        if allocation || workload {
            MetricAggregation::Single
        } else {
            MetricAggregation::Median
        },
    )
    .with_parameter("scenario", scenario)
    .with_parameter("part", part)
    .with_parameter("mixed_xy_elements", "10")
    .with_parameter("period_ns", "1000000")
    .with_parameter("limits_v_a_j", "1,100,10000")
    .with_parameter("advance_retract_return", "1,0.75,1")
    .with_parameter("demand", "+1")
    .with_parameter(
        "max_duration_ms",
        match scenario {
            "timeout" => "85",
            "end" => "1000",
            _ => "not_applicable",
        },
    )
    .with_parameter("first_worker_tick", "2")
    .with_parameter("trial_horizon", WINDOW.to_string())
    .with_parameter("batch_size", request.settings.batch_size.to_string())
    .with_parameter("warmup", plan.warmup_operations.to_string())
    .with_parameter("iterations", plan.iterations.to_string())
    .with_parameter(
        "repetitions",
        if allocation || workload {
            1
        } else {
            plan.min_samples
        }
        .to_string(),
    )
    .with_parameter("max_samples", plan.max_samples.to_string())
    .with_parameter("sampling_budget_ns", plan.budget.as_nanos().to_string())
    .with_parameter(
        "relative_sample_error",
        plan.relative_sample_error.to_string(),
    );
    if let Some([reactive, transition, returning, complete]) = targets {
        comparison = comparison.with_parameter(
            "preparation_ticks",
            format!("{reactive},{transition},{returning},{complete}"),
        );
    }
    Ok(MetricDefinition::new(
        format!(
            "{scenario}_{part}_{}",
            match mode {
                MetricMode::Allocations => "heap_calls",
                MetricMode::Workload => "logical",
                _ => "latency",
            }
        ),
        format!("{scenario} {part}"),
        unit,
        if workload {
            MetricDirection::Neutral
        } else {
            MetricDirection::LowerIsBetter
        },
        if allocation || workload {
            MetricTolerance::exact()
        } else {
            MetricTolerance::default_timing()
        },
        if allocation || workload {
            comparison.deterministic()
        } else {
            comparison
        },
    )?)
}

/**
 * Measure worker ticks, the timer operation, and logical durations.
 */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    if plan.iterations != 1 {
        return Err("one worker trial per observation required".into());
    }
    let mut metrics = Vec::new();
    for (scenario, timeout) in [("timeout", true), ("end", false)] {
        let targets = phases(timeout);
        let complete = targets[3];
        if targets.iter().any(|&tick| tick < 2 || tick > complete) {
            return Err(format!("{scenario} invalid preparation ticks: {targets:?}").into());
        }
        let define =
            |mode, part, unit| definition(request, mode, scenario, part, Some(targets), unit);
        for &mode in &request.modes {
            match mode {
                MetricMode::Workload => {
                    let transition = targets[1];
                    for (part, milliseconds) in
                        [("active", transition), ("return", complete - transition)]
                    {
                        metrics.push(MetricValue::from_value(
                            define(mode, part, MetricUnit::Custom("ms".into()))?,
                            milliseconds as f64,
                        )?);
                    }
                }
                MetricMode::Allocations => {
                    for _ in 0..plan.warmup_operations {
                        trial(timeout, Unpaced, |_| {});
                    }
                    let mut tick = 0;
                    let mut tracker = None;
                    let mut counters = None;
                    trial(timeout, Unpaced, |_| {
                        tick += 1;
                        if tick == 1 {
                            tracker = Some(AllocationTracker::start());
                        }
                        if tick == complete {
                            counters = Some(tracker.take().unwrap().snapshot().counters);
                        }
                    });
                    if counters != Some(AllocationCounters::default()) {
                        return Err(format!("{scenario} worker heap activity: {counters:?}").into());
                    }
                    metrics.push(MetricValue::from_value(
                        define(mode, "worker", MetricUnit::Count)?,
                        0.,
                    )?);
                }
                MetricMode::Latency => {
                    let mut ticks = Vec::with_capacity(plan.max_samples as usize * (complete - 1));
                    let mut phase_samples: [Vec<f64>; 4] =
                        std::array::from_fn(|_| Vec::with_capacity(plan.max_samples as usize));
                    let mut run_index = 0;
                    let trials = sample_adaptive_average_ns(&plan, || {
                        let record = run_index % (plan.warmup_operations + plan.iterations)
                            >= plan.warmup_operations;
                        run_index += 1;
                        let mut tick = 0;
                        trial(timeout, Unpaced, |timing| {
                            tick += 1;
                            if record && (2..=complete).contains(&tick) {
                                let ns = duration_ns(timing.finished - timing.woke) as f64;
                                ticks.push(ns);
                                for (index, target) in targets.iter().enumerate() {
                                    if tick == *target {
                                        phase_samples[index].push(ns);
                                    }
                                }
                            }
                        });
                    })?;
                    if !trials.record.reached_minimum()
                        || ticks.len() != trials.samples.len() * (complete - 1)
                        || phase_samples
                            .iter()
                            .any(|samples| samples.len() != trials.samples.len())
                    {
                        return Err(format!("incomplete {scenario} worker samples").into());
                    }
                    metrics.push(
                        MetricValue::from_samples(
                            define(mode, "worker_trial", MetricUnit::Nanoseconds)?,
                            &trials.samples,
                        )?
                        .with_sampling(trials.record),
                    );
                    metrics.push(MetricValue::from_samples(
                        define(mode, "worker", MetricUnit::Nanoseconds)?,
                        &ticks,
                    )?);
                    for (part, samples) in
                        ["reactive", "transition", "returning", "reference_complete"]
                            .into_iter()
                            .zip(phase_samples)
                    {
                        metrics.push(MetricValue::from_samples(
                            define(mode, part, MetricUnit::Nanoseconds)?,
                            &samples,
                        )?);
                    }
                }
                _ => return Err(format!("unsupported mode: {mode:?}").into()),
            }
        }
    }
    measure_timer(request, plan, &mut metrics)?;
    Ok(metrics)
}

/**
 * Measure the integer duration update in batches, with a separate heap pass.
 */
fn measure_timer(
    request: &ExternalRequest,
    plan: SamplingPlan,
    metrics: &mut Vec<MetricValue>,
) -> Result<(), Box<dyn Error>> {
    let batch = request.settings.batch_size;
    let batch_plan = SamplingPlan {
        iterations: batch,
        ..plan
    };
    for &mode in &request.modes {
        let define = |unit| definition(request, mode, "timer", "update", None, unit);
        let mut elapsed = Duration::ZERO;
        let mut operation = || {
            elapsed = black_box(timer_tick(black_box(elapsed)));
        };
        match mode {
            MetricMode::Latency => {
                let samples = sample_adaptive_average_ns(&batch_plan, operation)?;
                if !samples.record.reached_minimum() {
                    return Err("incomplete timer samples".into());
                }
                metrics.push(
                    MetricValue::from_samples(define(MetricUnit::Nanoseconds)?, &samples.samples)?
                        .with_sampling(samples.record),
                );
            }
            MetricMode::Allocations => {
                for _ in 0..plan.warmup_operations {
                    operation();
                }
                let (_, counters) = measure_operation(|| {
                    for _ in 0..batch {
                        operation();
                    }
                });
                if counters != AllocationCounters::default() {
                    return Err(format!("timer heap activity: {counters:?}").into());
                }
                metrics.push(MetricValue::from_value(define(MetricUnit::Count)?, 0.)?);
            }
            MetricMode::Workload => {}
            _ => return Err(format!("unsupported mode: {mode:?}").into()),
        }
    }
    Ok(())
}

/**
 * Run through the official external benchmark protocol.
 */
fn main() {
    if std::env::args().any(|arg| arg == "--request") {
        run_main(Benchmark);
    } else {
        println!("Run timed_traversal through boundless-benchmark.");
    }
}
