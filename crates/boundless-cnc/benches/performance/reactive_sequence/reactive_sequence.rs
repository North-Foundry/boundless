//! Measure reactive traversal sequence transitions and scheduling operations.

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
    reactive_sequence_workload::{Flags, Queue, ReportRetry, phases, trial},
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const SIZES: [usize; 5] = [4, 16, 64, 256, 1024];
const HORIZON: usize = 520;

struct Benchmark;
struct Unpaced;

impl CycleScheduler for Unpaced {
    /**
     * Use inherited scheduling without waiting for wall clock deadlines.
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

impl ExternalBenchmark for Benchmark {
    /**
     * Identify the sequence workload and supported measurement modes.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-cnc:reactive_sequence".into(),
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
     * Return the requested measurements or a protocol failure.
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
 * Describe the fixture and sampling settings for comparable results.
 */
fn definition(
    request: &ExternalRequest,
    mode: MetricMode,
    size: usize,
    part: &str,
    targets: [usize; 3],
    unit: MetricUnit,
) -> Result<MetricDefinition, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    let fixed = mode != MetricMode::Latency;
    let comparison = MetricComparability::new(
        &request.benchmark_id,
        request.benchmark_version,
        request.implementation_version,
        MEASUREMENT_METHODOLOGY_VERSION,
        mode,
        if fixed {
            MetricAggregation::Single
        } else {
            MetricAggregation::Median
        },
    )
    .with_parameter("paths", size.to_string())
    .with_parameter("mixed_xy_elements_per_path", "10")
    .with_parameter("period_ns", "1000000")
    .with_parameter("limits_v_a_j", "1,100,10000")
    .with_parameter("advance_retract_return", "1,0.75,1")
    .with_parameter("max_duration_ms", "1000")
    .with_parameter("demand", "+1")
    .with_parameter("trial_horizon", HORIZON.to_string())
    .with_parameter("first_worker_tick", "2")
    .with_parameter(
        "phase_ticks",
        format!("{},{},{}", targets[0], targets[1], targets[2]),
    )
    .with_parameter(
        "flag_indices",
        "modulo_size; repeated writes and increments",
    )
    .with_parameter("batch_size", request.settings.batch_size.to_string())
    .with_parameter("warmup", plan.warmup_operations.to_string())
    .with_parameter("iterations", plan.iterations.to_string())
    .with_parameter("min_samples", plan.min_samples.to_string())
    .with_parameter("max_samples", plan.max_samples.to_string())
    .with_parameter("sampling_budget_ns", plan.budget.as_nanos().to_string())
    .with_parameter(
        "relative_sample_error",
        plan.relative_sample_error.to_string(),
    );
    let comparison = if part == "report_retry" {
        comparison.with_parameter(
            "handoff",
            "two consecutive indices modulo size, take and restore one batch",
        )
    } else {
        comparison
    };
    Ok(MetricDefinition::new(
        format!("paths_{size}_{part}_{mode:?}").to_lowercase(),
        format!("{size} paths: {part}"),
        unit,
        if mode == MetricMode::Workload {
            MetricDirection::Neutral
        } else {
            MetricDirection::LowerIsBetter
        },
        if fixed {
            MetricTolerance::exact()
        } else {
            MetricTolerance::default_timing()
        },
        if fixed {
            comparison.deterministic()
        } else {
            comparison
        },
    )?)
}

/**
 * Measure the worker through its first transition and the separate operations.
 */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    if plan.iterations != 1 {
        return Err("one fresh worker trial per observation required".into());
    }
    let targets = phases();
    let transition = targets[2];
    if targets.iter().any(|&tick| tick < 2 || tick > transition) || transition > HORIZON {
        return Err(format!("invalid sequence phase ticks: {targets:?}").into());
    }
    let mut metrics = Vec::new();
    for size in SIZES {
        for &mode in &request.modes {
            let define = |part, unit| definition(request, mode, size, part, targets, unit);
            match mode {
                MetricMode::Workload => {
                    for (part, tick) in ["reactive_tick", "returning_tick", "next_path_tick"]
                        .into_iter()
                        .zip(targets)
                    {
                        metrics.push(MetricValue::from_value(
                            define(part, MetricUnit::Custom("tick".into()))?,
                            tick as f64,
                        )?);
                    }
                }
                MetricMode::Allocations => {
                    for _ in 0..plan.warmup_operations {
                        trial(size, Unpaced, |_| {});
                    }
                    let mut tick = 0;
                    let mut tracker = None;
                    let mut counters = None;
                    trial(size, Unpaced, |_| {
                        tick += 1;
                        if tick == 1 {
                            tracker = Some(AllocationTracker::start());
                        }
                        if tick == transition {
                            counters = Some(tracker.take().unwrap().snapshot().counters);
                        }
                    });
                    if counters != Some(AllocationCounters::default()) {
                        return Err(
                            format!("{size} paths worker heap activity: {counters:?}").into()
                        );
                    }
                    metrics.push(MetricValue::from_value(
                        define("worker", MetricUnit::Count)?,
                        0.,
                    )?);
                }
                MetricMode::Latency => {
                    let mut ticks =
                        Vec::with_capacity(plan.max_samples as usize * (transition - 1));
                    let mut phases_samples: [Vec<f64>; 3] =
                        std::array::from_fn(|_| Vec::with_capacity(plan.max_samples as usize));
                    let mut run_index = 0;
                    let trials = sample_adaptive_average_ns(&plan, || {
                        let record = run_index % (plan.warmup_operations + plan.iterations)
                            >= plan.warmup_operations;
                        run_index += 1;
                        let mut tick = 0;
                        trial(size, Unpaced, |timing| {
                            tick += 1;
                            if record && (2..=transition).contains(&tick) {
                                let ns = duration_ns(timing.finished - timing.woke) as f64;
                                ticks.push(ns);
                                for (index, target) in targets.iter().enumerate() {
                                    if tick == *target {
                                        phases_samples[index].push(ns);
                                    }
                                }
                            }
                        });
                    })?;
                    if !trials.record.reached_minimum()
                        || ticks.len() != trials.samples.len() * (transition - 1)
                        || phases_samples
                            .iter()
                            .any(|samples| samples.len() != trials.samples.len())
                    {
                        return Err(format!("incomplete {size} path worker samples").into());
                    }
                    metrics.push(
                        MetricValue::from_samples(
                            define("worker_trial", MetricUnit::Nanoseconds)?,
                            &trials.samples,
                        )?
                        .with_sampling(trials.record),
                    );
                    metrics.push(MetricValue::from_samples(
                        define("worker", MetricUnit::Nanoseconds)?,
                        &ticks,
                    )?);
                    for (part, samples) in ["reactive", "returning", "transition"]
                        .into_iter()
                        .zip(phases_samples)
                    {
                        metrics.push(MetricValue::from_samples(
                            define(part, MetricUnit::Nanoseconds)?,
                            &samples,
                        )?);
                    }
                }
                _ => return Err(format!("unsupported mode: {mode:?}").into()),
            }
        }
        measure_operations(request, size, targets, plan, &mut metrics)?;
    }
    Ok(metrics)
}

/**
 * Measure flag writes and queue selection in separate batches. Synthetic flag
 * writes repeat indices modulo the path count and increment the counter on
 * every call; production marks each pending path only once.
 */
fn measure_operations(
    request: &ExternalRequest,
    size: usize,
    targets: [usize; 3],
    plan: SamplingPlan,
    metrics: &mut Vec<MetricValue>,
) -> Result<(), Box<dyn Error>> {
    let batch = request.settings.batch_size;
    let batch_plan = SamplingPlan {
        iterations: batch,
        ..plan
    };
    for &mode in &request.modes {
        let define = |part, unit| definition(request, mode, size, part, targets, unit);
        for part in ["flag_mark", "queue_rotate", "report_retry"] {
            let mut retry = ReportRetry::new(size);
            let mut flags = Flags::new(size);
            let mut queue = Queue::new(size);
            let mut index = 0;
            let mut operation = || {
                if part == "flag_mark" {
                    let marked = black_box(&mut flags).mark(black_box(index));
                    black_box(marked);
                    index = (index + 1) % size;
                } else if part == "queue_rotate" {
                    black_box(black_box(&mut queue).rotate());
                } else {
                    let next = (index + 1) % size;
                    black_box(&mut retry).transition(index, next);
                    index = next;
                }
            };
            match mode {
                MetricMode::Latency => {
                    let samples = sample_adaptive_average_ns(&batch_plan, operation)?;
                    if !samples.record.reached_minimum() {
                        return Err(format!("incomplete {size} path {part} samples").into());
                    }
                    metrics.push(
                        MetricValue::from_samples(
                            define(part, MetricUnit::Nanoseconds)?,
                            &samples.samples,
                        )?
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
                        return Err(
                            format!("{size} path {part} heap activity: {counters:?}").into()
                        );
                    }
                    metrics.push(MetricValue::from_value(
                        define(part, MetricUnit::Count)?,
                        0.,
                    )?);
                }
                MetricMode::Workload => {}
                _ => return Err(format!("unsupported mode: {mode:?}").into()),
            }
        }
    }
    Ok(())
}

/**
 * Run the benchmark through the official external protocol.
 */
fn main() {
    if std::env::args().any(|arg| arg == "--request") {
        run_main(Benchmark);
    } else {
        println!("Run reactive_sequence through boundless-benchmark.");
    }
}
