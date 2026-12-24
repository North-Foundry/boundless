//! Measure periodic retraction through the CNC worker.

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
    periodic_retraction_workload::{PARTS, phases, timer_tick, trial},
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
     * Identify the workload and supported measurement modes.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-cnc:periodic_retraction".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Allocations],
        }
    }

    /**
     * Return measurements or a protocol failure.
     */
    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        match measure(request) {
            Ok(metrics) => {
                ExternalResult::passed(&self.identity(), metrics).expect("valid metrics")
            }
            Err(error) => ExternalResult::failed(&self.identity(), error.to_string()),
        }
    }
}

/**
 * Describe the fixture and measurement boundary for comparisons.
 */
fn definition(
    request: &ExternalRequest,
    mode: MetricMode,
    part: &str,
    targets: &[usize; 6],
    end: usize,
) -> Result<MetricDefinition, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    let allocation = mode == MetricMode::Allocations;
    let mut comparison = MetricComparability::new(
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
    .with_parameter("mixed_xy_elements", "10")
    .with_parameter("period_ns", "1000000")
    .with_parameter("limits_v_a_j", "1,100,10000")
    .with_parameter("advance_retract_return", "1,0.75,1")
    .with_parameter("periodic_return_velocity", "1")
    .with_parameter("demand", "+1")
    .with_parameter("max_duration_ms", "180")
    .with_parameter("interval_ms", "60")
    .with_parameter("dwell_ms", "20")
    .with_parameter("targets", format!("{targets:?}"))
    .with_parameter("completion_tick", end.to_string())
    .with_parameter("batch_size", request.settings.batch_size.to_string())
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
    if allocation {
        comparison = comparison.deterministic();
    }
    Ok(MetricDefinition::new(
        format!(
            "{part}_{}",
            if allocation { "heap_calls" } else { "latency" }
        ),
        part.to_owned(),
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
        comparison,
    )?)
}

/**
 * Sample complete worker exchanges and the shared timer operation.
 */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    if plan.iterations != 1 {
        return Err("one worker trial per observation required".into());
    }
    let (targets, end) = phases();
    let mut metrics = Vec::new();
    for &mode in &request.modes {
        let define = |part| definition(request, mode, part, &targets, end);
        match mode {
            MetricMode::Latency => {
                let mut ticks = Vec::with_capacity(plan.max_samples as usize * end);
                let mut phase_samples: [Vec<f64>; 6] =
                    std::array::from_fn(|_| Vec::with_capacity(plan.max_samples as usize));
                let mut run_index = 0;
                let trials = sample_adaptive_average_ns(&plan, || {
                    let record = run_index % (plan.warmup_operations + plan.iterations)
                        >= plan.warmup_operations;
                    run_index += 1;
                    let mut tick = 0;
                    trial(end, Unpaced, |timing| {
                        tick += 1;
                        if record && (2..=end).contains(&tick) {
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
                    || ticks.len() != trials.samples.len() * (end - 1)
                    || phase_samples
                        .iter()
                        .any(|samples| samples.len() != trials.samples.len())
                {
                    return Err("incomplete periodic worker samples".into());
                }
                metrics.push(
                    MetricValue::from_samples(define("worker_trial")?, &trials.samples)?
                        .with_sampling(trials.record),
                );
                metrics.push(MetricValue::from_samples(define("worker")?, &ticks)?);
                for (part, samples) in PARTS.into_iter().zip(phase_samples) {
                    metrics.push(MetricValue::from_samples(define(part)?, &samples)?);
                }
            }
            MetricMode::Allocations => {
                for _ in 0..plan.warmup_operations {
                    trial(end, Unpaced, |_| {});
                }
                let mut tick = 0;
                let mut tracker = None;
                let mut counters = None;
                trial(end, Unpaced, |_| {
                    tick += 1;
                    if tick == 1 {
                        tracker = Some(AllocationTracker::start());
                    }
                    if tick == end {
                        counters = Some(tracker.take().unwrap().snapshot().counters);
                    }
                });
                if counters != Some(AllocationCounters::default()) {
                    return Err(format!("worker heap activity: {counters:?}").into());
                }
                metrics.push(MetricValue::from_value(define("worker")?, 0.)?);
            }
            _ => return Err(format!("unsupported mode: {mode:?}").into()),
        }

        let batch = request.settings.batch_size;
        let batch_plan = SamplingPlan {
            iterations: batch,
            ..plan
        };
        let mut elapsed = Duration::ZERO;
        let mut operation = || {
            elapsed = black_box(timer_tick(black_box(elapsed))).0;
        };
        match mode {
            MetricMode::Latency => {
                let samples = sample_adaptive_average_ns(&batch_plan, operation)?;
                if !samples.record.reached_minimum() {
                    return Err("incomplete timer samples".into());
                }
                metrics.push(
                    MetricValue::from_samples(define("timer")?, &samples.samples)?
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
                metrics.push(MetricValue::from_value(define("timer")?, 0.)?);
            }
            _ => unreachable!(),
        }
    }
    Ok(metrics)
}

/**
 * Run through the official external benchmark protocol.
 */
fn main() {
    if std::env::args().any(|arg| arg == "--request") {
        run_main(Benchmark);
    } else {
        println!("Run periodic_retraction through boundless-benchmark.");
    }
}
