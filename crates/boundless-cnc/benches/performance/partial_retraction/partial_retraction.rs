//! Measure partial and origin retractions through the CNC worker.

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
        duration_ns, sample_adaptive_average_ns, sample_adaptive_prepared_ns,
    },
    metric::{
        MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
        MetricTolerance, MetricUnit, MetricValue,
    },
};
use boundless_cnc::{
    CycleScheduler, SchedulingError, SchedulingStatus,
    partial_retraction_workload::{
        BoundFixture, PARTS, fallback_phase, fallback_trial, phases, trial,
    },
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

struct Benchmark;
struct Unpaced;

impl CycleScheduler for Unpaced {
    /**
     * Select unpaced scheduling for logical exchanges.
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
            benchmark_id: "boundless-cnc:partial_retraction".into(),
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
 * Describe the common fixture and the actual sampling settings.
 */
fn definition(
    request: &ExternalRequest,
    mode: MetricMode,
    part: &str,
    scenario: &str,
    targets: &[usize],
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
    .with_parameter("scenario", scenario);
    if scenario != "scalar" {
        comparison = comparison
            .with_parameter("targets", format!("{targets:?}"))
            .with_parameter("window_end_tick", end.to_string());
    }
    comparison = match scenario {
        "origin" | "partial" | "fallback" => comparison
            .with_parameter(
                "demand",
                if scenario == "fallback" {
                    "+1 then -1 at tick 25"
                } else {
                    "+1"
                },
            )
            .with_parameter("velocity_scales", "1,0.75")
            .with_parameter("return_velocity", "1")
            .with_parameter("max_duration_ms", "180")
            .with_parameter("interval_ms", "60")
            .with_parameter("dwell_ms", "20")
            .with_parameter(
                "destination",
                match scenario {
                    "origin" => "origin",
                    "partial" => "distance 0.015",
                    _ => "distance 0.000001",
                },
            )
            .with_parameter("infeasible_policy", "return_to_origin"),
        _ => {
            let operation = part.strip_prefix("scalar_").expect("scalar operation");
            let (reverse_ticks, position, velocity, acceleration, target) =
                BoundFixture::new(operation).parameters();
            comparison
                .with_parameter("operation", operation)
                .with_parameter(
                    "forward_ticks",
                    if operation == "infeasible" {
                        "100"
                    } else {
                        "60"
                    },
                )
                .with_parameter("reverse_ticks", reverse_ticks.to_string())
                .with_parameter(
                    "state_s_v_a",
                    format!("{position:?},{velocity:?},{acceleration:?}"),
                )
                .with_parameter("target", format!("{target:?}"))
                .with_parameter(
                    "distance",
                    if operation == "infeasible" {
                        "current position"
                    } else {
                        "0.015"
                    },
                )
                .with_parameter(
                    "request_velocity",
                    if matches!(operation, "braking" | "remove" | "resume") {
                        "-1"
                    } else {
                        "none"
                    },
                )
        }
    };
    comparison = comparison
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
 * Sample matched worker phases and the real scalar operations.
 */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    if plan.iterations != 1 {
        return Err("one worker trial per observation required".into());
    }
    let mut metrics = Vec::new();
    for partial in [false, true] {
        let case = if partial { "partial" } else { "origin" };
        let (targets, end) = phases(partial);
        for &mode in &request.modes {
            let define = |part: &str| {
                definition(
                    request,
                    mode,
                    &format!("{case}_{part}"),
                    case,
                    &targets,
                    end,
                )
            };
            match mode {
                MetricMode::Latency => {
                    let mut ticks = Vec::with_capacity(plan.max_samples as usize * end);
                    let mut phases: [Vec<f64>; 7] =
                        std::array::from_fn(|_| Vec::with_capacity(plan.max_samples as usize));
                    let mut run_index = 0;
                    let trials = sample_adaptive_average_ns(&plan, || {
                        let record = run_index % (plan.warmup_operations + plan.iterations)
                            >= plan.warmup_operations;
                        run_index += 1;
                        let mut tick = 0;
                        trial(partial, end, Unpaced, |timing| {
                            tick += 1;
                            if record && (2..=end).contains(&tick) {
                                let ns = duration_ns(timing.finished - timing.woke) as f64;
                                ticks.push(ns);
                                for (index, target) in targets.iter().enumerate() {
                                    if tick == *target {
                                        phases[index].push(ns);
                                    }
                                }
                            }
                        });
                    })?;
                    if !trials.record.reached_minimum()
                        || ticks.len() != trials.samples.len() * (end - 1)
                        || phases
                            .iter()
                            .any(|samples| samples.len() != trials.samples.len())
                    {
                        return Err("incomplete worker samples".into());
                    }
                    metrics.push(
                        MetricValue::from_samples(define("trial")?, &trials.samples)?
                            .with_sampling(trials.record),
                    );
                    metrics.push(MetricValue::from_samples(define("worker")?, &ticks)?);
                    for (part, samples) in PARTS.into_iter().zip(phases) {
                        metrics.push(MetricValue::from_samples(define(part)?, &samples)?);
                    }
                }
                MetricMode::Allocations => {
                    for _ in 0..plan.warmup_operations {
                        trial(partial, end, Unpaced, |_| {});
                    }
                    let mut tick = 0;
                    let mut tracker = None;
                    let mut counters = None;
                    trial(partial, end, Unpaced, |_| {
                        tick += 1;
                        if tick == 1 {
                            tracker = Some(AllocationTracker::start());
                        }
                        if tick == end {
                            counters = Some(tracker.take().unwrap().snapshot().counters);
                        }
                    });
                    if counters != Some(AllocationCounters::default()) {
                        return Err(format!("{case} worker heap activity: {counters:?}").into());
                    }
                    metrics.push(MetricValue::from_value(define("worker")?, 0.)?);
                }
                _ => return Err(format!("unsupported mode: {mode:?}").into()),
            }
        }
    }

    let fallback = fallback_phase();
    let targets = [fallback];
    for &mode in &request.modes {
        let define =
            |part: &str| definition(request, mode, part, "fallback", &targets, fallback + 2);
        match mode {
            MetricMode::Latency => {
                let mut samples = Vec::with_capacity(plan.max_samples as usize);
                let mut run_index = 0;
                let trials = sample_adaptive_average_ns(&plan, || {
                    let record = run_index % (plan.warmup_operations + plan.iterations)
                        >= plan.warmup_operations;
                    run_index += 1;
                    let mut tick = 0;
                    fallback_trial(fallback, Unpaced, |timing| {
                        tick += 1;
                        if record && tick == fallback {
                            samples.push(duration_ns(timing.finished - timing.woke) as f64);
                        }
                    });
                })?;
                if !trials.record.reached_minimum() || samples.len() != trials.samples.len() {
                    return Err("incomplete fallback samples".into());
                }
                metrics.push(
                    MetricValue::from_samples(define("fallback_trial")?, &trials.samples)?
                        .with_sampling(trials.record),
                );
                metrics.push(MetricValue::from_samples(
                    define("fallback_trigger")?,
                    &samples,
                )?);
            }
            MetricMode::Allocations => {
                for _ in 0..plan.warmup_operations {
                    fallback_trial(fallback, Unpaced, |_| {});
                }
                let mut tick = 0;
                let mut tracker = None;
                let mut counters = None;
                fallback_trial(fallback, Unpaced, |_| {
                    tick += 1;
                    if tick == 1 {
                        tracker = Some(AllocationTracker::start());
                    }
                    if tick == fallback + 2 {
                        counters = Some(tracker.take().unwrap().snapshot().counters);
                    }
                });
                if counters != Some(AllocationCounters::default()) {
                    return Err(format!("fallback worker heap activity: {counters:?}").into());
                }
                metrics.push(MetricValue::from_value(define("fallback_worker")?, 0.)?);
            }
            _ => return Err(format!("unsupported mode: {mode:?}").into()),
        }

        for operation in [
            "destination",
            "apply",
            "infeasible",
            "braking",
            "remove",
            "resume",
        ] {
            let name = format!("scalar_{operation}");
            match mode {
                MetricMode::Latency => {
                    let samples = sample_adaptive_prepared_ns(
                        &plan,
                        || BoundFixture::new(operation),
                        |fixture| black_box(fixture).operate(operation),
                    )?;
                    if !samples.record.reached_minimum() {
                        return Err(format!("{name}: incomplete samples").into());
                    }
                    metrics.push(
                        MetricValue::from_samples(define(&name)?, &samples.samples)?
                            .with_sampling(samples.record),
                    );
                }
                MetricMode::Allocations => {
                    let batch = request.settings.batch_size as usize;
                    for _ in 0..plan.warmup_operations {
                        BoundFixture::new(operation).operate(operation);
                    }
                    let mut fixtures: Vec<_> =
                        (0..batch).map(|_| BoundFixture::new(operation)).collect();
                    let (_, counters) = measure_operation(|| {
                        for fixture in &mut fixtures {
                            black_box(fixture).operate(operation);
                        }
                    });
                    if counters != AllocationCounters::default() {
                        return Err(format!("{name} heap activity: {counters:?}").into());
                    }
                    metrics.push(MetricValue::from_value(define(&name)?, 0.)?);
                }
                _ => unreachable!(),
            }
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
        println!("Run partial_retraction through boundless-benchmark.");
    }
}
