//! Compare cyclic and external reactive control in the CNC worker.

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
    cyclic_control_workload::{
        ELEMENTS, PRIME, Scenario, control_tick, controller_fixture, math_fixture, math_tick, trial,
    },
    reactive_circular_path_workload::{END, LIMITS, RETRACT, REVERSE},
};
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

struct Benchmark;
struct Unpaced;

impl CycleScheduler for Unpaced {
    /**
     * Use the inherited scheduling policy.
     */
    fn prepare(&mut self, _: Duration) -> Result<SchedulingStatus, SchedulingError> {
        Ok(SchedulingStatus {
            policy: "unpaced",
            fallback: None,
        })
    }

    /**
     * Advance without a deadline wait.
     */
    fn wait_until(&mut self, _: Instant) -> Result<(), SchedulingError> {
        Ok(())
    }
}

impl ExternalBenchmark for Benchmark {
    /**
     * Identify the workload and supported measurements.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-cnc:cyclic_control".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Allocations],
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
 * Measure isolated operations and complete worker trials using the shared toolkit.
 */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    if plan.iterations != 1 {
        return Err("one operation per observation required".into());
    }
    let control_plan = SamplingPlan {
        iterations: request.settings.batch_size,
        ..plan
    };
    let mut metrics = Vec::new();
    for scenario in [Scenario::Mono, Scenario::Mixed, Scenario::Composite] {
        for &mode in &request.modes {
            let allocation = mode == MetricMode::Allocations;
            let definition = |name: &str, part: &str| -> Result<_, Box<dyn Error>> {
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
                .with_parameter("scenario", scenario.name())
                .with_parameter("part", part)
                .with_parameter("period_ns", LIMITS.cycle.as_nanos().to_string())
                .with_parameter(
                    "limits_v_a_j",
                    format!(
                        "{},{},{}",
                        LIMITS.velocity, LIMITS.acceleration, LIMITS.jerk
                    ),
                )
                .with_parameter("requests", "1,-1,1")
                .with_parameter("retract_tick", RETRACT.to_string())
                .with_parameter("reverse_tick", REVERSE.to_string())
                .with_parameter("last_tick", END.to_string())
                .with_parameter("mixed_elements", ELEMENTS.to_string())
                .with_parameter(
                    "peer_velocity",
                    if matches!(scenario, Scenario::Composite) {
                        "0.5"
                    } else {
                        "held"
                    },
                )
                .with_parameter("law", "input * 0.5")
                .with_parameter("first_tick", "2")
                .with_parameter("prime_ticks", PRIME.to_string())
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
                Ok(MetricDefinition::new(
                    format!(
                        "{}_{}_{}",
                        scenario.name(),
                        name,
                        if allocation { "heap_calls" } else { "latency" }
                    ),
                    format!("{} {name} {part}", scenario.name()),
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
                )?)
            };
            for cyclic in [false, true] {
                let name = if cyclic {
                    "cyclic_worker"
                } else {
                    "external_worker"
                };
                if allocation {
                    for _ in 0..plan.warmup_operations {
                        trial(scenario, cyclic, Unpaced, |_| {});
                    }
                    let mut tick = 0;
                    let mut tracker = None;
                    let mut counters = None;
                    trial(scenario, cyclic, Unpaced, |_| {
                        tick += 1;
                        if tick == 1 {
                            tracker = Some(AllocationTracker::start());
                        }
                        if tick == END {
                            counters = Some(tracker.take().unwrap().snapshot().counters);
                        }
                    });
                    if counters != Some(AllocationCounters::default()) {
                        return Err(format!("{name} heap activity: {counters:?}").into());
                    }
                    metrics.push(MetricValue::from_value(definition(name, name)?, 0.)?);
                } else {
                    let mut ticks = Vec::with_capacity(plan.max_samples as usize * (END - 1));
                    let mut run_index = 0;
                    let trials = sample_adaptive_average_ns(&plan, || {
                        let record = run_index % (plan.warmup_operations + plan.iterations)
                            >= plan.warmup_operations;
                        run_index += 1;
                        let mut tick = 0;
                        trial(scenario, cyclic, Unpaced, |timing| {
                            tick += 1;
                            if record && (2..=END).contains(&tick) {
                                ticks.push(duration_ns(timing.finished - timing.woke) as f64);
                            }
                        });
                    })?;
                    if !trials.record.reached_minimum()
                        || ticks.len() != trials.samples.len() * (END - 1)
                    {
                        return Err(format!("incomplete {name} samples").into());
                    }
                    metrics.push(
                        MetricValue::from_samples(
                            definition(&format!("{name}_trial"), name)?,
                            &trials.samples,
                        )?
                        .with_sampling(trials.record),
                    );
                    metrics.push(MetricValue::from_samples(definition(name, name)?, &ticks)?);
                }
            }
            if matches!(scenario, Scenario::Composite) {
                continue;
            }
            if allocation {
                for (name, control) in [("controller", true), ("math", false)] {
                    for _ in 0..plan.warmup_operations {
                        if control {
                            control_tick(&controller_fixture());
                        } else {
                            math_tick(&mut math_fixture(scenario));
                        }
                    }
                    let (_, counters) = if control {
                        let fixture = controller_fixture();
                        measure_operation(|| {
                            for _ in 0..request.settings.batch_size {
                                control_tick(black_box(&fixture));
                            }
                        })
                    } else {
                        for _ in 0..request.settings.batch_size {
                            let mut fixture = math_fixture(scenario);
                            let (_, counters) =
                                measure_operation(|| math_tick(black_box(&mut fixture)));
                            if counters != AllocationCounters::default() {
                                return Err(format!("{name} heap activity: {counters:?}").into());
                            }
                        }
                        ((), AllocationCounters::default())
                    };
                    if counters != AllocationCounters::default() {
                        return Err(format!("{name} heap activity: {counters:?}").into());
                    }
                    metrics.push(MetricValue::from_value(definition(name, name)?, 0.)?);
                }
            } else {
                let fixture = controller_fixture();
                let control = sample_adaptive_average_ns(&control_plan, || {
                    control_tick(black_box(&fixture))
                })?;
                let math = sample_adaptive_prepared_ns(
                    &plan,
                    || math_fixture(scenario),
                    |fixture| math_tick(black_box(fixture)),
                )?;
                for (name, samples) in [("controller", control), ("math", math)] {
                    if !samples.record.reached_minimum() {
                        return Err(format!("incomplete {name} samples").into());
                    }
                    metrics.push(
                        MetricValue::from_samples(definition(name, name)?, &samples.samples)?
                            .with_sampling(samples.record),
                    );
                }
            }
        }
    }
    Ok(metrics)
}

/**
 * Run only through the official external protocol.
 */
fn main() {
    if std::env::args().any(|arg| arg == "--request") {
        run_main(Benchmark);
    } else {
        println!("Run cyclic_control through boundless-benchmark.");
    }
}
