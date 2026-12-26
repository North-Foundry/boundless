//! Measure external reactive control in the CNC worker.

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
use boundless_cnc::external_control_workload::response::cases;
use boundless_cnc::{
    CycleScheduler, SchedulingError, SchedulingStatus,
    external_control_workload::{END, Scale, image, phases, signal_tick, trial},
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
     * Identify the external control workload and supported modes.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-cnc:external_control".into(),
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
 * Describe each measured operation and its comparable workload.
 */
fn definition(
    request: &ExternalRequest,
    mode: MetricMode,
    name: &str,
    part: &str,
) -> Result<MetricDefinition, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    let allocation = mode == MetricMode::Allocations;
    let [reversal, braking, opposite] = phases();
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
    .with_parameter("part", part)
    .with_parameter("period_ns", "1000000")
    .with_parameter("limits_v_a_j", "1,100,10000")
    .with_parameter("scale_advance_retract", "1,0.75")
    .with_parameter("requests", "+1,-1,+1")
    .with_parameter("retract_tick", "85")
    .with_parameter("reverse_tick", "220")
    .with_parameter("last_tick", END.to_string())
    .with_parameter("first_tick", "2")
    .with_parameter("phase_ticks", format!("{reversal},{braking},{opposite}"))
    .with_parameter("mixed_elements", "10")
    .with_parameter(
        "peer_velocity",
        if name == "composite" { "0.5" } else { "held" },
    )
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
            "{name}_{part}_{}",
            if allocation { "heap_calls" } else { "latency" }
        ),
        format!("{name} {part}"),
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
}

/**
 * Measure workers, isolated signal handling and conversion, and kinematic response.
 */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    if plan.iterations != 1 {
        return Err("one operation per observation required".into());
    }
    let mut metrics = Vec::new();
    for &mode in &request.modes {
        if mode == MetricMode::Workload {
            continue;
        }
        let allocation = mode == MetricMode::Allocations;
        for (name, composed) in [("standalone", false), ("composite", true)] {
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
                    return Err(format!("{name} worker heap activity: {counters:?}").into());
                }
                metrics.push(MetricValue::from_value(
                    definition(request, mode, name, "worker")?,
                    0.,
                )?);
            } else {
                let targets = phases();
                let mut ticks = Vec::with_capacity(plan.max_samples as usize * (END - 1));
                let mut phase_samples: [Vec<f64>; 3] =
                    std::array::from_fn(|_| Vec::with_capacity(plan.max_samples as usize));
                let mut run_index = 0;
                let trials = sample_adaptive_average_ns(&plan, || {
                    let record = run_index % (plan.warmup_operations + plan.iterations)
                        >= plan.warmup_operations;
                    run_index += 1;
                    let mut tick = 0;
                    trial(composed, Unpaced, |timing| {
                        tick += 1;
                        if record && (2..=END).contains(&tick) {
                            let ns = duration_ns(timing.finished - timing.woke) as f64;
                            ticks.push(ns);
                            for (i, target) in targets.iter().enumerate() {
                                if tick == *target {
                                    phase_samples[i].push(ns);
                                }
                            }
                        }
                    });
                })?;
                if !trials.record.reached_minimum()
                    || ticks.len() != trials.samples.len() * (END - 1)
                    || phase_samples
                        .iter()
                        .any(|samples| samples.len() != trials.samples.len())
                {
                    return Err(format!("incomplete {name} worker samples").into());
                }
                metrics.push(
                    MetricValue::from_samples(
                        definition(request, mode, name, "worker_trial")?,
                        &trials.samples,
                    )?
                    .with_sampling(trials.record),
                );
                metrics.push(MetricValue::from_samples(
                    definition(request, mode, name, "worker")?,
                    &ticks,
                )?);
                for (part, samples) in ["reversal_request", "braking", "opposite_velocity"]
                    .into_iter()
                    .zip(phase_samples)
                {
                    metrics.push(MetricValue::from_samples(
                        definition(request, mode, name, part)?,
                        &samples,
                    )?);
                }
            }
        }
        let batch = request.settings.batch_size;
        let scale = Scale::new(1., 0.75).unwrap();
        let mut image = image();
        let demands: Vec<_> = (0..batch)
            .map(|exchange| signal_tick(&mut image, exchange))
            .collect();
        let batch_plan = SamplingPlan {
            iterations: batch,
            ..plan
        };
        for part in ["signal", "conversion"] {
            let mut index = 0_u64;
            let mut operation = || {
                let exchange = index;
                index = index.wrapping_add(1);
                if part == "signal" {
                    black_box(signal_tick(&mut image, black_box(exchange)));
                } else {
                    black_box(
                        scale
                            .velocity(black_box(demands[(exchange % batch) as usize]))
                            .unwrap(),
                    );
                }
            };
            if allocation {
                for _ in 0..plan.warmup_operations {
                    operation();
                }
                let (_, counters) = measure_operation(|| {
                    for _ in 0..batch {
                        operation();
                    }
                });
                if counters != AllocationCounters::default() {
                    return Err(format!("{part} heap activity: {counters:?}").into());
                }
                metrics.push(MetricValue::from_value(
                    definition(request, mode, "isolated", part)?,
                    0.,
                )?);
            } else {
                let samples = sample_adaptive_average_ns(&batch_plan, operation)?;
                if !samples.record.reached_minimum() {
                    return Err(format!("incomplete {part} samples").into());
                }
                metrics.push(
                    MetricValue::from_samples(
                        definition(request, mode, "isolated", part)?,
                        &samples.samples,
                    )?
                    .with_sampling(samples.record),
                );
            }
        }
    }
    if request.modes.contains(&MetricMode::Workload) {
        metrics.extend(measure_kinematics(request)?);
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
        println!("Run external_control through boundless-benchmark.");
    }
}

/**
 * Preserve signed states and bracket zero crossings between samples.
 * These are logical workload observations without a speed preference.
 */
fn measure_kinematics(request: &ExternalRequest) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let mut metrics = Vec::new();
    for case in cases() {
        let result = case.measure(Unpaced);
        let comparison = MetricComparability::new(
            &request.benchmark_id,
            request.benchmark_version,
            request.implementation_version,
            MEASUREMENT_METHODOLOGY_VERSION,
            MetricMode::Workload,
            MetricAggregation::Single,
        )
        .with_parameter("case", case.name)
        .with_parameter("period_ns", case.period.as_nanos().to_string())
        .with_parameter("advance_mm_s", case.advance.to_string())
        .with_parameter("retract_mm_s", case.retract.to_string())
        .with_parameter("accel_mm_s2", case.acceleration.to_string())
        .with_parameter("decel_mm_s2", case.deceleration.to_string())
        .with_parameter("jerk_mm_s3", case.jerk.to_string())
        .with_parameter("exchange", result.acquired.to_string())
        .with_parameter("observation_ms", "1000")
        .deterministic();
        let ms = |ticks: usize| ticks as f64 * case.period.as_secs_f64() * 1000.;
        let mut record = |key: &str, symbol: &str, value: f64| -> Result<(), Box<dyn Error>> {
            let definition = MetricDefinition::new(
                format!("{}_{}", case.name, key),
                format!("{} {key}", case.name),
                MetricUnit::Custom(symbol.into()),
                MetricDirection::Neutral,
                MetricTolerance::exact(),
                comparison.clone(),
            )?;
            metrics.push(MetricValue::from_value(definition, value)?);
            Ok(())
        };
        record("acquisition", "tick", result.acquired as f64)?;
        record("application", "tick", result.applied as f64)?;
        record(
            "application_delay",
            "ms",
            ms(result.applied - result.acquired),
        )?;
        record("first_preparation", "tick", result.first_difference as f64)?;
        record(
            "first_distinct_exchange",
            "tick",
            (result.first_difference + 1) as f64,
        )?;
        record("initial_position", "mm", result.initial.position)?;
        record("initial_velocity", "mm/s", result.initial.velocity)?;
        record("initial_acceleration", "mm/s2", result.initial.acceleration)?;
        record("requested_velocity", "mm/s", result.target)?;
        record("zero_lower", "ms", ms(result.zero_lower))?;
        record("zero_upper", "ms", ms(result.zero_upper))?;
        record("opposite_velocity", "ms", ms(result.opposite))?;
        record("residual", "mm", result.residual)?;
        record("travel_to_opposite_sample", "mm", result.travel)?;
        record(
            "target_attained",
            "flag",
            f64::from(result.reached.is_some()),
        )?;
        if let Some(reached) = result.reached {
            record("target_reached", "ms", ms(reached))?;
        }
    }
    Ok(metrics)
}
