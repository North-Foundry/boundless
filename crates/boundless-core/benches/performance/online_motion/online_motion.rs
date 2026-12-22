//! Single-tick latency and heap traffic for prepared online motion states.

use std::{error::Error, hint::black_box, time::Duration};

use boundless_benchmark::{
    external::{
        ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult,
        MEASUREMENT_METHODOLOGY_VERSION, run_main,
    },
    measurement::{
        SamplingPlan,
        allocations::{CountingAllocator, sample_allocations},
        sample_adaptive_prepared_ns,
    },
    metric::{
        MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
        MetricTolerance, MetricUnit, MetricValue,
    },
};
use boundless_core::{AxisKinematicLimit, OnlineMotion};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

struct OnlineMotionBenchmark;

impl ExternalBenchmark for OnlineMotionBenchmark {
    /**
     * Identify both measurement passes to the Git-aware runner.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-core:online_motion".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Allocations],
        }
    }

    /**
     * Report setup and measurement failures through the external protocol.
     */
    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        let identity = self.identity();
        match measure(request) {
            Ok(metrics) => ExternalResult::passed(&identity, metrics).expect("valid metrics"),
            Err(error) => ExternalResult::failed(&identity, error.to_string()),
        }
    }
}

#[derive(Clone, Copy)]
struct Tick {
    motion: OnlineMotion,
    target: f64,
    duration: Duration,
}

type Scenario = (&'static str, Vec<Tick>);

impl Tick {
    /**
     * Consume the complete result and keep the public call opaque to the optimizer.
     */
    fn evaluate(&mut self) {
        black_box(self.motion.tick(self.target, self.duration)).expect("prevalidated tick");
    }
}

/**
 * Capture consecutive inputs before measurement so warm-up cannot turn a
 * transient into a cruise. Check each resulting state outside the timer.
 */
fn sequence(mut motion: OnlineMotion, targets: &[f64], duration: Duration) -> Vec<Tick> {
    targets
        .iter()
        .map(|&target| {
            let tick = Tick {
                motion,
                target,
                duration,
            };
            let state = motion.tick(target, duration).expect("valid fixture");
            assert!(
                state.position.is_finite()
                    && state.velocity.abs() <= 4.0
                    && state.acceleration.abs() <= 8.0
            );
            tick
        })
        .collect()
}

/**
 * Start the reversal half a millisecond before the velocity sign change.
 * The longer transition starts with positive acceleration and ends in cruise.
 */
fn scenarios() -> Result<[Scenario; 6], Box<dyn Error>> {
    let period = Duration::from_millis(1);
    let limits = AxisKinematicLimit::new(Some(4.0), Some(8.0), None, Some(40.0))?;
    let rest = OnlineMotion::new(0.0, limits)?;
    let mut cruise = rest;
    let settled = cruise.tick(4.0, Duration::from_secs(1))?;
    assert_eq!((settled.velocity, settled.acceleration), (4.0, 0.0));
    let mut crossing = cruise;
    assert!(
        crossing
            .tick(-4.0, Duration::from_micros(599_500))?
            .velocity
            > 0.0
    );
    let mut probe = crossing;
    assert!(probe.tick(-4.0, period)?.velocity < 0.0);
    let mut rising = rest;
    assert!(rising.tick(4.0, Duration::from_millis(100))?.acceleration > 0.0);
    let long = Duration::from_secs(2);
    probe = rising;
    let reversed = probe.tick(-4.0, long)?;
    assert_eq!((reversed.velocity, reversed.acceleration), (-4.0, 0.0));

    Ok([
        ("cruise", sequence(cruise, &[4.0], period)),
        ("acceleration", sequence(rest, &[4.0], period)),
        ("deceleration", sequence(cruise, &[0.0], period)),
        ("reversal", sequence(crossing, &[-4.0], period)),
        (
            "retarget",
            sequence(rest, &[4.0, -3.0, 2.0, 1.0, -4.0, 0.0, -1.0, 3.0], period),
        ),
        ("five_phases", sequence(rising, &[-4.0], long)),
    ])
}

/**
 * Preserve single-call latency distributions. The separate allocation pass
 * observes a fixed batch and never participates in adaptive sampling.
 */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    let mut metrics = Vec::new();
    for (name, ticks) in scenarios()? {
        for &mode in &request.modes {
            let latency = mode == MetricMode::Latency;
            let iterations = if latency {
                plan.iterations
            } else {
                request.settings.batch_size
            };
            let aggregation = if latency {
                MetricAggregation::Median
            } else {
                MetricAggregation::Single
            };
            let comparison = MetricComparability::new(
                &request.benchmark_id,
                request.benchmark_version,
                request.implementation_version,
                MEASUREMENT_METHODOLOGY_VERSION,
                mode,
                aggregation,
            )
            .with_parameter("scenario", name)
            .with_parameter("tick_ns", ticks[0].duration.as_nanos().to_string())
            .with_parameter("sequence_length", ticks.len().to_string())
            .with_parameter("limits_v_a_j", "4,8,40")
            .with_parameter("warmup", plan.warmup_operations.to_string())
            .with_parameter("iterations", iterations.to_string());

            if latency {
                if iterations != 1 {
                    return Err("individual tick latency requires --iterations 1".into());
                }
                // Warm the same snapshot that will be timed. Advance exactly
                // once per sample even when warm-up spans a whole sequence.
                let per_sample = usize::try_from(
                    plan.warmup_operations
                        .checked_add(1)
                        .ok_or("warm-up overflow")?,
                )?;
                let mut fixtures = ticks
                    .iter()
                    .copied()
                    .cycle()
                    .flat_map(|tick| std::iter::repeat_n(tick, per_sample));
                let prepare = || black_box(fixtures.next().expect("nonempty fixture"));
                let samples = sample_adaptive_prepared_ns(&plan, prepare, Tick::evaluate)?;
                let definition = MetricDefinition::new(
                    format!("{name}_latency"),
                    format!("{name} tick latency"),
                    MetricUnit::Nanoseconds,
                    MetricDirection::LowerIsBetter,
                    MetricTolerance::default_timing(),
                    comparison
                        .with_parameter("repetitions", plan.min_samples.to_string())
                        .with_parameter("max_samples", plan.max_samples.to_string())
                        .with_parameter("sampling_budget_ns", plan.budget.as_nanos().to_string())
                        .with_parameter(
                            "relative_sample_error_target",
                            plan.relative_sample_error.to_string(),
                        ),
                )?;
                metrics.push(
                    MetricValue::from_samples(definition, &samples.samples)?
                        .with_sampling(samples.record),
                );
            } else {
                let mut fixtures = ticks.iter().copied().cycle();
                let counters = sample_allocations(plan.warmup_operations, iterations, || {
                    black_box(fixtures.next().expect("nonempty fixture")).evaluate()
                })?
                .counters;
                for (counter, value) in [
                    ("allocations", counters.allocation_count),
                    ("reallocations", counters.reallocation_count),
                    ("deallocations", counters.deallocation_count),
                ] {
                    let definition = MetricDefinition::new(
                        format!("{name}_{counter}"),
                        format!("{name} batch {counter}"),
                        MetricUnit::Count,
                        MetricDirection::LowerIsBetter,
                        MetricTolerance::exact(),
                        comparison.clone().deterministic(),
                    )?;
                    metrics.push(MetricValue::from_value(definition, value as f64)?);
                }
            }
        }
    }
    Ok(metrics)
}

/**
 * Execute only through the shared request and response protocol.
 */
fn main() {
    run_main(OnlineMotionBenchmark);
}
