//! Latency and heap traffic for online motion ticks and reactive line travel.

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
use boundless_core::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath, OnlineMotion,
    ReactiveLinearPath,
};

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
            benchmark_version: 2,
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

const LINE_PERIOD: Duration = Duration::from_millis(10);
const MAX_LINE_TICKS: usize = 4096;

/**
 * Prepare a diagonal line with two moving axes and a stationary third axis.
 * Construction and limit projection stay outside the measured operation.
 */
fn reactive_line() -> Result<ReactiveLinearPath, Box<dyn Error>> {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()?;
    let path = LinearPath::new(
        axes.position([0.0, 0.0, 0.0])?,
        axes.position([0.6, 0.8, 0.0])?,
    )?;
    let limit = AxisKinematicLimit::new(Some(4.0), Some(8.0), None, Some(40.0))?;
    let limits = AxisKinematicLimits::new(axes, vec![limit; 3])?;
    Ok(ReactiveLinearPath::new(path, &limits)?)
}

/**
 * Advance to a resting endpoint, with a fixed bound on the number of ticks.
 * The line controller supplies the braking velocity as the endpoint nears.
 */
fn reach_endpoint(line: &mut ReactiveLinearPath, request: f64, endpoint: f64) {
    for _ in 0..MAX_LINE_TICKS {
        let state = black_box(line.tick(request, LINE_PERIOD)).expect("valid reactive tick");
        if state.position == endpoint && state.velocity == 0.0 && state.acceleration == 0.0 {
            return;
        }
    }
    panic!("reactive line did not reach a resting endpoint");
}

/**
 * Traverse to the far endpoint, then reverse from rest back to the start.
 * Each measured operation includes both braking intervals and all tick calls.
 */
fn exercise_line(line: &mut ReactiveLinearPath) {
    let length = line.length().value();
    reach_endpoint(line, 4.0, length);
    reach_endpoint(line, -4.0, 0.0);
}

/**
 * Measure each scenario with the same timing and heap primitives. The two
 * fixture factories keep preparation outside the timed interval and allow
 * the allocation pass to advance through its own sequence.
 */
fn measure_case<P>(
    request: &ExternalRequest,
    (name, tick_ns, sequence_length): (&str, u128, usize),
    parameters: &[(&str, &str)],
    mut prepare_latency: impl FnMut() -> P,
    mut prepare_batch: impl FnMut() -> P,
    mut evaluate: impl FnMut(&mut P),
    metrics: &mut Vec<MetricValue>,
) -> Result<(), Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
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
        let mut comparison = MetricComparability::new(
            &request.benchmark_id,
            request.benchmark_version,
            request.implementation_version,
            MEASUREMENT_METHODOLOGY_VERSION,
            mode,
            aggregation,
        )
        .with_parameter("scenario", name)
        .with_parameter("tick_ns", tick_ns.to_string())
        .with_parameter("sequence_length", sequence_length.to_string())
        .with_parameter("limits_v_a_j", "4,8,40")
        .with_parameter("warmup", plan.warmup_operations.to_string())
        .with_parameter("iterations", iterations.to_string());
        for &(key, value) in parameters {
            comparison = comparison.with_parameter(key, value);
        }

        if latency {
            let samples = sample_adaptive_prepared_ns(&plan, &mut prepare_latency, &mut evaluate)?;
            let definition = MetricDefinition::new(
                format!("{name}_latency"),
                if parameters.is_empty() {
                    format!("{name} tick latency")
                } else {
                    format!("{name} latency")
                },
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
            let counters = sample_allocations(plan.warmup_operations, iterations, || {
                evaluate(&mut prepare_batch())
            })?
            .counters;
            for (counter, value) in [
                ("allocations", counters.allocation_count),
                ("reallocations", counters.reallocation_count),
                ("deallocations", counters.deallocation_count),
            ] {
                if name == "reactive_round_trip" && value != 0 {
                    return Err(
                        format!("unexpected {counter} during bounded evaluation: {value}").into(),
                    );
                }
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
    Ok(())
}

/**
 * Run the original tick cases and the bounded reactive line exercise.
 */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let mut metrics = Vec::new();
    let plan = SamplingPlan::from_settings(&request.settings);
    if request.modes.contains(&MetricMode::Latency) && plan.iterations != 1 {
        return Err("individual tick latency requires --iterations 1".into());
    }
    let per_sample = usize::try_from(
        plan.warmup_operations
            .checked_add(1)
            .ok_or("warm-up overflow")?,
    )?;
    for (name, ticks) in scenarios()? {
        let mut latency_fixtures = ticks
            .iter()
            .copied()
            .cycle()
            .flat_map(|tick| std::iter::repeat_n(tick, per_sample));
        let mut batch_fixtures = ticks.iter().copied().cycle();
        measure_case(
            request,
            (name, ticks[0].duration.as_nanos(), ticks.len()),
            &[],
            || black_box(latency_fixtures.next().expect("nonempty fixture")),
            || black_box(batch_fixtures.next().expect("nonempty fixture")),
            Tick::evaluate,
            &mut metrics,
        )?;
    }
    let mut probe = reactive_line()?;
    assert_eq!(probe.axes().len(), 3);
    exercise_line(&mut probe);
    assert_eq!(probe.state().position, 0.);
    let mut line = reactive_line()?;
    measure_case(
        request,
        ("reactive_round_trip", LINE_PERIOD.as_nanos(), 1),
        &[
            ("line_delta", "0.6,0.8,0"),
            ("requests", "4,-4"),
            ("tick_bound_per_leg", "4096"),
        ],
        || (),
        || (),
        |_| exercise_line(&mut line),
        &mut metrics,
    )?;
    Ok(metrics)
}

/**
 * Execute only through the shared request and response protocol.
 */
fn main() {
    run_main(OnlineMotionBenchmark);
}
