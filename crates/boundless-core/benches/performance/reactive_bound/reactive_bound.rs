//! Temporary scalar bounds on prepared reactive paths.

use std::{error::Error, f64::consts::FRAC_PI_2, hint::black_box, time::Duration};

use boundless_benchmark::{
    external::{
        ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult,
        MEASUREMENT_METHODOLOGY_VERSION, run_main,
    },
    measurement::{
        SamplingPlan,
        allocations::{CountingAllocator, measure_operation},
        sample_adaptive_prepared_ns,
    },
    metric::{
        MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
        MetricTolerance, MetricUnit, MetricValue,
    },
};
use boundless_core::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, LinearPath, Path, PathElement,
    ReactiveGeometricPath, ReactiveLinearPath, ReactivePathError,
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const PERIOD: Duration = Duration::from_millis(1);
const REQUEST: f64 = 4.;
const MIXED_STEP: Duration = Duration::from_millis(100);
const MIXED_TARGET: f64 = 5.;

/**
 * Build the axis space and common derivative limits outside measurement.
 */
fn configuration() -> (AxisSpace, AxisKinematicLimits) {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let limit = AxisKinematicLimit::new(Some(4.), Some(8.), None, Some(40.)).unwrap();
    let limits = AxisKinematicLimits::new(space.clone(), [limit; 2]).unwrap();
    (space, limits)
}

/**
 * Construct a line in the fixture space.
 */
fn line(space: &AxisSpace, start: [f64; 2], end: [f64; 2]) -> LinearPath {
    LinearPath::new(space.position(start).unwrap(), space.position(end).unwrap()).unwrap()
}

/**
 * Prepare reusable snapshots for the six single line scenarios.
 * Cloning these snapshots is outside the measured interval.
 */
struct LinearFixtures {
    forward: ReactiveLinearPath,
    retreat: ReactiveLinearPath,
    brake: ReactiveLinearPath,
    bound: f64,
    reject_target: f64,
}

impl LinearFixtures {
    /**
     * Find the first braking tick on a retreat toward an internal bound.
     */
    fn new() -> Self {
        let (space, limits) = configuration();
        let mut forward =
            ReactiveLinearPath::new(line(&space, [0., 0.], [30., 0.]), &limits).unwrap();
        let state = forward.tick(REQUEST, Duration::from_secs(2)).unwrap();
        assert_eq!((state.velocity, state.acceleration), (REQUEST, 0.));
        let bound = state.position - 3.;
        assert!(bound > 0.);
        let mut retreat = forward.clone();
        retreat.try_set_lower_bound(bound).unwrap();
        for _ in 0..2_000 {
            let state = retreat.tick(-REQUEST, PERIOD).unwrap();
            if state.velocity < -1. {
                break;
            }
        }
        assert!(retreat.state().velocity < -1.);
        let mut brake = retreat.clone();
        let mut found = false;
        for _ in 0..5_000 {
            let mut next = brake.clone();
            let state = next.tick(-REQUEST, PERIOD).unwrap();
            if state.velocity < 0. && state.acceleration > 0. {
                found = true;
                break;
            }
            brake = next;
        }
        assert!(found, "internal braking phase not found");
        let reject_target = retreat.state().position;
        Self {
            forward,
            retreat,
            brake,
            bound,
            reject_target,
        }
    }

    /**
     * Return a snapshot in the phase named by the scenario.
     */
    fn prepare(&self, scenario: Scenario) -> ReactiveLinearPath {
        match scenario {
            Scenario::Reject => self.retreat.clone(),
            Scenario::Brake => self.brake.clone(),
            Scenario::Clear | Scenario::Cruise => self.bounded_cruise(),
            _ => self.forward.clone(),
        }
    }

    /**
     * Enable the bound on the forward cruise snapshot.
     */
    fn bounded_cruise(&self) -> ReactiveLinearPath {
        let mut path = self.forward.clone();
        path.try_set_lower_bound(self.bound).unwrap();
        path
    }

    /**
     * Execute exactly the operation identified by the scenario.
     */
    fn evaluate(&self, scenario: Scenario, path: &mut ReactiveLinearPath) {
        match scenario {
            Scenario::Set => {
                black_box(path.try_set_lower_bound(black_box(self.bound))).unwrap();
            }
            Scenario::Reject => {
                let _ = black_box(path.try_set_lower_bound(black_box(self.reject_target)));
            }
            Scenario::Clear => {
                black_box(&mut *path).clear_lower_bound();
            }
            Scenario::Brake => {
                black_box(path.tick(black_box(-REQUEST), PERIOD)).unwrap();
            }
            Scenario::Cruise | Scenario::Free => {
                black_box(path.tick(black_box(REQUEST), PERIOD)).unwrap();
            }
            _ => unreachable!(),
        }
        black_box(&*path);
    }

    /**
     * Check the selected phases before timing.
     */
    fn preflight(&self) {
        let mut path = self.forward.clone();
        path.try_set_lower_bound(self.bound).unwrap();
        let mut path = self.retreat.clone();
        let before = path.state();
        assert_eq!(
            path.try_set_lower_bound(before.position),
            Err(ReactivePathError::InfeasibleLowerBound)
        );
        assert_eq!(path.state(), before);
        let mut path = self.brake.clone();
        let before = path.state();
        let after = path.tick(-REQUEST, PERIOD).unwrap();
        assert!(before.velocity < 0. && after.velocity < 0. && after.acceleration > 0.);
        assert!(after.position > self.bound);
        for scenario in Scenario::LINEAR {
            self.evaluate(scenario, &mut self.prepare(scenario));
        }
    }
}

/**
 * Prepare a line, arc and line with the active element after the target.
 * The bound lies on the first line and is selected by scalar distance.
 */
fn mixed_path() -> ReactiveGeometricPath {
    let (space, limits) = configuration();
    let arc = CircularArc::new(
        space.position([0., 2.]).unwrap(),
        [0, 1],
        2.,
        -FRAC_PI_2,
        FRAC_PI_2,
    )
    .unwrap();
    let mut start = [0.; 2];
    let mut end = [0.; 2];
    arc.sample(0., &mut start).unwrap();
    arc.sample(1., &mut end).unwrap();
    let first = line(&space, [start[0] - 10., start[1]], start);
    let last = line(&space, end, [end[0], end[1] + 10.]);
    let mut path = ReactiveGeometricPath::new(
        [
            PathElement::Line(first),
            PathElement::Arc(arc),
            PathElement::Line(last),
        ],
        &limits,
    )
    .unwrap();
    for _ in 0..1_000 {
        let state = path.tick(REQUEST, MIXED_STEP).unwrap();
        if path.active_element() == 2 && state.velocity > 0. {
            assert!(state.position > MIXED_TARGET);
            return path;
        }
    }
    panic!("mixed fixture did not reach the final line");
}

/**
 * Identify operations with distinct state and measurement boundaries.
 */
#[derive(Clone, Copy)]
enum Scenario {
    Set,
    Reject,
    Clear,
    Brake,
    Cruise,
    Free,
    MixedSet,
    MixedTick,
}

impl Scenario {
    const LINEAR: [Self; 6] = [
        Self::Set,
        Self::Reject,
        Self::Clear,
        Self::Brake,
        Self::Cruise,
        Self::Free,
    ];

    /**
     * Return the stable metric prefix.
     */
    fn name(self) -> &'static str {
        match self {
            Self::Set => "set_valid",
            Self::Reject => "reject_infeasible",
            Self::Clear => "clear",
            Self::Brake => "brake_internal",
            Self::Cruise => "cruise_bound",
            Self::Free => "tick_unbound",
            Self::MixedSet => "mixed_set_previous",
            Self::MixedTick => "mixed_tick_bound",
        }
    }
}

/**
 * Add the shared sampling settings and fixture parameters to a metric.
 */
fn comparison(
    request: &ExternalRequest,
    plan: &SamplingPlan,
    scenario: Scenario,
    mode: MetricMode,
) -> MetricComparability {
    let aggregation = if mode == MetricMode::Latency {
        MetricAggregation::Median
    } else {
        MetricAggregation::Single
    };
    MetricComparability::new(
        &request.benchmark_id,
        request.benchmark_version,
        request.implementation_version,
        MEASUREMENT_METHODOLOGY_VERSION,
        mode,
        aggregation,
    )
    .with_parameter("scenario", scenario.name())
    .with_parameter("linear_limits_v_a_j", "4,8,40")
    .with_parameter("tick_ns", PERIOD.as_nanos().to_string())
    .with_parameter("mixed_step_ns", MIXED_STEP.as_nanos().to_string())
    .with_parameter("mixed_target", MIXED_TARGET.to_string())
    .with_parameter("linear_length", "30")
    .with_parameter("mixed_geometry", "line 10, CCW quarter radius 2, line 10")
    .with_parameter("bound_distance_behind_forward", "3")
    .with_parameter("request", REQUEST.to_string())
    .with_parameter("warmup", plan.warmup_operations.to_string())
    .with_parameter(
        "iterations",
        if mode == MetricMode::Latency {
            plan.iterations
        } else {
            1
        }
        .to_string(),
    )
}

/**
 * Measure one operation on a prepared fixture. Count heap activity separately
 * on a fresh fixture, without counting construction or destruction.
 */
fn measure_case<P>(
    request: &ExternalRequest,
    plan: &SamplingPlan,
    scenario: Scenario,
    mut prepare: impl FnMut() -> P,
    mut evaluate: impl FnMut(&mut P),
    metrics: &mut Vec<MetricValue>,
) -> Result<(), Box<dyn Error>> {
    if request.modes.contains(&MetricMode::Latency) {
        let samples = sample_adaptive_prepared_ns(plan, &mut prepare, &mut evaluate)?;
        if !samples.record.reached_minimum() {
            return Err(format!("{}: sampling budget exhausted", scenario.name()).into());
        }
        let timing = |suffix: &str, batch: u64| {
            MetricDefinition::new(
                format!("{}_{suffix}", scenario.name()),
                format!("{} {suffix}", scenario.name()),
                MetricUnit::Nanoseconds,
                MetricDirection::LowerIsBetter,
                MetricTolerance::default_timing(),
                comparison(request, plan, scenario, MetricMode::Latency)
                    .with_parameter("batch_size", batch.to_string())
                    .with_parameter("repetitions", plan.min_samples.to_string())
                    .with_parameter("max_samples", plan.max_samples.to_string())
                    .with_parameter("sampling_budget_ns", plan.budget.as_nanos().to_string())
                    .with_parameter(
                        "relative_sample_error",
                        plan.relative_sample_error.to_string(),
                    ),
            )
        };
        let definition = timing("latency", 1)?;
        metrics.push(
            MetricValue::from_samples(definition, &samples.samples)?.with_sampling(samples.record),
        );
        if matches!(scenario, Scenario::Set | Scenario::Reject | Scenario::Clear) {
            // Use distinct snapshots so every clear removes a real bound and
            // every successful update checks a newly restricted domain.
            let batch = request.settings.batch_size;
            if !(1..=4096).contains(&batch) {
                return Err("prepared update batch must be in 1..=4096".into());
            }
            let mut samples = sample_adaptive_prepared_ns(
                plan,
                || (0..batch).map(|_| prepare()).collect::<Vec<_>>(),
                |paths| paths.iter_mut().for_each(&mut evaluate),
            )?;
            if !samples.record.reached_minimum() {
                return Err("incomplete update batches".into());
            }
            for ns in &mut samples.samples {
                *ns /= batch as f64;
            }
            let definition = timing("batch_mean", batch)?;
            metrics.push(
                MetricValue::from_samples(definition, &samples.samples)?
                    .with_sampling(samples.record),
            );
        }
    }
    if request.modes.contains(&MetricMode::Allocations) {
        let mut fixture = prepare();
        let ((), counters) = measure_operation(|| evaluate(&mut fixture));
        let comparison = comparison(request, plan, scenario, MetricMode::Allocations)
            .deterministic()
            .with_parameter("measurement", "one prepared operation")
            .with_parameter("warmup", "0");
        for (name, value) in [
            ("allocations", counters.allocation_count),
            ("reallocations", counters.reallocation_count),
            ("deallocations", counters.deallocation_count),
        ] {
            if value != 0 {
                return Err(format!("{}: {name} = {value}", scenario.name()).into());
            }
            let definition = MetricDefinition::new(
                format!("{}_{name}", scenario.name()),
                format!("{} {name}", scenario.name()),
                MetricUnit::Count,
                MetricDirection::LowerIsBetter,
                MetricTolerance::exact(),
                comparison.clone(),
            )?;
            metrics.push(MetricValue::from_value(definition, value as f64)?);
        }
    }
    Ok(())
}

/**
 * Run the requested modes for all prepared phases.
 */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    if request.modes.contains(&MetricMode::Latency)
        && (plan.iterations != 1 || plan.min_samples < 100)
    {
        return Err(
            "individual latency requires one iteration and at least 100 repetitions".into(),
        );
    }
    let fixtures = LinearFixtures::new();
    fixtures.preflight();
    let mut metrics = Vec::new();
    for scenario in Scenario::LINEAR {
        measure_case(
            request,
            &plan,
            scenario,
            || fixtures.prepare(scenario),
            |path| fixtures.evaluate(scenario, path),
            &mut metrics,
        )?;
    }
    for scenario in [Scenario::MixedSet, Scenario::MixedTick] {
        measure_case(
            request,
            &plan,
            scenario,
            || {
                let mut path = mixed_path();
                if matches!(scenario, Scenario::MixedTick) {
                    path.try_set_lower_bound(MIXED_TARGET).unwrap();
                }
                path
            },
            |path| {
                match scenario {
                    Scenario::MixedSet => {
                        black_box(path.try_set_lower_bound(black_box(MIXED_TARGET))).unwrap();
                    }
                    Scenario::MixedTick => {
                        black_box(path.tick(black_box(-REQUEST), PERIOD)).unwrap();
                    }
                    _ => unreachable!(),
                }
                black_box(&*path);
            },
            &mut metrics,
        )?;
    }
    Ok(metrics)
}

struct ReactiveBoundBenchmark;

impl ExternalBenchmark for ReactiveBoundBenchmark {
    /**
     * Advertise the benchmark identity and supported measurement modes.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-core:reactive_bound".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Allocations],
        }
    }

    /**
     * Return measurement failures through the shared runner protocol.
     */
    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        let identity = self.identity();
        match measure(request) {
            Ok(metrics) => {
                let summaries: Vec<_> = metrics
                    .iter()
                    .filter_map(|metric| {
                        metric.summary.p99.map(|p99| {
                            format!(
                                "{}: median={:.1} ns, P99={:.1} ns, max={:.1} ns",
                                metric.definition.id,
                                metric.summary.median,
                                p99,
                                metric.summary.maximum
                            )
                        })
                    })
                    .collect();
                let mut result = ExternalResult::passed(&identity, metrics).expect("valid metrics");
                result.notes.extend(summaries);
                result.with_note(
                    "Individual timings include clock quantization and preemption; they do not certify WCET.",
                )
            }
            Err(error) => ExternalResult::failed(&identity, error.to_string()),
        }
    }
}

/**
 * Enter the standard benchmark protocol.
 */
fn main() {
    run_main(ReactiveBoundBenchmark);
}
