//! Prepared mixed path phases, selection scaling, and cyclic heap checks.

use std::{
    error::Error,
    f64::consts::{FRAC_PI_2, TAU},
    hint::black_box,
    time::Duration,
};

use boundless_benchmark::{
    external::{
        ExternalBenchmark, ExternalBenchmarkIdentity, ExternalRequest, ExternalResult,
        MEASUREMENT_METHODOLOGY_VERSION, run_main,
    },
    measurement::{
        SamplingPlan,
        allocations::{CountingAllocator, measure_operation},
        sample_adaptive_average_ns, sample_adaptive_prepared_ns,
    },
    metric::{
        MetricAggregation, MetricComparability, MetricDefinition, MetricDirection, MetricMode,
        MetricTolerance, MetricUnit, MetricValue,
    },
};
use boundless_core::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, LinearPath, OnlineMotionState,
    Path, PathElement, ReactiveCircularPath, ReactiveGeometricPath, ReactiveLinearPath,
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const PERIOD: Duration = Duration::from_millis(1);
const REQUEST: f64 = 1.;
const LEG: f64 = 0.04037;
const SELECTION_COUNTS: [usize; 4] = [10, 100, 1_000, 10_000];
const STRESS_MIN_TICKS: u64 = 1_000_000;

/**
 * Build a three element fixture with identical effective scalar limits on
 * the lines and arc. Lines follow Z; the arc lies in XY.
 */
struct Configuration {
    space: AxisSpace,
    limits: AxisKinematicLimits,
    scalar: AxisKinematicLimit,
}

impl Configuration {
    /**
     * Derive the circular envelope once and assign it to the line axis.
     * Check both standalone trackers to catch changes to either projection.
     */
    fn new() -> Self {
        let space = AxisSpace::builder()
            .linear("X")
            .linear("Y")
            .linear("Z")
            .build()
            .unwrap();
        let plane_limit = AxisKinematicLimit::new(
            Some(REQUEST),
            Some(100_f64.hypot(1.)),
            None,
            Some(10001_f64.hypot(300.)),
        )
        .unwrap();
        let provisional =
            AxisKinematicLimits::new(space.clone(), [plane_limit, plane_limit, plane_limit])
                .unwrap();
        let arc = Self::arc(&space);
        let scalar = ReactiveCircularPath::new(arc.clone(), &provisional)
            .unwrap()
            .limits();
        let limits =
            AxisKinematicLimits::new(space.clone(), [plane_limit, plane_limit, scalar]).unwrap();
        let line = Self::line(&space, [1., 0., -LEG], [1., 0., 0.]);
        assert_eq!(
            ReactiveLinearPath::new(line, &limits).unwrap().limits(),
            scalar,
            "line and arc must use identical scalar limits"
        );
        assert_eq!(
            ReactiveCircularPath::new(arc, &limits).unwrap().limits(),
            scalar
        );
        Self {
            space,
            limits,
            scalar,
        }
    }

    /**
     * Construct the programmed arc without including preparation in timings.
     */
    fn arc(space: &AxisSpace) -> CircularArc {
        CircularArc::new(space.position([0., 0., 0.]).unwrap(), [0, 1], 1., 0., LEG).unwrap()
    }

    /**
     * Construct a line between two coordinates in the fixture space.
     */
    fn line(space: &AxisSpace, start: [f64; 3], end: [f64; 3]) -> LinearPath {
        LinearPath::new(space.position(start).unwrap(), space.position(end).unwrap()).unwrap()
    }

    /**
     * Prepare the complete path with exact sampled arc endpoints.
     */
    fn path(&self) -> ReactiveGeometricPath {
        let arc = Self::arc(&self.space);
        let mut start = [0.; 3];
        let mut end = [0.; 3];
        arc.sample(0., &mut start).unwrap();
        arc.sample(1., &mut end).unwrap();
        let first = Self::line(&self.space, [start[0], start[1], -LEG], start);
        let last = Self::line(&self.space, end, [end[0], end[1], LEG]);
        ReactiveGeometricPath::new(
            [
                PathElement::Line(first),
                PathElement::Arc(arc),
                PathElement::Line(last),
            ],
            &self.limits,
        )
        .unwrap()
    }

    /**
     * Describe the common effective limits in the report.
     */
    fn scalar_description(&self) -> String {
        format!(
            "{},{},{}",
            self.scalar.max_velocity().unwrap(),
            self.scalar.max_acceleration().unwrap(),
            self.scalar.max_jerk().unwrap()
        )
    }

    /**
     * Prepare a collinear group and place the reference near its end.
     * The selection is interior, so an endpoint shortcut cannot mask a scan.
     */
    fn selection_path(&self, count: usize) -> ReactiveGeometricPath {
        let lines = (0..count).map(|index| {
            PathElement::Line(Self::line(
                &self.space,
                [1., 0., index as f64],
                [1., 0., (index + 1) as f64],
            ))
        });
        let mut path = ReactiveGeometricPath::new(lines, &self.limits).unwrap();
        let state = path
            .tick(REQUEST, Duration::from_secs((count - 1) as u64))
            .unwrap();
        assert!(state.velocity > 0.99 && state.position < path.length().value());
        assert_eq!(path.active_element(), count - 2);
        path
    }
}

/**
 * Each phase measures one tick from a verified state. Arrival ticks and
 * departure ticks are separate to expose the cost of each side of a join.
 */
#[derive(Clone, Copy)]
enum Scenario {
    LineCruise,
    ArcCruise,
    EnterArc,
    EnterLine,
    LineToArc,
    ArcToLine,
    Braking,
    Inversion,
}

impl Scenario {
    const ALL: [Self; 8] = [
        Self::LineCruise,
        Self::ArcCruise,
        Self::EnterArc,
        Self::EnterLine,
        Self::LineToArc,
        Self::ArcToLine,
        Self::Braking,
        Self::Inversion,
    ];

    /**
     * Return a stable report name.
     */
    fn name(self) -> &'static str {
        match self {
            Self::LineCruise => "line_cruise",
            Self::ArcCruise => "arc_cruise",
            Self::EnterArc => "enter_arc",
            Self::EnterLine => "enter_line",
            Self::LineToArc => "line_to_arc_arrival",
            Self::ArcToLine => "arc_to_line_arrival",
            Self::Braking => "anticipatory_braking",
            Self::Inversion => "inversion",
        }
    }

    /**
     * Return the requested velocity on the measured tick.
     */
    fn request(self) -> f64 {
        match self {
            Self::Inversion => -REQUEST,
            _ => REQUEST,
        }
    }

    /**
     * The common envelope and length produce a 61-tick traversal, including
     * the final rest tick. Preflight checks both sides of each measured step.
     */
    fn prime_ticks(self) -> usize {
        match self {
            Self::LineCruise => 30,
            Self::ArcCruise => 61 + 30,
            Self::EnterArc => 61,
            Self::EnterLine => 122,
            Self::LineToArc => 60,
            Self::ArcToLine => 121,
            Self::Braking => 40,
            Self::Inversion => 50,
        }
    }

    /**
     * Replay only the required prefix and verify the phase on an untimed copy
     * through the same preparation path used by the sampler.
     */
    fn prepare(self, config: &Configuration, ticks: usize) -> ReactiveGeometricPath {
        let mut path = config.path();
        for tick in 0..ticks {
            let request = if matches!(self, Self::Inversion) && tick >= 30 {
                -REQUEST
            } else {
                REQUEST
            };
            path.tick(request, PERIOD).unwrap();
        }
        path
    }

    /**
     * Check the selected phase before the sampler starts.
     */
    fn preflight(self, config: &Configuration, ticks: usize) {
        let mut path = self.prepare(config, ticks);
        let before = path.state();
        let from = path.active_element();
        let after = path.tick(self.request(), PERIOD).unwrap();
        let to = path.active_element();
        let rest = |s: OnlineMotionState| s.velocity == 0. && s.acceleration == 0.;
        let cruise = |s: OnlineMotionState| s.velocity > 0.99 && s.acceleration == 0.;
        let valid = match self {
            Self::LineCruise => from == 0 && to == 0 && cruise(before) && cruise(after),
            Self::ArcCruise => from == 1 && to == 1 && cruise(before) && cruise(after),
            Self::EnterArc => from == 0 && to == 1 && rest(before) && after.velocity > 0.,
            Self::EnterLine => from == 1 && to == 2 && rest(before) && after.velocity > 0.,
            Self::LineToArc => {
                from == 0 && to == 0 && before.velocity > 0. && after.position == LEG && rest(after)
            }
            Self::ArcToLine => {
                from == 1
                    && to == 1
                    && before.velocity > 0.
                    && after.position == LEG + LEG
                    && rest(after)
            }
            Self::Braking => cruise(before) && after.acceleration < 0.,
            Self::Inversion => before.velocity >= 0. && after.velocity < 0.,
        };
        assert!(valid, "{}: {before:?} -> {after:?}", self.name());
    }
}

/**
 * A reference geometry and its cumulative scalar interval for stress checks.
 * These copies are prepared outside the allocation measurement.
 */
struct ReferenceElement {
    geometry: PathElement,
    start: f64,
    end: f64,
}

impl ReferenceElement {
    /**
     * Sample the programmed geometry at a normalized distance.
     */
    fn sample(&self, progress: f64, output: &mut [f64; 2]) {
        match &self.geometry {
            PathElement::Line(line) => line.sample(progress, output).unwrap(),
            PathElement::Arc(arc) => arc.sample(progress, output).unwrap(),
        }
    }
}

/**
 * Exercise compatible lines, a tangent curvature change, both circular
 * orientations, full turns of different radii, and a corner.
 */
struct StressFixture {
    path: ReactiveGeometricPath,
    reference: Vec<ReferenceElement>,
    previous_axes: [OnlineMotionState; 2],
    previous_state: OnlineMotionState,
    previous_index: usize,
    forward_joins: u64,
    backward_joins: u64,
    forward_elements: u64,
    backward_elements: u64,
    reached_start: bool,
    reached_end: bool,
}

impl StressFixture {
    /**
     * Prepare the mixed path and independent geometry checks outside the loop.
     */
    fn new() -> Self {
        let space = AxisSpace::builder()
            .linear("X")
            .linear("Y")
            .build()
            .unwrap();
        let limit = AxisKinematicLimit::new(Some(4.), Some(16.), None, Some(80.)).unwrap();
        let limits = AxisKinematicLimits::new(space.clone(), [limit; 2]).unwrap();
        let line = |start: [f64; 2], end: [f64; 2]| {
            LinearPath::new(space.position(start).unwrap(), space.position(end).unwrap()).unwrap()
        };
        let arc = |center: [f64; 2], radius, start, sweep| {
            CircularArc::new(
                space.position(center).unwrap(),
                [0, 1],
                radius,
                start,
                sweep,
            )
            .unwrap()
        };
        let first = arc([0., 0.02], 0.02, -FRAC_PI_2, FRAC_PI_2);
        let clockwise = arc([0., 0.02], 0.02, 0., -TAU);
        let counterclockwise = arc([-0.02, 0.02], 0.04, 0., TAU);
        let mut end = [0.; 2];
        counterclockwise.sample(1., &mut end).unwrap();
        let corner = [end[0], end[1] + 0.04];
        let geometries = [
            PathElement::Line(line([-0.08, 0.], [-0.04, 0.])),
            PathElement::Line(line([-0.04, 0.], [0., 0.])),
            PathElement::Arc(first),
            PathElement::Arc(clockwise),
            PathElement::Arc(counterclockwise),
            PathElement::Line(line(end, corner)),
            PathElement::Line(line(corner, [corner[0] - 0.05, corner[1]])),
        ];
        let mut distance = 0.;
        let reference: Vec<_> = geometries
            .into_iter()
            .map(|geometry| {
                let length = match &geometry {
                    PathElement::Line(line) => line.euclidean_length().unwrap().value(),
                    PathElement::Arc(arc) => arc.length().value(),
                };
                let start = distance;
                distance += length;
                ReferenceElement {
                    geometry,
                    start,
                    end: distance,
                }
            })
            .collect();
        let path = ReactiveGeometricPath::new(
            reference.iter().map(|entry| entry.geometry.clone()),
            &limits,
        )
        .unwrap();
        let previous_axes = [path.axes()[0], path.axes()[1]];
        let previous_state = path.state();
        Self {
            path,
            reference,
            previous_axes,
            previous_state,
            previous_index: 0,
            forward_joins: 0,
            backward_joins: 0,
            forward_elements: 0,
            backward_elements: 0,
            reached_start: false,
            reached_end: false,
        }
    }

    /**
     * Check geometry, axis bounds and junctions while exercising both travel
     * directions. All buffers and geometry were allocated during preparation.
     */
    fn step(&mut self, tick: u64) {
        let phase = tick % 20_000;
        let request = match phase {
            0..=7_999 => 4.,
            8_000..=15_999 => -4.,
            _ => match (phase - 16_000) % 160 {
                0..=63 => 3.,
                64..=79 => 0.,
                80..=143 => -2.,
                _ => 0.5,
            },
        };
        let state = black_box(self.path.tick(black_box(request), PERIOD).unwrap());
        let index = self.path.active_element();
        let element = &self.reference[index];
        assert!(
            state.position.is_finite()
                && state.velocity.is_finite()
                && state.acceleration.is_finite()
        );
        assert!((0. ..=self.path.length().value()).contains(&state.position));
        let progress = (state.position - element.start) / (element.end - element.start);
        assert!((-1e-12..=1. + 1e-12).contains(&progress));
        let mut expected = [0.; 2];
        element.sample(progress.clamp(0., 1.), &mut expected);
        for (axis, (&position, previous)) in self
            .path
            .axes()
            .iter()
            .zip(expected.iter().zip(self.previous_axes))
        {
            assert!(
                axis.position.is_finite()
                    && axis.velocity.is_finite()
                    && axis.acceleration.is_finite()
            );
            assert!(
                (axis.position - position).abs() <= 1e-10,
                "geometry at element {index}"
            );
            assert!(axis.velocity.abs() <= 4. + 1e-9);
            assert!(axis.acceleration.abs() <= 16. + 1e-8);
            let seconds = PERIOD.as_secs_f64();
            assert!((axis.velocity - previous.velocity).abs() / seconds <= 16. + 1e-6);
            assert!((axis.acceleration - previous.acceleration).abs() / seconds <= 80. + 1e-5);
        }
        if index != self.previous_index {
            assert_eq!(index.abs_diff(self.previous_index), 1);
            let join = index.min(self.previous_index);
            if join != 0 {
                assert_eq!(
                    (
                        self.previous_state.velocity,
                        self.previous_state.acceleration
                    ),
                    (0., 0.)
                );
            }
            if index > self.previous_index {
                self.forward_joins |= 1 << join;
            } else {
                self.backward_joins |= 1 << join;
            }
        }
        if state.velocity > 0. {
            self.forward_elements |= 1 << index;
        } else if state.velocity < 0. {
            self.backward_elements |= 1 << index;
        }
        if state.velocity == 0. && state.acceleration == 0. {
            self.reached_start |= state.position == 0.;
            self.reached_end |= state.position == self.path.length().value();
        }
        self.previous_axes.copy_from_slice(self.path.axes());
        self.previous_state = state;
        self.previous_index = index;
    }

    /**
     * Require both directions of every junction and both overall endpoints.
     */
    fn check_coverage(&self) {
        let elements = (1_u64 << self.reference.len()) - 1;
        let joins = (1_u64 << (self.reference.len() - 1)) - 1;
        assert_eq!(self.forward_elements, elements, "forward element coverage");
        assert_eq!(
            self.backward_elements, elements,
            "backward element coverage"
        );
        assert_eq!(self.forward_joins, joins, "forward join coverage");
        assert_eq!(self.backward_joins, joins, "backward join coverage");
        assert!(self.reached_start && self.reached_end, "endpoint coverage");
    }
}

/**
 * Run one deterministic mixed workload with all preparation outside the
 * allocator guard. Keep allocation, reallocation and deallocation distinct.
 */
fn heap_metrics(
    request: &ExternalRequest,
    metrics: &mut Vec<MetricValue>,
) -> Result<(), Box<dyn Error>> {
    let ticks = request.settings.batch_size;
    if ticks < STRESS_MIN_TICKS {
        return Err("mixed heap check requires at least one million batch ticks".into());
    }
    let mut fixture = StressFixture::new();
    let ((), counters) = measure_operation(|| {
        for tick in 0..ticks {
            fixture.step(tick);
        }
    });
    fixture.check_coverage();
    let comparison = MetricComparability::new(
        &request.benchmark_id,
        request.benchmark_version,
        request.implementation_version,
        MEASUREMENT_METHODOLOGY_VERSION,
        MetricMode::Allocations,
        MetricAggregation::Single,
    )
    .deterministic()
    .with_parameter("iterations", ticks.to_string())
    .with_parameter("period_ns", PERIOD.as_nanos().to_string())
    .with_parameter("axis_limits_v_a_j", "4,16,80;4,16,80")
    .with_parameter(
        "geometry",
        "collinear_lines;tangent_quarter;cw_circle_r0.02;ccw_circle_r0.04;lines_corner",
    )
    .with_parameter(
        "request_pattern",
        "20000:8000@4,8000@-4,4000@repeat(64@3,16@0,64@-2,16@0.5)",
    );
    for (name, value) in [
        ("allocations", counters.allocation_count),
        ("reallocations", counters.reallocation_count),
        ("deallocations", counters.deallocation_count),
    ] {
        if value != 0 {
            return Err(format!("mixed tick {name}: {value}").into());
        }
        let definition = MetricDefinition::new(
            format!("mixed_tick_{name}"),
            format!("Mixed tick {name}"),
            MetricUnit::Count,
            MetricDirection::LowerIsBetter,
            MetricTolerance::exact(),
            comparison.clone(),
        )?;
        metrics.push(MetricValue::from_value(definition, value as f64)?);
    }
    Ok(())
}

/**
 * Bind the runner's sampling settings and fixture parameters to each metric.
 */
fn timing_comparison(
    request: &ExternalRequest,
    plan: &SamplingPlan,
    config: &Configuration,
) -> MetricComparability {
    MetricComparability::new(
        &request.benchmark_id,
        request.benchmark_version,
        request.implementation_version,
        MEASUREMENT_METHODOLOGY_VERSION,
        MetricMode::Latency,
        MetricAggregation::Median,
    )
    .with_parameter("scalar_v_a_j", config.scalar_description())
    .with_parameter("arc_radius_mm", "1")
    .with_parameter("arc_sweep_rad", LEG.to_string())
    .with_parameter("line_length_mm", LEG.to_string())
    .with_parameter("request", REQUEST.to_string())
    .with_parameter("period_ns", PERIOD.as_nanos().to_string())
    .with_parameter("warmup", plan.warmup_operations.to_string())
    .with_parameter("iterations", plan.iterations.to_string())
    .with_parameter("repetitions", plan.min_samples.to_string())
    .with_parameter("max_samples", plan.max_samples.to_string())
    .with_parameter("sampling_budget_ns", plan.budget.as_nanos().to_string())
    .with_parameter(
        "relative_sample_error",
        plan.relative_sample_error.to_string(),
    )
}

/**
 * Measure one verified tick per prepared fixture. The sample summary contains
 * the median, P99 and maximum observed latency. Setup is outside the timer.
 */
fn phase_metrics(
    request: &ExternalRequest,
    plan: &SamplingPlan,
    config: &Configuration,
    metrics: &mut Vec<MetricValue>,
) -> Result<(), Box<dyn Error>> {
    for scenario in Scenario::ALL {
        let ticks = scenario.prime_ticks();
        scenario.preflight(config, ticks);
        let samples = sample_adaptive_prepared_ns(
            plan,
            || scenario.prepare(config, ticks),
            |path| {
                black_box(path.tick(black_box(scenario.request()), PERIOD).unwrap());
                black_box(path.axes());
                black_box(path.active_element());
            },
        )?;
        if !samples.record.reached_minimum() {
            return Err(format!("{}: sampling budget exhausted", scenario.name()).into());
        }
        let comparison = timing_comparison(request, plan, config)
            .with_parameter("scenario", scenario.name())
            .with_parameter("prime_ticks", ticks.to_string())
            .with_parameter("measured_request", scenario.request().to_string());
        let definition = MetricDefinition::new(
            format!("{}_latency", scenario.name()),
            format!("{} tick latency", scenario.name()),
            MetricUnit::Nanoseconds,
            MetricDirection::LowerIsBetter,
            MetricTolerance::default_timing(),
            comparison,
        )?;
        metrics.push(
            MetricValue::from_samples(definition, &samples.samples)?.with_sampling(samples.record),
        );
    }
    Ok(())
}

/**
 * Time only active_element on a fixed prepared reference near the end
 * of each collinear group. Construction and priming occur once per size.
 */
fn selection_metrics(
    request: &ExternalRequest,
    plan: &SamplingPlan,
    config: &Configuration,
    metrics: &mut Vec<MetricValue>,
) -> Result<(), Box<dyn Error>> {
    for count in SELECTION_COUNTS {
        let path = config.selection_path(count);
        let expected = path.active_element();
        // A single call can fall below clock resolution. Report the individual
        // samples and a second distribution of per-call means over 256 lookups.
        for (suffix, scale) in [("latency", 1), ("batch_mean", 256)] {
            let selection = plan.scaled(scale, 1);
            let samples = sample_adaptive_average_ns(&selection, || {
                black_box(black_box(&path).active_element());
            })?;
            assert_eq!(path.active_element(), expected);
            if !samples.record.reached_minimum() {
                return Err(format!("selection {count}: sampling budget exhausted").into());
            }
            let comparison = timing_comparison(request, &selection, config)
                .with_parameter("operation", "active_element")
                .with_parameter("elements", count.to_string())
                .with_parameter("selected_index", expected.to_string())
                .with_parameter("prime_seconds", (count - 1).to_string())
                .with_parameter("segment_length_mm", "1");
            let definition = MetricDefinition::new(
                format!("selection_{count}_{suffix}"),
                format!("Active element selection in {count} lines ({suffix})"),
                MetricUnit::Nanoseconds,
                MetricDirection::LowerIsBetter,
                MetricTolerance::default_timing(),
                comparison,
            )?;
            metrics.push(
                MetricValue::from_samples(definition, &samples.samples)?
                    .with_sampling(samples.record),
            );
        }
    }
    Ok(())
}

/**
 * Execute only the modes and settings supplied by the shared runner.
 */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    if request.modes.contains(&MetricMode::Latency) {
        if plan.iterations != 1 {
            return Err("single tick latency requires --iterations 1".into());
        }
        if plan.min_samples < 100 {
            return Err("latency requires at least 100 repetitions to report P99".into());
        }
    }
    let mut metrics = Vec::new();
    if request.modes.contains(&MetricMode::Latency) {
        let config = Configuration::new();
        phase_metrics(request, &plan, &config, &mut metrics)?;
        selection_metrics(request, &plan, &config, &mut metrics)?;
    }
    if request.modes.contains(&MetricMode::Allocations) {
        heap_metrics(request, &mut metrics)?;
    }
    Ok(metrics)
}

struct ReactiveGeometricPathBenchmark;

impl ExternalBenchmark for ReactiveGeometricPathBenchmark {
    /**
     * Advertise the workload and its supported measurement modes.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-core:reactive_geometric_path".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Allocations],
        }
    }

    /**
     * Convert measurement errors into a structured runner result.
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
 * Run phase and selection checks without collecting benchmark results.
 */
fn preflight() {
    let config = Configuration::new();
    for scenario in Scenario::ALL {
        let ticks = scenario.prime_ticks();
        scenario.preflight(&config, ticks);
    }
    for count in SELECTION_COUNTS {
        black_box(config.selection_path(count).active_element());
    }
    let mut fixture = StressFixture::new();
    for tick in 0..40_000 {
        fixture.step(tick);
    }
    fixture.check_coverage();
}

/**
 * Enter the shared benchmark protocol or run the untimed local preflight.
 */
fn main() {
    if std::env::args().any(|arg| arg == "--preflight") {
        preflight();
        println!("Reactive geometric path preflight passed.");
    } else {
        run_main(ReactiveGeometricPathBenchmark);
    }
}
