//! Circular and linear references with identical scalar motion.

use std::{error::Error, hint::black_box, time::Duration};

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
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, CircularArc, LinearPath, Path,
    ReactiveCircularPath, ReactiveLinearPath,
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const PERIOD: Duration = Duration::from_millis(1);
const REQUEST: f64 = 1.0;
const SWEEP: f64 = 0.04037;
const AXIS_VELOCITY: f64 = 1.0;

struct Fixture {
    arc: CircularArc,
    circle: ReactiveCircularPath,
    line_path: LinearPath,
    line: ReactiveLinearPath,
    circle_sample: Vec<f64>,
    line_sample: Vec<f64>,
}

impl Fixture {
    /**
     * Prepare matched scalar trackers outside the measured interval.
     */
    fn new(radius: f64, sweep: f64, phase: Phase) -> Self {
        let space = AxisSpace::builder()
            .linear("X")
            .linear("Y")
            .build()
            .unwrap();
        let center = space.position([0.0, 0.0]).unwrap();
        let arc = CircularArc::new(center, [0, 1], radius, 0.0, sweep).unwrap();
        let axis_acceleration = 100.0_f64.hypot(1.0);
        let axis_jerk = 10001.0_f64.hypot(300.0);
        let input = AxisKinematicLimit::new(
            Some(AXIS_VELOCITY),
            Some(axis_acceleration),
            None,
            Some(axis_jerk),
        )
        .unwrap();
        let input_limits = AxisKinematicLimits::new(space.clone(), [input; 2]).unwrap();
        let mut circle = ReactiveCircularPath::new(arc.clone(), &input_limits).unwrap();

        // The reference line receives the exact effective scalar caps selected
        // by the arc tracker, so differences isolate curve geometry in ticks.
        let scalar = circle.limits();
        let line_limits =
            AxisKinematicLimits::new(space.clone(), [scalar, AxisKinematicLimit::default()])
                .unwrap();
        let length = circle.length().value();
        let line_path = LinearPath::new(
            space.position([0.0, 0.0]).unwrap(),
            space.position([length, 0.0]).unwrap(),
        )
        .unwrap();
        let mut line = ReactiveLinearPath::new(line_path.clone(), &line_limits).unwrap();
        assert_eq!(line.limits(), scalar, "line and arc scalar caps must match");

        for request in phase.prime_requests() {
            circle.tick(request, PERIOD).unwrap();
            line.tick(request, PERIOD).unwrap();
        }
        phase.check_before(circle.state(), circle.length().value());
        phase.check_before(line.state(), line.length().value());
        Self {
            arc,
            circle,
            line_path,
            line,
            circle_sample: vec![0.0; space.dimension()],
            line_sample: vec![0.0; space.dimension()],
        }
    }

    /**
     * Sample either geometry in a preallocated output buffer.
     */
    fn geometry(&mut self, kind: &str, progress: f64) {
        match kind {
            "circular" => {
                self.arc
                    .sample(black_box(progress), &mut self.circle_sample)
                    .unwrap();
                black_box(&self.circle_sample);
            }
            _ => {
                self.line_path
                    .sample(black_box(progress), &mut self.line_sample)
                    .unwrap();
                black_box(&self.line_sample);
            }
        }
    }
}

#[derive(Clone, Copy)]
enum Phase {
    Acceleration,
    Cruise,
    Braking,
    Reversal,
    Stop,
    EndpointStop,
}

impl Phase {
    const ALL: [Self; 6] = [
        Self::Acceleration,
        Self::Cruise,
        Self::Braking,
        Self::Reversal,
        Self::Stop,
        Self::EndpointStop,
    ];

    /**
     * Identify the phase in runner reports.
     */
    fn name(self) -> &'static str {
        match self {
            Self::Acceleration => "acceleration",
            Self::Cruise => "cruise",
            Self::Braking => "anticipatory_braking",
            Self::Reversal => "inversion",
            Self::Stop => "controlled_stop",
            Self::EndpointStop => "endpoint_stop",
        }
    }

    /**
     * Reproduce the exact signed history before the sampled tick.
     */
    fn prime_requests(self) -> impl Iterator<Item = f64> {
        let (forward, reverse) = match self {
            Self::Acceleration => (0, 0),
            Self::Cruise | Self::Stop => (30, 0),
            Self::Braking => (40, 0),
            Self::Reversal => (30, 20),
            Self::EndpointStop => (60, 0),
        };
        std::iter::repeat_n(REQUEST, forward).chain(std::iter::repeat_n(-REQUEST, reverse))
    }

    /**
     * Return the signed target on the measured tick.
     */
    fn request(self) -> f64 {
        match self {
            Self::Acceleration | Self::Cruise | Self::Braking => REQUEST,
            Self::Reversal => -REQUEST,
            Self::Stop => 0.0,
            Self::EndpointStop => REQUEST,
        }
    }

    /**
     * Count preparations from one for reproducible phase selection.
     */
    fn measured_tick(self) -> usize {
        self.prime_requests().count() + 1
    }

    /**
     * Check the initial conditions for the timed operation.
     */
    fn check_before(self, state: boundless_core::OnlineMotionState, length: f64) {
        assert!(state.position.is_finite() && state.velocity.is_finite());
        match self {
            Self::Acceleration => assert!(state.velocity == 0.0),
            Self::Cruise => assert!(state.velocity > 0.9 && state.position < length),
            Self::Braking => {
                assert!(state.velocity > 0.0 && state.position < length);
                assert_eq!(state.acceleration, 0.0, "tick 40 remains in cruise");
            }
            Self::Reversal => {
                assert!(state.velocity >= 0.0, "reversal started too early");
            }
            Self::Stop => assert!(state.velocity > 0.0),
            Self::EndpointStop => {
                assert!(state.velocity > 0.0 && state.position < length);
            }
        }
    }

    /**
     * Confirm that the expected transition actually occurred.
     */
    fn check_after(self, state: boundless_core::OnlineMotionState, length: f64) {
        assert!(state.position.is_finite() && state.velocity.is_finite());
        match self {
            Self::Acceleration => assert!(state.velocity > 0.0),
            Self::Cruise => assert!(state.velocity > 0.9 && state.position < length),
            Self::Braking => assert!(state.acceleration < 0.0, "tick 41 starts braking"),
            Self::Reversal => assert!(state.velocity < 0.0, "tick 51 crosses into retraction"),
            Self::Stop => assert!(state.velocity > 0.0 && state.acceleration < 0.),
            Self::EndpointStop => {
                assert_eq!(state.position, length);
                assert_eq!((state.velocity, state.acceleration), (0.0, 0.0));
            }
        }
    }
}

struct ReactiveCircularPathBenchmark;

impl ExternalBenchmark for ReactiveCircularPathBenchmark {
    /**
     * Advertise the benchmark protocol and supported modes.
     */
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-core:reactive_circular_path".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Allocations],
        }
    }

    /**
     * Return metrics or the runner diagnostic.
     */
    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        let identity = self.identity();
        match measure(request) {
            Ok(metrics) => ExternalResult::passed(&identity, metrics).expect("valid metric"),
            Err(error) => ExternalResult::failed(&identity, error.to_string()),
        }
    }
}

/**
 * Measure matched ticks, normalized sampling and a fixed allocator batch.
 */
fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    if request.modes.contains(&MetricMode::Latency) && plan.iterations != 1 {
        return Err("single tick latency and geometry sampling require --iterations 1".into());
    }
    let mut metrics = Vec::new();
    for phase in Phase::ALL {
        let mut preflight = Fixture::new(1.0, SWEEP, phase);
        let pre_circle = preflight.circle.state();
        let pre_line = preflight.line.state();
        preflight
            .circle
            .tick(phase.request(), PERIOD)
            .expect("circular phase preflight tick");
        preflight
            .line
            .tick(phase.request(), PERIOD)
            .expect("linear phase preflight tick");
        phase.check_after(preflight.circle.state(), preflight.circle.length().value());
        phase.check_after(preflight.line.state(), preflight.line.length().value());
        assert_eq!(pre_circle, pre_line);
        assert_eq!(preflight.circle.state(), preflight.line.state());
        let caps = preflight.circle.limits();
        let scalar = format!(
            "{},{},{}",
            caps.max_velocity().unwrap(),
            caps.max_acceleration().unwrap(),
            caps.max_jerk().unwrap()
        );
        for kind in ["circular", "linear"] {
            if request.modes.contains(&MetricMode::Latency) {
                let samples = sample_adaptive_prepared_ns(
                    &plan,
                    || Fixture::new(1.0, SWEEP, phase),
                    |fixture| match kind {
                        "circular" => {
                            black_box(fixture.circle.tick(phase.request(), PERIOD).unwrap());
                            black_box(fixture.circle.axes());
                        }
                        _ => {
                            black_box(fixture.line.tick(phase.request(), PERIOD).unwrap());
                            black_box(fixture.line.axes());
                        }
                    },
                )?;
                if !samples.record.reached_minimum() {
                    return Err(
                        format!("{} {kind}: sampling budget exhausted", phase.name()).into(),
                    );
                }
                let comparison =
                    comparability(request, MetricMode::Latency, MetricAggregation::Median)
                        .with_parameter("phase", phase.name())
                        .with_parameter("geometry", kind)
                        .with_parameter("radius_mm", "1")
                        .with_parameter("sweep_rad", SWEEP.to_string())
                        .with_parameter("effective_scalar_v_a_j", scalar.clone())
                        .with_parameter(
                            "prime_ticks",
                            match phase {
                                Phase::Acceleration => "0",
                                Phase::Cruise | Phase::Stop => "30",
                                Phase::Braking => "40",
                                Phase::Reversal => "30_forward_20_reverse",
                                Phase::EndpointStop => "60",
                            },
                        )
                        .with_parameter("measured_tick", phase.measured_tick().to_string())
                        .with_parameter("request", phase.request().to_string())
                        .with_parameter("period_ns", PERIOD.as_nanos().to_string())
                        .with_parameter("iterations", plan.iterations.to_string())
                        .with_parameter("repetitions", plan.min_samples.to_string())
                        .with_parameter("max_samples", plan.max_samples.to_string());
                let definition = MetricDefinition::new(
                    format!("{}_{}_latency", phase.name(), kind),
                    format!("{} {kind} tick latency", phase.name()),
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
    }

    if request.modes.contains(&MetricMode::Latency) {
        for kind in ["circular", "linear"] {
            let samples = sample_adaptive_prepared_ns(
                &plan,
                || Fixture::new(1.0, SWEEP, Phase::Cruise),
                |fixture| fixture.geometry(kind, 0.5),
            )?;
            if !samples.record.reached_minimum() {
                return Err("geometry sampling budget exhausted".into());
            }
            let comparison = comparability(request, MetricMode::Latency, MetricAggregation::Median)
                .with_parameter("operation", "path_sample")
                .with_parameter("geometry", kind)
                .with_parameter("progress", "0.5")
                .with_parameter("radius_mm", "1")
                .with_parameter("sweep_rad", SWEEP.to_string())
                .with_parameter("iterations", plan.iterations.to_string())
                .with_parameter("repetitions", plan.min_samples.to_string());
            let definition = MetricDefinition::new(
                format!("{kind}_geometry_sample_latency"),
                format!("{kind} normalized geometry sample latency"),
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

    if request.modes.contains(&MetricMode::Allocations) {
        let mut paths = [
            Fixture::new(0.5, 0.04037, Phase::Acceleration).circle,
            Fixture::new(1.0, 0.04037, Phase::Acceleration).circle,
            Fixture::new(2.0, -0.04037, Phase::Acceleration).circle,
            Fixture::new(1.5, 0.08074, Phase::Acceleration).circle,
        ];
        let batch_size = request.settings.batch_size;
        let ((), counters) = measure_operation(|| {
            for index in 0..batch_size {
                // Each tracker gets complete trips in both directions plus
                // short alternating requests and zero targets in every block.
                let local = index / paths.len() as u64;
                let path = &mut paths[index as usize % paths.len()];
                let request = match local % 512 {
                    0..=159 => 1.,
                    160..=319 => -1.,
                    320..=359 => 0.,
                    360..=439 => 0.7,
                    440..=479 => 0.,
                    _ if local.is_multiple_of(2) => -0.8,
                    _ => 0.35,
                };
                let state = black_box(path.tick(request, PERIOD).unwrap());
                black_box(path.axes());
                assert!(state.position.is_finite() && state.velocity.is_finite());
            }
        });
        let calls =
            counters.allocation_count + counters.reallocation_count + counters.deallocation_count;
        if calls != 0 {
            return Err(format!("circular batch recorded {calls} heap calls").into());
        }
        let definition = MetricDefinition::new(
            "circular_heap_calls",
            "Varied circular tick heap calls",
            MetricUnit::Count,
            MetricDirection::LowerIsBetter,
            MetricTolerance::exact(),
            comparability(request, MetricMode::Allocations, MetricAggregation::Single)
                .deterministic()
                .with_parameter("iterations", batch_size.to_string())
                .with_parameter("arcs", "0.5:0.04037;1:0.04037;2:-0.04037;1.5:0.08074")
                .with_parameter("pattern_per_arc_ticks", "512")
                .with_parameter("period_ns", PERIOD.as_nanos().to_string()),
        )?;
        metrics.push(MetricValue::from_value(definition, calls as f64)?);
    }
    Ok(metrics)
}

/**
 * Bind workload scales and runner settings to the reported metric.
 */
fn comparability(
    request: &ExternalRequest,
    mode: MetricMode,
    aggregation: MetricAggregation,
) -> MetricComparability {
    let plan = SamplingPlan::from_settings(&request.settings);
    MetricComparability::new(
        &request.benchmark_id,
        request.benchmark_version,
        request.implementation_version,
        MEASUREMENT_METHODOLOGY_VERSION,
        mode,
        aggregation,
    )
    .with_parameter("input_v_a_j", "1,hypot(100,1),hypot(10001,300)")
    .with_parameter("warmup", plan.warmup_operations.to_string())
    .with_parameter("max_samples", plan.max_samples.to_string())
    .with_parameter("sampling_budget_ns", plan.budget.as_nanos().to_string())
    .with_parameter(
        "relative_sample_error",
        plan.relative_sample_error.to_string(),
    )
}

/**
 * Execute through the shared external benchmark protocol.
 */
fn main() {
    if std::env::args().any(|arg| arg == "--request") {
        run_main(ReactiveCircularPathBenchmark);
    } else {
        println!("Run reactive_circular_path through boundless-benchmark.");
    }
}
