//! Prepared ordinary and corner-entry ticks of the multi-segment reactive path.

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
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath, ReactivePolyline,
};

#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;

const PERIOD: Duration = Duration::from_millis(1);
const REQUEST: f64 = 1.0;
const CORNER: f64 = 0.02025;

struct Fixture {
    path: ReactivePolyline,
}

impl Fixture {
    /// Prime one ordinary tick or the first tick after corner rest.
    fn prepare(corner: bool) -> Self {
        let space = AxisSpace::builder()
            .linear("X")
            .linear("Y")
            .build()
            .unwrap();
        let limits = AxisKinematicLimits::new(
            space.clone(),
            [
                AxisKinematicLimit::new(Some(0.6), Some(60.), None, Some(6000.)).unwrap(),
                AxisKinematicLimit::new(Some(0.8), Some(80.), None, Some(8000.)).unwrap(),
            ],
        )
        .unwrap();
        let segments = [
            LinearPath::new(
                space.position([0., 0.]).unwrap(),
                space.position([CORNER, 0.]).unwrap(),
            )
            .unwrap(),
            LinearPath::new(
                space.position([CORNER, 0.]).unwrap(),
                space.position([CORNER, 0.02025]).unwrap(),
            )
            .unwrap(),
        ];
        let mut path = ReactivePolyline::new(segments, &limits).unwrap();
        if corner {
            let mut reached = false;
            for _ in 0..10_000 {
                let state = path.tick(REQUEST, PERIOD).unwrap();
                if state.position == CORNER && state.velocity == 0. && state.acceleration == 0. {
                    reached = true;
                    break;
                }
            }
            assert!(reached, "corner must be stationary before timing");
        } else {
            for _ in 0..30 {
                path.tick(REQUEST, PERIOD).unwrap();
            }
        }
        Self { path }
    }

    /// Evaluate and expose the scalar and axis references.
    fn advance(&mut self) {
        black_box(self.path.tick(REQUEST, PERIOD).unwrap());
        black_box(self.path.axes());
    }

    /// Verify the selected scenario outside the measurement.
    fn preflight(corner: bool) {
        let mut fixture = Self::prepare(corner);
        if corner {
            let state = fixture.path.state();
            assert_eq!(state.position, CORNER);
            assert_eq!((state.velocity, state.acceleration), (0., 0.));
            assert_eq!(fixture.path.active_segment(), 0);
        }
        let before = fixture.path.state();
        fixture.advance();
        let state = fixture.path.state();
        assert!(state.velocity > 0. && state.position > before.position);
        if corner {
            assert!(state.position > CORNER);
            assert_eq!(fixture.path.active_segment(), 1);
            assert_eq!(fixture.path.axes()[0].position, CORNER);
            assert_eq!(fixture.path.axes()[0].velocity, 0.);
            assert!(fixture.path.axes()[1].position > 0.);
        } else {
            assert_eq!(fixture.path.active_segment(), 0);
            assert!(state.position < CORNER);
            assert!(state.velocity > 0.59);
        }
    }
}

struct ReactivePolylineBenchmark;

impl ExternalBenchmark for ReactivePolylineBenchmark {
    fn identity(&self) -> ExternalBenchmarkIdentity {
        ExternalBenchmarkIdentity {
            benchmark_id: "boundless-core:reactive_polyline".into(),
            benchmark_version: 1,
            implementation_version: 1,
            supported_modes: vec![MetricMode::Latency, MetricMode::Allocations],
        }
    }

    fn run(&self, request: &ExternalRequest) -> ExternalResult {
        let identity = self.identity();
        match measure(request) {
            Ok(metrics) => ExternalResult::passed(&identity, metrics).expect("valid metric"),
            Err(error) => ExternalResult::failed(&identity, error.to_string()),
        }
    }
}

fn measure(request: &ExternalRequest) -> Result<Vec<MetricValue>, Box<dyn Error>> {
    let plan = SamplingPlan::from_settings(&request.settings);
    if request.modes.contains(&MetricMode::Latency) && plan.iterations != 1 {
        return Err("single tick latency requires --iterations 1".into());
    }
    let mut metrics = Vec::new();
    for (name, corner) in [("cruise_tick", false), ("corner_entry_tick", true)] {
        Fixture::preflight(corner);
        for &mode in &request.modes {
            let allocation = mode == MetricMode::Allocations;
            let aggregation = if allocation {
                MetricAggregation::Single
            } else {
                MetricAggregation::Median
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
            .with_parameter("segments", "2")
            .with_parameter("leg_length", CORNER.to_string())
            .with_parameter("request", REQUEST.to_string())
            .with_parameter("axis_limits_v_a_j", "0.6,60,6000;0.8,80,8000")
            .with_parameter("prime", if corner { "corner_rest" } else { "30_ticks" })
            .with_parameter("path_units", "millimeters")
            .with_parameter("period_ns", PERIOD.as_nanos().to_string())
            .with_parameter("warmup", plan.warmup_operations.to_string());
            if allocation {
                for _ in 0..plan.warmup_operations {
                    Fixture::prepare(corner).advance();
                }
                let mut counts = [0_u64; 3];
                for _ in 0..request.settings.batch_size {
                    let mut fixture = Fixture::prepare(corner);
                    let ((), counters) = measure_operation(|| fixture.advance());
                    counts[0] += counters.allocation_count;
                    counts[1] += counters.reallocation_count;
                    counts[2] += counters.deallocation_count;
                }
                for (counter, value) in ["allocations", "reallocations", "deallocations"]
                    .into_iter()
                    .zip(counts)
                {
                    if value != 0 {
                        return Err(format!("{name}: unexpected {counter}: {value}").into());
                    }
                    let definition = MetricDefinition::new(
                        format!("{name}_{counter}"),
                        format!("{name} batch {counter}"),
                        MetricUnit::Count,
                        MetricDirection::LowerIsBetter,
                        MetricTolerance::exact(),
                        comparison
                            .clone()
                            .deterministic()
                            .with_parameter("iterations", request.settings.batch_size.to_string()),
                    )?;
                    metrics.push(MetricValue::from_value(definition, value as f64)?);
                }
            } else {
                let samples = sample_adaptive_prepared_ns(
                    &plan,
                    || Fixture::prepare(corner),
                    |fixture| fixture.advance(),
                )?;
                if !samples.record.reached_minimum() {
                    return Err(format!("{name}: sampling budget exhausted").into());
                }
                let definition = MetricDefinition::new(
                    format!("{name}_latency"),
                    format!("{name} latency"),
                    MetricUnit::Nanoseconds,
                    MetricDirection::LowerIsBetter,
                    MetricTolerance::default_timing(),
                    comparison
                        .with_parameter("repetitions", plan.min_samples.to_string())
                        .with_parameter("max_samples", plan.max_samples.to_string())
                        .with_parameter("sampling_budget_ns", plan.budget.as_nanos().to_string())
                        .with_parameter(
                            "relative_sample_error",
                            plan.relative_sample_error.to_string(),
                        )
                        .with_parameter("iterations", plan.iterations.to_string()),
                )?;
                metrics.push(
                    MetricValue::from_samples(definition, &samples.samples)?
                        .with_sampling(samples.record),
                );
            }
        }
    }
    if request.modes.contains(&MetricMode::Allocations) {
        let mut fixture = Fixture::prepare(false);
        let mut velocity = REQUEST;
        let ((), counters) = measure_operation(|| {
            for _ in 0..request.settings.batch_size {
                let state = black_box(fixture.path.tick(velocity, PERIOD).unwrap());
                black_box(fixture.path.axes());
                if state.velocity == 0.
                    && state.acceleration == 0.
                    && (state.position == 0. || state.position == fixture.path.length().value())
                {
                    velocity = -velocity;
                }
            }
        });
        let calls =
            counters.allocation_count + counters.reallocation_count + counters.deallocation_count;
        if calls != 0 {
            return Err(format!("round trip heap calls: {calls}").into());
        }
        let comparison = MetricComparability::new(
            &request.benchmark_id,
            request.benchmark_version,
            request.implementation_version,
            MEASUREMENT_METHODOLOGY_VERSION,
            MetricMode::Allocations,
            MetricAggregation::Single,
        )
        .deterministic()
        .with_parameter("iterations", request.settings.batch_size.to_string())
        .with_parameter("leg_length", CORNER.to_string())
        .with_parameter("request_magnitude", REQUEST.to_string())
        .with_parameter("period_ns", PERIOD.as_nanos().to_string())
        .with_parameter("axis_limits_v_a_j", "0.6,60,6000;0.8,80,8000");
        let definition = MetricDefinition::new(
            "round_trip_heap_calls",
            "Round trip allocator calls",
            MetricUnit::Count,
            MetricDirection::LowerIsBetter,
            MetricTolerance::exact(),
            comparison,
        )?;
        metrics.push(MetricValue::from_value(definition, calls as f64)?);
    }
    Ok(metrics)
}

fn main() {
    if std::env::args().any(|arg| arg == "--request") {
        run_main(ReactivePolylineBenchmark);
    } else {
        println!("Run reactive_polyline through boundless-benchmark.");
    }
}
