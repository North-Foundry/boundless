use super::HermiteLaw;
use boundless_sdk::prelude::*;
use std::{cell::Cell, f64::consts::FRAC_PI_2, time::Duration};

#[derive(Debug)]
struct ExternalArc {
    axes: AxisSpace,
    center: [Scalar; 2],
    radius: Scalar,
    start_angle: Scalar,
    sweep: Scalar,
    start: [Scalar; 2],
    end: [Scalar; 2],
}

impl ExternalArc {
    /**
     * Construct a circular fixture with stored endpoint samples.
     */
    fn new(
        axes: AxisSpace,
        center: [Scalar; 2],
        radius: Scalar,
        start_angle: Scalar,
        sweep: Scalar,
    ) -> Self {
        let point = |angle: Scalar| {
            [
                center[0] + radius * angle.cos(),
                center[1] + radius * angle.sin(),
            ]
        };
        Self {
            axes,
            center,
            radius,
            start_angle,
            sweep,
            start: point(start_angle),
            end: point(start_angle + sweep),
        }
    }

    /**
     * Compute physical length for either sweep direction.
     */
    fn length_value(&self) -> Scalar {
        self.radius * self.sweep.abs()
    }
}

impl Path for ExternalArc {
    /**
     * Borrow the ordered Cartesian axes.
     */
    fn axis_space(&self) -> &AxisSpace {
        &self.axes
    }

    /**
     * Sample the external arc at normalized traveled distance.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        if !(0.0..=1.0).contains(&progress) {
            return Err(MotionError::InvalidProgress(progress));
        }
        if output.len() != 2 {
            return Err(MotionError::OutputDimension {
                expected: 2,
                actual: output.len(),
            });
        }
        if progress == 0.0 {
            output.copy_from_slice(&self.start);
        } else if progress == 1.0 {
            output.copy_from_slice(&self.end);
        } else {
            let angle = self.start_angle + self.sweep * progress;
            output[0] = self.center[0] + self.radius * angle.cos();
            output[1] = self.center[1] + self.radius * angle.sin();
        }
        Ok(())
    }
}

impl ArcLengthPath for ExternalArc {
    /**
     * Report the analytical distance under the fixture metric.
     */
    fn length(&self) -> PathLength {
        PathLength::new(self.length_value(), AxisUnit::Millimeters).unwrap()
    }

    /**
     * Differentiate the sweep with respect to normalized progress.
     */
    fn derivatives(&self, progress: Scalar, axis: usize) -> Result<PathDerivatives, MotionError> {
        if !(0.0..=1.0).contains(&progress) {
            return Err(MotionError::InvalidProgress(progress));
        }
        let angle = self.start_angle + self.sweep * progress;
        let scale = self.radius * self.sweep;
        let square = scale * self.sweep;
        Ok(match axis {
            0 => PathDerivatives {
                first: -scale * angle.sin(),
                second: -square * angle.cos(),
                third: Some(square * self.sweep * angle.sin()),
            },
            1 => PathDerivatives {
                first: scale * angle.cos(),
                second: -square * angle.sin(),
                third: Some(-square * self.sweep * angle.cos()),
            },
            _ => {
                return Err(MotionError::OutputDimension {
                    expected: 2,
                    actual: axis,
                });
            }
        })
    }

    /**
     * Bound both sinusoidal components over the full interval.
     */
    fn bounds(&self, axis: usize) -> Result<DerivativeBounds, MotionError> {
        if axis >= 2 {
            return Err(MotionError::OutputDimension {
                expected: 2,
                actual: axis,
            });
        }
        Ok(DerivativeBounds {
            first: self.radius * self.sweep.abs(),
            second: self.radius * self.sweep * self.sweep,
        })
    }
}

#[derive(Clone, Copy)]
struct ExternalMetric;

impl PathMetric for ExternalMetric {
    /**
     * Keep the curve’s constant-distance parameterization.
     */
    fn curve_length(&self, path: &dyn ArcLengthPath) -> Result<PathLength, MetricError> {
        Ok(path.length())
    }

    /**
     * Use Euclidean measurement for each retained line.
     */
    fn linear_length(
        &self,
        start: &Position,
        target: &Position,
    ) -> Result<PathLength, MetricError> {
        euclidean_linear_length(start, target)
    }
}

struct RestLookAhead;

impl LookAheadStrategy for RestLookAhead {
    /**
     * Select rest at every permitted boundary.
     */
    fn plan(
        &self,
        segments: &[PlanningSegment],
        caps: &[Scalar],
        _: &dyn MotionLaw,
    ) -> Result<Vec<Scalar>, PlanningError> {
        assert_eq!(caps.len(), segments.len() + 1);
        Ok(vec![0.0; caps.len()])
    }
}

/**
 * Plan and sample an application-owned nonlinear path using its metric and
 * certified differential bounds through the public SDK contracts.
 */
#[test]
fn external_arc_metric_and_nonlinear_geometry_plan_and_execute() {
    let axes = AxisSpace::builder()
        .linear("east")
        .linear("north")
        .build()
        .unwrap();
    let curve = ExternalArc::new(axes.clone(), [0.0, 0.0], 2.0, 0.0, FRAC_PI_2);
    let length = curve.length_value();
    let geometry = Geometry::from_curve(curve).unwrap();
    let feed = FeedRate::millimeters_per_second(5.0).unwrap();
    let block = MotionBlock::new(geometry, feed);
    let limits = AxisKinematicLimits::builder(axes)
        .axis(
            "east",
            AxisKinematicLimit::default()
                .with_velocity(10.0)
                .unwrap()
                .with_acceleration(100.0)
                .unwrap()
                .with_deceleration(100.0)
                .unwrap(),
        )
        .axis(
            "north",
            AxisKinematicLimit::default()
                .with_velocity(10.0)
                .unwrap()
                .with_acceleration(100.0)
                .unwrap()
                .with_deceleration(100.0)
                .unwrap(),
        )
        .build()
        .unwrap();
    let metric_constraints =
        project_nonlinear_constraints(block.geometry().curve().unwrap(), &limits).unwrap();
    assert!(metric_constraints.max_velocity().unwrap() < 10.0);

    let geometric = PathPlanner::plan(&[block], &ExactPathStrategyForTest).unwrap();
    let plan = MotionPlanner::with_metric(ExternalMetric)
        .plan_geometry(
            &geometric,
            &limits,
            &HermiteLaw {
                mismatch_derivative: false,
            },
            &RestLookAhead,
        )
        .unwrap();
    assert_eq!(plan.movements().len(), 1);
    assert_eq!(plan.movements()[0].path_length().unwrap().value(), length);
    let middle = plan.sample_at(Duration::from_secs(10)).unwrap();
    let expected = 2.0 / std::f64::consts::SQRT_2;
    assert!((middle.position().as_slice()[0] - expected).abs() < 1e-12);
    assert!((middle.position().as_slice()[1] - expected).abs() < 1e-12);
    assert_eq!(plan.source(0), Some(SegmentSource::Block(0)));
}

struct ExactPathStrategyForTest;

impl PathStrategy for ExactPathStrategyForTest {
    /**
     * Preserve every corner.
     */
    fn transition(
        &self,
        _: &[MotionBlock],
        _: usize,
        _: PathTolerance,
    ) -> Result<CornerAction, PlanningError> {
        Ok(CornerAction::Preserve)
    }
}

struct ApplicationMovement<'a>(&'a TimedMovement, Duration);

impl MotionPrimitive for ApplicationMovement<'_> {
    /**
     * Identify the application-owned fixture in executor events.
     */
    fn name(&self) -> &str {
        "application curve"
    }

    /**
     * Submit one sampled proposal and preserve unused logical time.
     */
    fn tick(
        &mut self,
        context: &mut ExecutionContext<'_>,
        budget: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        let consumed = budget.min(self.0.duration() - self.1);
        self.1 += consumed;
        context.command_position(self.0.position_at(self.1)?)?;
        Ok(if self.1 == self.0.duration() {
            PrimitiveResult::completed(consumed)
        } else {
            PrimitiveResult::running(consumed)
        })
    }
}

struct ExternalFilletStrategy;

impl PathStrategy for ExternalFilletStrategy {
    /**
     * Round the fixture’s unit right angle with a certified 0.1 mm radius.
     */
    fn transition(
        &self,
        blocks: &[MotionBlock],
        index: usize,
        _: PathTolerance,
    ) -> Result<CornerAction, PlanningError> {
        let axes = blocks[index].geometry().axis_space().clone();
        let arc = ExternalArc::new(axes, [0.9, 0.1], 0.1, -FRAC_PI_2, FRAC_PI_2);
        Ok(CornerAction::Replace {
            geometry: Geometry::from_curve(arc)?,
            deviation_bound: 0.05,
            radius: Some(0.1),
        })
    }
}

/**
 * An external strategy replaces an eligible corner and retains source mapping.
 */
#[test]
fn external_path_strategy_replaces_only_an_authorized_corner() {
    let axes = AxisSpace::builder()
        .linear("u")
        .linear("v")
        .build()
        .unwrap();
    let position = |u, v| axes.position(vec![u, v]).unwrap();
    let feed = FeedRate::millimeters_per_second(2.0).unwrap();
    let tolerance = PathTolerance::new(0.1).unwrap();
    let blocks = vec![
        MotionBlock::new(
            LinearPath::new(position(0.0, 0.0), position(1.0, 0.0)).unwrap(),
            feed,
        )
        .with_path_control(PathControl::Blend { tolerance }),
        MotionBlock::new(
            LinearPath::new(position(1.0, 0.0), position(1.0, 1.0)).unwrap(),
            feed,
        )
        .with_path_control(PathControl::Blend { tolerance }),
    ];
    let plan = PathPlanner::plan(&blocks, &ExternalFilletStrategy).unwrap();
    let limit = AxisKinematicLimit::default()
        .with_acceleration(10.)
        .unwrap()
        .with_deceleration(10.)
        .unwrap();
    let limits = AxisKinematicLimits::new(axes.clone(), [limit; 2]).unwrap();
    let timed = MotionPlanner::with_metric(ExternalMetric)
        .plan_geometry(
            &plan,
            &limits,
            &HermiteLaw {
                mismatch_derivative: false,
            },
            &RestLookAhead,
        )
        .unwrap();
    let mut executor = MotionExecutor::new(position(0., 0.)).unwrap();
    executor
        .enqueue_group(
            timed
                .movements()
                .iter()
                .map(|m| ApplicationMovement(m, Duration::ZERO)),
        )
        .unwrap();
    executor.start().unwrap();
    let middle = executor.tick(Duration::from_secs(30)).unwrap();
    assert_eq!(
        middle.snapshot().commanded_position(),
        timed.sample_at(Duration::from_secs(30)).unwrap().position()
    );
    let last = executor.tick(Duration::from_secs(30)).unwrap();
    assert_eq!(last.snapshot().commanded_position(), &position(1., 1.));
    assert_eq!(last.snapshot().state(), ExecutionState::Completed);
    assert_eq!(plan.segments().len(), 3);
    assert_eq!(plan.sources()[0], SegmentSource::Block(0));
    assert_eq!(
        plan.sources()[1],
        SegmentSource::Transition {
            incoming: 0,
            outgoing: 1
        }
    );
    assert_eq!(plan.sources()[2], SegmentSource::Block(1));
    assert!(matches!(
        plan.diagnostics()[0],
        CornerDiagnostic::Blended {
            radius: Some(0.1),
            deviation_bound: 0.05
        }
    ));
    assert_eq!(
        plan.programmed()[0].geometry().endpoints().1.as_slice(),
        &[1.0, 0.0]
    );
}

struct CountingStrategy<'a>(&'a Cell<usize>);

impl PathStrategy for CountingStrategy<'_> {
    /**
     * Count attempts to modify a protected corner.
     */
    fn transition(
        &self,
        _: &[MotionBlock],
        _: usize,
        _: PathTolerance,
    ) -> Result<CornerAction, PlanningError> {
        self.0.set(self.0.get() + 1);
        Ok(CornerAction::Preserve)
    }
}

/**
 * Check every block-level permission gate before an external strategy runs.
 */
#[test]
fn path_planner_never_calls_strategy_across_protected_or_ineligible_boundaries() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let p = |x, y| axes.position(vec![x, y]).unwrap();
    let feed = FeedRate::millimeters_per_second(1.0).unwrap();
    let blend = PathControl::Blend {
        tolerance: PathTolerance::new(0.1).unwrap(),
    };
    let make = |control| {
        MotionBlock::new(LinearPath::new(p(0.0, 0.0), p(1.0, 0.0)).unwrap(), feed)
            .with_path_control(control)
    };
    let protected = make(blend).protect_after();
    let cases = [
        vec![make(PathControl::ExactPath), make(blend)],
        vec![make(blend), make(PathControl::ExactPath)],
        vec![make(blend).stop_after(), make(blend)],
        vec![make(PathControl::ExactStop), make(blend)],
        vec![protected, make(blend)],
    ];
    for pair in cases {
        // Use connected, nonzero geometry while varying just boundary policy.
        let blocks = vec![
            pair[0].clone(),
            MotionBlock::new(LinearPath::new(p(1.0, 0.0), p(1.0, 1.0)).unwrap(), feed)
                .with_path_control(pair[1].path_control()),
        ];
        let calls = Cell::new(0);
        let result = PathPlanner::plan(&blocks, &CountingStrategy(&calls)).unwrap();
        assert_eq!(calls.get(), 0);
        assert_eq!(result.diagnostics(), &[CornerDiagnostic::Protected]);
    }
}

struct InvalidCertificateStrategy {
    bound: Scalar,
    radius: Option<Scalar>,
}

impl PathStrategy for InvalidCertificateStrategy {
    /**
     * Return an intentionally invalid certificate for validation tests.
     */
    fn transition(
        &self,
        blocks: &[MotionBlock],
        index: usize,
        _: PathTolerance,
    ) -> Result<CornerAction, PlanningError> {
        let axes = blocks[index].geometry().axis_space().clone();
        let arc = ExternalArc::new(axes, [0.9, 0.1], 0.1, -FRAC_PI_2, FRAC_PI_2);
        Ok(CornerAction::Replace {
            geometry: Geometry::from_curve(arc)?,
            deviation_bound: self.bound,
            radius: self.radius,
        })
    }
}

/**
 * Reject oversized or malformed external certificates before emitting geometry.
 */
#[test]
fn path_planner_rejects_invalid_external_blend_certificates() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let p = |x, y| axes.position(vec![x, y]).unwrap();
    let feed = FeedRate::millimeters_per_second(1.0).unwrap();
    let tolerance = PathTolerance::new(0.1).unwrap();
    let blocks = vec![
        MotionBlock::new(LinearPath::new(p(0.0, 0.0), p(1.0, 0.0)).unwrap(), feed)
            .with_path_control(PathControl::Blend { tolerance }),
        MotionBlock::new(LinearPath::new(p(1.0, 0.0), p(1.0, 1.0)).unwrap(), feed)
            .with_path_control(PathControl::Blend { tolerance }),
    ];
    for (bound, radius) in [
        (0.100_000_1, Some(0.1)),
        (f64::NAN, Some(0.1)),
        (0.05, Some(0.0)),
    ] {
        assert!(matches!(
            PathPlanner::plan(&blocks, &InvalidCertificateStrategy { bound, radius }),
            Err(PlanningError::InvalidTransition { index: 0 })
        ));
    }
}
