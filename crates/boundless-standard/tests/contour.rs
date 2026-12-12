use boundless_sdk::prelude::*;
use boundless_standard::{
    CircularBlendingStrategy, ExactPathStrategy, ForwardBackwardLookAhead, PositionLimitValidator,
    TimedMovementPrimitive, TrapezoidalProfileGenerator,
};
use std::time::Duration;

type TestResult = Result<(), Box<dyn std::error::Error>>;

/**
 * Program a millimeter polyline with a feed change and asymmetric tolerance.
 */
fn program<const D: usize>(
    axes: &AxisSpace,
    points: &[[Scalar; D]],
    tolerance: Scalar,
) -> Vec<MotionBlock> {
    points
        .windows(2)
        .enumerate()
        .map(|(index, pair)| {
            let line = LinearPath::new(
                axes.position(pair[0]).unwrap(),
                axes.position(pair[1]).unwrap(),
            )
            .unwrap();
            MotionBlock::new(
                line,
                FeedRate::millimeters_per_second(if index == 0 { 100.0 } else { 50.0 }).unwrap(),
            )
            .with_path_control(PathControl::Blend {
                tolerance: PathTolerance::new(if index == 0 {
                    tolerance * 2.0
                } else {
                    tolerance
                })
                .unwrap(),
            })
        })
        .collect()
}

/**
 * Check the analytical right-angle solution, strict feed, backward braking,
 * physical derivatives, exact tick accounting and intermediate fault attribution.
 */
#[test]
fn right_angle_motion_and_execution() -> TestResult {
    let axes = AxisSpace::builder()
        .linear("rail")
        .linear("cross")
        .build()?;
    let blocks = program(&axes, &[[0., 0.], [100., 0.], [100., 100.]], 0.01);
    let limit = AxisKinematicLimit::default()
        .with_acceleration(200.)?
        .with_deceleration(180.)?
        .with_velocity(90.)?;
    let limits = AxisKinematicLimits::new(axes.clone(), [limit, limit.with_velocity(70.)?])?;
    let planner = MotionPlanner::new();
    let time = |g: &GeometricPlan| {
        planner.plan_geometry(
            g,
            &limits,
            &TrapezoidalProfileGenerator,
            &ForwardBackwardLookAhead,
        )
    };
    let exact = PathPlanner::plan(&blocks, &ExactPathStrategy)?;
    assert_eq!(time(&exact)?.boundary_velocities(), &[0., 0., 0.]);
    let geometry = PathPlanner::plan(&blocks, &CircularBlendingStrategy)?;
    let CornerDiagnostic::Blended {
        radius: Some(r),
        deviation_bound,
    } = geometry.diagnostics()[0]
    else {
        panic!("{:?}", geometry.diagnostics())
    };
    assert!((r - 0.01 / (2_f64.sqrt() - 1.)).abs() < 1e-9);
    assert!(r * (2_f64.sqrt() - 1.) <= deviation_bound && deviation_bound <= 0.01);
    assert_eq!(geometry.segments()[1].feed().per_second(), 50.);
    let plan = time(&geometry)?;
    assert_eq!(
        plan.source(1),
        Some(SegmentSource::Transition {
            incoming: 0,
            outgoing: 1
        })
    );
    assert_eq!(plan.source(3), None);
    let speeds = plan.boundary_velocities();
    assert_eq!((speeds[0], speeds[3]), (0., 0.));
    for &speed in &speeds[1..3] {
        assert!(speed > 0. && speed <= (180. * r).sqrt());
    }
    for pair in plan.movements().windows(2) {
        let left = pair[0].commanded_velocity_at(pair[0].duration())?.unwrap();
        let right = pair[1].commanded_velocity_at(Duration::ZERO)?.unwrap();
        for (a, b) in left.axis_velocities().iter().zip(right.axis_velocities()) {
            assert!((a.unwrap() - b.unwrap()).abs() < 1e-12);
        }
    }
    let arc = &plan.movements()[1];
    assert!((arc.path_length().unwrap().value() - r * std::f64::consts::FRAC_PI_2).abs() < 1e-12);
    for n in 0..=200 {
        let t = arc.duration() * n / 200;
        let v = arc.commanded_velocity_at(t)?.unwrap();
        assert!(v.axis_velocities().iter().all(|v| v.unwrap().abs() <= 50.));
        if let Some(acceleration) = arc.axis_acceleration_at(t)? {
            assert!(acceleration.iter().all(|a| a.abs() <= 180. + 1e-10));
        }
    }
    let mut executor = MotionExecutor::new(axes.position([0., 0.])?)?;
    TimedMovementPrimitive::enqueue_plan(&mut executor, &plan)?;
    executor.start()?;
    let first = executor.tick(plan.end_times()[0])?;
    assert_eq!(first.consumed_time(), plan.end_times()[0]);
    executor.clear_pending();
    assert_eq!(executor.pending_count(), 2);
    let last = executor.tick(plan.duration())?;
    assert_eq!(last.remaining_time(), plan.end_times()[0]);
    assert_eq!(
        last.snapshot().commanded_position().as_slice(),
        &[100., 100.]
    );
    let allowed = AxisLimits::builder(axes.clone())
        .axis("cross", AxisLimit::new(None, Some(0.))?)
        .build()?;
    let mut checked = MotionExecutor::builder()
        .initial_position(axes.position([0., 0.])?)
        .validator(PositionLimitValidator::new(allowed))
        .build()?;
    let ids = TimedMovementPrimitive::enqueue_plan(&mut checked, &plan)?;
    checked.start()?;
    let error = checked.tick(plan.duration()).unwrap_err();
    let partial = error.step().unwrap();
    assert_eq!(partial.consumed_time(), plan.end_times()[0]);
    assert!(
        matches!(partial.events().last(),Some(ExecutionEvent::PrimitiveFaulted{primitive_id,..}) if *primitive_id==ids[1])
    );
    Ok(())
}

/**
 * Two corners share a short arm. Test the residual and both kinds of barriers.
 */
#[test]
fn bounded_neighbors_and_modal_protection() -> TestResult {
    let axes = AxisSpace::builder().linear("u").linear("v").build()?;
    let blocks = program(
        &axes,
        &[[0., 0.], [100., 0.], [100., 0.05], [200., 0.05]],
        0.1,
    );
    let plan = PathPlanner::plan(&blocks, &CircularBlendingStrategy)?;
    assert_eq!(plan.segments().len(), 5);
    let (a, b) = plan.segments()[2].geometry().endpoints();
    assert!(b.as_slice()[1] - a.as_slice()[1] >= 0.00499);
    for pair in plan.segments().windows(2) {
        assert_eq!(
            pair[0].geometry().endpoints().1,
            pair[1].geometry().endpoints().0
        );
    }
    for mode in [PathControl::ExactPath, PathControl::ExactStop] {
        let mut protected = blocks.clone();
        protected[1] = protected[1].clone().with_path_control(mode);
        let g = PathPlanner::plan(&protected, &CircularBlendingStrategy)?;
        assert_eq!(g.diagnostics(), &[CornerDiagnostic::Protected; 2]);
        assert_eq!(
            g.segments()[1].requires_stop(),
            mode == PathControl::ExactStop
        );
    }
    for first in [
        blocks[0].clone().stop_after(),
        blocks[0].clone().protect_after(),
    ] {
        let g = PathPlanner::plan(
            &[first, blocks[1].clone(), blocks[2].clone()],
            &CircularBlendingStrategy,
        )?;
        assert_eq!(g.segments().len(), 4);
        assert_eq!(g.diagnostics()[0], CornerDiagnostic::Protected);
    }
    Ok(())
}

/**
 * The lift returns to the same coordinate, yet its normal acceleration
 * caps the entire arc. A displacement-only projection would ignore it.
 */
#[test]
fn zero_chord_component_still_limits_corner_speed() -> TestResult {
    let axes = AxisSpace::builder()
        .linear("slide")
        .linear("lift")
        .build()?;
    let blocks = program(&axes, &[[-10., -10.], [0., 0.], [10., -10.]], 0.1);
    let g = PathPlanner::plan(&blocks, &CircularBlendingStrategy)?;
    let (a, b) = g.segments()[1].geometry().endpoints();
    assert_eq!(a.as_slice()[1], b.as_slice()[1]);
    let limits = AxisKinematicLimits::new(
        axes,
        [
            AxisKinematicLimit::default()
                .with_acceleration(1000.)?
                .with_deceleration(1000.)?,
            AxisKinematicLimit::default()
                .with_acceleration(2.)?
                .with_deceleration(4.)?,
        ],
    )?;
    let plan = MotionPlanner::new().plan_geometry(
        &g,
        &limits,
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
    )?;
    let CornerDiagnostic::Blended {
        radius: Some(radius),
        ..
    } = g.diagnostics()[0]
    else {
        panic!("expected a circular transition")
    };
    for &speed in &plan.boundary_velocities()[1..3] {
        assert!(speed > 0. && speed * speed / radius <= 1. + 1e-12);
    }
    let arc = &plan.movements()[1];
    let mid = arc.position_at(arc.duration() / 2)?;
    assert!(mid.as_slice()[1] > a.as_slice()[1]);
    Ok(())
}

/**
 * Distinguish a geometric barrier from an exact temporal stop on collinear
 * blocks and verify both transitions in a single program.
 */
#[test]
fn modal_changes_keep_protected_collinear_speed_and_mandatory_rest() -> TestResult {
    let axes = AxisSpace::builder().linear("rail").linear("head").build()?;
    let mut blocks = program(
        &axes,
        &[[0., 0.], [10., 0.], [20., 0.], [30., 0.], [30., 10.]],
        0.01,
    );
    blocks[0] = blocks[0].clone().protect_after();
    blocks[1] = blocks[1].clone().with_path_control(PathControl::ExactStop);
    let limits = AxisKinematicLimits::new(
        axes,
        [AxisKinematicLimit::default()
            .with_acceleration(20.)?
            .with_deceleration(20.)?; 2],
    )?;
    let g = PathPlanner::plan(&blocks, &CircularBlendingStrategy)?;
    assert_eq!(g.segments().len(), 5);
    let plan = MotionPlanner::new().plan_geometry(
        &g,
        &limits,
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
    )?;
    assert!(plan.boundary_velocities()[1] > 0.);
    assert_eq!(plan.boundary_velocities()[2], 0.);
    assert!(plan.boundary_velocities()[3] > 0.);
    Ok(())
}
