use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_sdk::{MotionBoundary, MotionFragment};
use boundless_standard::{
    ExactStopLookAhead, ForwardBackwardLookAhead, TrapezoidalProfileGenerator,
};

type TestResult = Result<(), Box<dyn std::error::Error>>;

/**
 * Build a one-axis machine with matching symmetric acceleration limits.
 */
fn machine(
    acceleration: Scalar,
) -> Result<(AxisSpace, AxisKinematicLimits), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("X").build()?;
    let limits = AxisKinematicLimits::builder(axes.clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_velocity(1_000.0)?
                .with_acceleration(acceleration)?
                .with_deceleration(acceleration)?,
        )
        .build()?;
    Ok((axes, limits))
}

/**
 * Construct one feed block from the origin with the requested length.
 */
fn block(axes: &AxisSpace, length: Scalar) -> Result<MotionBlock, Box<dyn std::error::Error>> {
    Ok(MotionBlock::new(
        LinearPath::new(axes.position([0.0])?, axes.position([length])?)?,
        FeedRate::millimeters_per_second(100.0)?,
    ))
}

/**
 * Plan with explicit velocity boundaries using the standard trapezoidal law.
 */
fn fragment(
    blocks: &[MotionBlock],
    limits: &AxisKinematicLimits,
    initial: MotionBoundary,
    terminal: MotionBoundary,
) -> Result<MotionFragment, PlanningError> {
    MotionPlanner::new().plan_sequence_with_boundaries(
        blocks,
        limits,
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
        initial,
        terminal,
    )
}

/**
 * Pin both requested physical endpoint velocities and keep an open result out
 * of the executable MotionPlan contract.
 */
#[test]
fn nonzero_endpoints_are_exact_and_remain_planning_only() -> TestResult {
    let (axes, limits) = machine(200.0)?;
    let blocks = [block(&axes, 100.0)?];
    let planned = fragment(
        &blocks,
        &limits,
        MotionBoundary::velocity(20.0),
        MotionBoundary::velocity(10.0),
    )?;

    assert_eq!(planned.boundary_velocities(), &[20.0, 10.0]);
    assert_eq!(planned.boundaries().0.velocity, 20.0);
    assert_eq!(planned.boundaries().1.velocity, 10.0);
    assert_eq!(
        planned
            .sample_at(Duration::ZERO)?
            .profile_sample()
            .velocity(),
        Some(0.2)
    );
    assert!(matches!(
        planned.into_closed(),
        Err(PlanningError::OpenBoundary {
            endpoint: "initial"
        })
    ));
    Ok(())
}

/**
 * Preserve default rest endpoints and allow only those fragments into a
 * closed executable plan.
 */
#[test]
fn rest_boundaries_close_and_existing_api_stays_closed() -> TestResult {
    let (axes, limits) = machine(200.0)?;
    let blocks = [block(&axes, 100.0)?];
    let planned = fragment(
        &blocks,
        &limits,
        MotionBoundary::velocity(0.0),
        MotionBoundary::velocity(0.0),
    )?;
    assert_eq!(planned.into_closed()?.boundary_velocities(), &[0.0, 0.0]);

    let legacy = MotionPlanner::new().plan_sequence(
        &blocks,
        &limits,
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
    )?;
    assert_eq!(legacy.boundary_velocities(), &[0.0, 0.0]);
    Ok(())
}

/**
 * Never let the exact-stop policy silently erase a caller's nonzero state.
 */
#[test]
fn exact_stop_policy_cannot_clip_required_endpoint_speeds() -> TestResult {
    let (axes, limits) = machine(200.0)?;
    let blocks = [block(&axes, 100.0)?];
    let result = MotionPlanner::new().plan_sequence_with_boundaries(
        &blocks,
        &limits,
        &TrapezoidalProfileGenerator,
        &ExactStopLookAhead,
        MotionBoundary::velocity(5.0),
        MotionBoundary::velocity(0.0),
    );
    assert!(matches!(
        result,
        Err(PlanningError::UnreachableBoundary {
            endpoint: "initial",
            velocity: 5.0
        })
    ));
    Ok(())
}

/**
 * Reject a boundary that cannot decelerate to rest within one short segment.
 */
#[test]
fn unreachable_endpoint_is_not_reduced_to_a_feasible_speed() -> TestResult {
    let (axes, limits) = machine(1.0)?;
    let blocks = [block(&axes, 1.0)?];
    let result = fragment(
        &blocks,
        &limits,
        MotionBoundary::velocity(100.0),
        MotionBoundary::velocity(0.0),
    );
    assert!(matches!(
        result,
        Err(PlanningError::UnreachableBoundary {
            endpoint: "initial",
            velocity: 100.0
        })
    ));
    let result = fragment(
        &blocks,
        &limits,
        MotionBoundary::velocity(0.0),
        MotionBoundary::velocity(100.0),
    );
    assert!(matches!(
        result,
        Err(PlanningError::UnreachableBoundary {
            endpoint: "terminal",
            velocity: 100.0
        })
    ));
    Ok(())
}

/**
 * Validate finite nonnegative boundary speeds and reject all specified
 * acceleration because the current law has velocity-only reachability.
 */
#[test]
fn invalid_and_unsupported_boundary_states_fail_explicitly() -> TestResult {
    let (axes, limits) = machine(200.0)?;
    let blocks = [block(&axes, 100.0)?];
    for speed in [-1.0, Scalar::NAN, Scalar::INFINITY] {
        assert!(matches!(
            fragment(
                &blocks,
                &limits,
                MotionBoundary::velocity(speed),
                MotionBoundary::velocity(0.0),
            ),
            Err(PlanningError::InvalidBoundaryVelocity {
                endpoint: "initial",
                ..
            })
        ));
    }
    assert!(matches!(
        fragment(
            &blocks,
            &limits,
            MotionBoundary {
                velocity: 0.0,
                acceleration: Some(0.0),
            },
            MotionBoundary::velocity(0.0),
        ),
        Err(PlanningError::UnsupportedBoundaryAcceleration {
            endpoint: "initial",
            value: 0.0
        })
    ));
    assert!(matches!(
        fragment(
            &blocks,
            &limits,
            MotionBoundary {
                velocity: 0.0,
                acceleration: Some(Scalar::NAN),
            },
            MotionBoundary::velocity(0.0),
        ),
        Err(PlanningError::InvalidBoundaryAcceleration {
            endpoint: "initial",
            ..
        })
    ));
    Ok(())
}

/**
 * Enforce endpoint physical caps and terminal stop requests before look-ahead.
 */
#[test]
fn feed_caps_and_terminal_stop_policy_are_not_overridden() -> TestResult {
    let (axes, limits) = machine(200.0)?;
    let blocks = [block(&axes, 100.0)?];
    assert!(matches!(
        fragment(
            &blocks,
            &limits,
            MotionBoundary::velocity(101.0),
            MotionBoundary::velocity(0.0),
        ),
        Err(PlanningError::BoundaryExceedsCap {
            endpoint: "initial",
            ..
        })
    ));

    let stopped = [blocks[0].clone().stop_after()];
    assert!(matches!(
        fragment(
            &stopped,
            &limits,
            MotionBoundary::velocity(0.0),
            MotionBoundary::velocity(1.0),
        ),
        Err(PlanningError::BoundaryExceedsCap {
            endpoint: "terminal",
            cap: 0.0,
            ..
        })
    ));
    Ok(())
}
