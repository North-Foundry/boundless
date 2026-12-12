use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::{
    ForwardBackwardLookAhead, PositionLimitValidator, TimedMovementPrimitive,
    TrapezoidalProfileGenerator,
};

/**
 * Build the three-block 100 mm reference sequence with distinct feed caps.
 */
fn reference_plan() -> Result<(AxisSpace, MotionPlan), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("X").build()?;
    let limits = AxisKinematicLimits::builder(axes.clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_velocity(100.0)?
                .with_acceleration(200.0)?
                .with_deceleration(200.0)?,
        )
        .build()?;
    let positions = [0.0, 100.0, 200.0, 300.0]
        .into_iter()
        .map(|coordinate| axes.position([coordinate]))
        .collect::<Result<Vec<_>, _>>()?;
    let feeds = [100.0, 50.0, 80.0]
        .into_iter()
        .map(FeedRate::millimeters_per_second)
        .collect::<Result<Vec<_>, _>>()?;
    let blocks = (0..3)
        .map(|index| {
            Ok(MotionBlock::new(
                LinearPath::new(positions[index].clone(), positions[index + 1].clone())?,
                feeds[index],
            ))
        })
        .collect::<Result<Vec<_>, MotionError>>()?;
    let plan = MotionPlanner::new().plan_sequence(
        &blocks,
        &limits,
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
    )?;
    Ok((axes, plan))
}

/**
 * Create an executor and borrow every movement from the supplied plan.
 */
fn executor_for<'plan>(
    initial_position: Position,
    plan: &'plan MotionPlan,
) -> Result<MotionExecutor<'plan>, ExecutionError> {
    let mut executor = MotionExecutor::new(initial_position)?;
    TimedMovementPrimitive::enqueue_plan(&mut executor, plan)?;
    Ok(executor)
}

/**
 * Defer activation at an exact tick boundary, then verify leftover time can
 * cross one boundary and continue the next movement in the same tick.
 */
#[test]
fn exact_boundary_defers_activation_and_leftover_crosses_one_boundary()
-> Result<(), Box<dyn std::error::Error>> {
    let (axes, plan) = reference_plan()?;
    let mut executor = executor_for(axes.position([0.0])?, &plan)?;
    executor.start()?;

    let first = executor.tick(plan.end_times()[0])?;
    assert_eq!(first.consumed_time(), plan.end_times()[0]);
    assert_eq!(first.remaining_time(), Duration::ZERO);
    assert_eq!(first.snapshot().commanded_position().as_slice(), &[100.0]);
    assert_eq!(first.snapshot().pending_count(), 2);
    assert_eq!(first.events().len(), 2);
    assert!(matches!(
        first.events()[0],
        ExecutionEvent::PrimitiveStarted { .. }
    ));
    assert!(matches!(
        first.events()[1],
        ExecutionEvent::PrimitiveCompleted { .. }
    ));

    let mut crossing_executor = executor_for(axes.position([0.0])?, &plan)?;
    crossing_executor.start()?;
    let budget = plan.end_times()[0] + Duration::from_millis(500);
    let step = crossing_executor.tick(budget)?;
    assert_eq!(step.consumed_time(), budget);
    assert_eq!(step.remaining_time(), Duration::ZERO);
    assert_eq!(step.snapshot().commanded_position().as_slice(), &[125.0]);
    assert_eq!(step.events().len(), 3);
    assert!(matches!(
        step.events()[0],
        ExecutionEvent::PrimitiveStarted { .. }
    ));
    assert!(matches!(
        step.events()[1],
        ExecutionEvent::PrimitiveCompleted { .. }
    ));
    assert!(matches!(
        step.events()[2],
        ExecutionEvent::PrimitiveStarted { .. }
    ));

    Ok(())
}

/**
 * Retain a started plan's continuation when pending work is cleared at an
 * exact tick boundary, and preserve the identities returned by enqueue_plan.
 */
#[test]
fn clear_pending_preserves_started_plan_across_exact_boundary()
-> Result<(), Box<dyn std::error::Error>> {
    let (axes, plan) = reference_plan()?;
    let mut executor = MotionExecutor::new(axes.position([0.0])?)?;
    let identifiers = TimedMovementPrimitive::enqueue_plan(&mut executor, &plan)?;
    assert_eq!(identifiers.len(), plan.movements().len());
    executor.start()?;

    let first = executor.tick(plan.end_times()[0])?;
    assert!(matches!(
        first.events()[0],
        ExecutionEvent::PrimitiveStarted { primitive_id, .. } if primitive_id == identifiers[0]
    ));
    assert_eq!(first.snapshot().pending_count(), 2);

    executor.enqueue(TimedMovementPrimitive::borrowed(&plan.movements()[0]))?;
    assert_eq!(executor.snapshot().pending_count(), 3);
    executor.clear_pending();
    assert_eq!(executor.snapshot().pending_count(), 2);

    let next = executor.tick(Duration::from_nanos(1))?;
    assert!(matches!(
        next.events().first(),
        Some(ExecutionEvent::PrimitiveStarted { primitive_id, .. }) if *primitive_id == identifiers[1]
    ));
    assert_eq!(next.snapshot().pending_count(), 1);
    assert_eq!(
        next.snapshot().execution_time(),
        plan.end_times()[0] + Duration::from_nanos(1)
    );

    Ok(())
}

/**
 * Cross two planned movements in one tick and verify exact leftover time and
 * ordered lifecycle events for the active third movement.
 */
#[test]
fn one_tick_crosses_multiple_movements_in_order() -> Result<(), Box<dyn std::error::Error>> {
    let (axes, plan) = reference_plan()?;
    let mut executor = executor_for(axes.position([0.0])?, &plan)?;
    executor.start()?;
    let extra = Duration::from_millis(250);
    let budget = plan.end_times()[1] + extra;

    let step = executor.tick(budget)?;
    let expected_position = plan.sample_at(budget)?.position().clone();

    assert_eq!(plan.boundary_velocities(), &[0.0, 50.0, 50.0, 0.0]);
    assert_eq!(step.consumed_time(), budget);
    assert_eq!(step.remaining_time(), Duration::ZERO);
    assert_eq!(step.snapshot().execution_time(), budget);
    assert!(
        (step.snapshot().commanded_position().as_slice()[0] - expected_position.as_slice()[0])
            .abs()
            <= 1e-9
    );
    assert_eq!(
        step.events()
            .iter()
            .filter(|event| matches!(event, ExecutionEvent::PrimitiveCompleted { .. }))
            .count(),
        2
    );
    assert_eq!(
        step.events()
            .iter()
            .filter(|event| matches!(event, ExecutionEvent::PrimitiveStarted { .. }))
            .count(),
        3
    );
    assert!(matches!(
        step.events().last(),
        Some(ExecutionEvent::PrimitiveStarted { .. })
    ));

    Ok(())
}

/**
 * Keep active movement progress and logical time unchanged while paused, then
 * resume the same borrowed primitive.
 */
#[test]
fn pause_and_resume_preserve_borrowed_movement_progress() -> Result<(), Box<dyn std::error::Error>>
{
    let (axes, plan) = reference_plan()?;
    let mut executor = executor_for(axes.position([0.0])?, &plan)?;
    executor.start()?;
    let before_pause = executor.tick(Duration::from_millis(400))?;
    let position_before_pause = before_pause.snapshot().commanded_position().clone();
    let time_before_pause = before_pause.snapshot().execution_time();

    executor.pause()?;
    let paused = executor.tick(Duration::from_secs(2))?;
    assert_eq!(paused.consumed_time(), Duration::ZERO);
    assert_eq!(paused.remaining_time(), Duration::from_secs(2));
    assert_eq!(
        paused.snapshot().commanded_position(),
        &position_before_pause
    );
    assert_eq!(paused.snapshot().execution_time(), time_before_pause);
    executor.clear_pending();
    assert_eq!(executor.snapshot().pending_count(), 2);

    executor.resume()?;
    let resumed = executor.tick(Duration::from_millis(100))?;
    assert_eq!(resumed.consumed_time(), Duration::from_millis(100));
    assert_eq!(
        resumed.snapshot().execution_time(),
        time_before_pause + Duration::from_millis(100)
    );
    assert!(
        resumed.snapshot().commanded_position().as_slice()[0] > position_before_pause.as_slice()[0]
    );

    Ok(())
}

/**
 * Retain the primitive's existing start-position check and fault before any
 * mismatched plan movement can commit.
 */
#[test]
fn mismatched_plan_start_faults_without_committing_motion() -> Result<(), Box<dyn std::error::Error>>
{
    let (axes, plan) = reference_plan()?;
    let mut executor = executor_for(axes.position([1.0])?, &plan)?;
    executor.start()?;

    let error = executor.tick(Duration::from_secs(1)).unwrap_err();

    assert!(matches!(error, ExecutionError::Faulted { .. }));
    assert_eq!(
        error
            .step()
            .unwrap()
            .snapshot()
            .commanded_position()
            .as_slice(),
        &[1.0]
    );
    assert_eq!(error.step().unwrap().consumed_time(), Duration::ZERO);
    assert!(matches!(
        error.step().unwrap().events().last(),
        Some(ExecutionEvent::PrimitiveFaulted { .. })
    ));

    Ok(())
}

/**
 * Reject the second movement after the first has completed, preserving the
 * first endpoint, its consumed time, and the partial lifecycle event history.
 */
#[test]
fn validation_failure_keeps_prior_movement_committed() -> Result<(), Box<dyn std::error::Error>> {
    let (axes, plan) = reference_plan()?;
    let coordinate_limits = AxisLimits::builder(axes.clone())
        .axis("X", AxisLimit::new(None, Some(100.0))?)
        .build()?;
    let mut executor = MotionExecutor::builder()
        .initial_position(axes.position([0.0])?)
        .validator(PositionLimitValidator::new(coordinate_limits))
        .build()?;
    let identifiers = TimedMovementPrimitive::enqueue_plan(&mut executor, &plan)?;
    executor.start()?;
    let budget = plan.end_times()[0] + Duration::from_secs(1);

    let error = executor.tick(budget).unwrap_err();
    let step = error
        .step()
        .expect("validator rejection retains a partial step");

    assert_eq!(step.consumed_time(), plan.end_times()[0]);
    assert_eq!(step.remaining_time(), Duration::from_secs(1));
    assert_eq!(step.snapshot().execution_time(), plan.end_times()[0]);
    assert_eq!(step.snapshot().commanded_position().as_slice(), &[100.0]);
    assert_eq!(
        step.events()
            .iter()
            .filter(|event| matches!(event, ExecutionEvent::PrimitiveCompleted { .. }))
            .count(),
        1
    );
    assert!(matches!(
        step.events().last(),
        Some(ExecutionEvent::PrimitiveFaulted { primitive_id, .. }) if *primitive_id == identifiers[1]
    ));
    executor.clear_pending();
    assert_eq!(executor.snapshot().pending_count(), 1);
    assert_eq!(identifiers.len(), 3);

    Ok(())
}
