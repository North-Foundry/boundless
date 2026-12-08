use std::time::Duration;

use boundless_core::{AxisSpace, AxisTarget, DistanceMode, MotionExecutor, MotionPlanner};
use boundless_standard::{Dwell, LinearMovement, TimedMovementPrimitive};

/**
 * Build a two-axis coordinate space used by the standard primitive cases.
 */
fn axes() -> AxisSpace {
    AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap()
}

/**
 * Resolve a requested coordinate in the common test axis space.
 */
fn position(x: f64, y: f64) -> boundless_core::Position {
    axes().position([x, y]).unwrap()
}

/**
 * Plan a borrowed movement over a fixed duration and execute it through the public lifecycle.
 */
#[test]
fn borrowed_timed_movement_advances_and_reports_velocity() {
    let space = axes();
    let start = space.position([0.0, 0.0]).unwrap();
    let target = space.position([8.0, -4.0]).unwrap();
    let movement = MotionPlanner::new()
        .plan_linear(start.clone(), target.clone(), Duration::from_secs(2))
        .unwrap();
    let mut executor = MotionExecutor::new(start).unwrap();
    executor
        .enqueue(TimedMovementPrimitive::borrowed(&movement))
        .unwrap();
    executor.start().unwrap();

    let middle = executor.tick(Duration::from_secs(1)).unwrap();
    assert_eq!(middle.snapshot().commanded_position(), &position(4.0, -2.0));
    assert_eq!(middle.snapshot().primitive_progress(), Some(0.5));
    assert_eq!(
        middle
            .snapshot()
            .commanded_velocity()
            .unwrap()
            .axis_velocities(),
        &[Some(4.0), Some(-2.0)]
    );
    assert_eq!(
        middle
            .snapshot()
            .commanded_velocity()
            .unwrap()
            .path_velocity()
            .unwrap()
            .value(),
        20.0_f64.sqrt()
    );

    let end = executor.tick(Duration::from_secs(1)).unwrap();
    assert_eq!(end.snapshot().commanded_position(), &target);
    assert_eq!(
        end.snapshot().state(),
        boundless_core::ExecutionState::Completed
    );
}

/**
 * Resolve incremental partial coordinates only at activation and retain unspecified axes.
 */
#[test]
fn linear_movement_builder_resolves_incremental_partial_targets() {
    let movement = LinearMovement::builder()
        .target(AxisTarget::new("X", 9.0))
        .distance_mode(DistanceMode::Incremental)
        .timing(Duration::from_secs(2))
        .build()
        .unwrap();
    let start = position(1.0, 2.0);
    let mut executor = MotionExecutor::new(start).unwrap();
    executor.enqueue(movement).unwrap();
    executor.start().unwrap();

    let middle = executor.tick(Duration::from_secs(1)).unwrap();
    assert_eq!(middle.snapshot().commanded_position(), &position(5.5, 2.0));
    assert_eq!(middle.snapshot().primitive_progress(), Some(0.5));
    let end = executor.tick(Duration::from_secs(1)).unwrap();
    assert_eq!(end.snapshot().commanded_position(), &position(10.0, 2.0));
}

/**
 * Keep the commanded position fixed while a dwell consumes its complete duration.
 */
#[test]
fn dwell_holds_position_until_its_duration_expires() {
    let initial = position(-3.0, 6.0);
    let mut executor = MotionExecutor::new(initial.clone()).unwrap();
    executor
        .enqueue(Dwell::new(Duration::from_millis(750)).unwrap())
        .unwrap();
    executor.start().unwrap();

    let running = executor.tick(Duration::from_millis(500)).unwrap();
    assert_eq!(running.snapshot().commanded_position(), &initial);
    assert_eq!(running.snapshot().primitive_progress(), None);
    assert_eq!(
        running
            .snapshot()
            .commanded_velocity()
            .unwrap()
            .axis_velocities(),
        &[Some(0.0), Some(0.0)]
    );
    assert_eq!(
        running.snapshot().state(),
        boundless_core::ExecutionState::Running
    );

    let complete = executor.tick(Duration::from_millis(500)).unwrap();
    assert_eq!(complete.snapshot().commanded_position(), &initial);
    assert_eq!(complete.consumed_time(), Duration::from_millis(250));
    assert_eq!(complete.remaining_time(), Duration::from_millis(250));
    assert_eq!(
        complete.snapshot().state(),
        boundless_core::ExecutionState::Completed
    );
    assert_eq!(
        complete
            .events()
            .iter()
            .filter(|event| matches!(
                event,
                boundless_core::ExecutionEvent::PrimitiveCompleted { .. }
            ))
            .count(),
        1
    );
}

/**
 * Reject empty linear target sets and zero-duration dwells before execution.
 */
#[test]
fn standard_builders_reject_invalid_durations_and_targets() {
    assert!(
        LinearMovement::builder()
            .timing(Duration::from_secs(1))
            .build()
            .is_err()
    );
    assert!(Dwell::new(Duration::ZERO).is_err());
}

/**
 * Program mixed-coordinate spaces by duration and reject an incompatible default feed metric.
 */
#[test]
fn mixed_axis_moves_require_a_compatible_feed_metric() {
    use boundless_core::{ExecutionState, FeedRate, PlanningError};

    let axes = AxisSpace::builder()
        .linear("slide")
        .rotary("swivel")
        .build()
        .unwrap();
    let mut executor = MotionExecutor::new(axes.position([0.0, 90.0]).unwrap()).unwrap();
    let duration = Duration::from_secs(2);
    executor
        .enqueue(
            LinearMovement::builder()
                .axis("slide", 4.0)
                .axis("swivel", -15.0)
                .incremental()
                .timing(duration)
                .build()
                .unwrap(),
        )
        .unwrap();
    executor
        .enqueue(
            LinearMovement::builder()
                .axis("slide", 1.0)
                .incremental()
                .timing(FeedRate::millimeters_per_second(1.0).unwrap())
                .build()
                .unwrap(),
        )
        .unwrap();
    executor.start().unwrap();

    let accepted = executor.tick(duration).unwrap();
    assert_eq!(
        accepted.snapshot().commanded_position().as_slice(),
        &[4.0, 75.0]
    );
    let failure = executor.tick(duration).unwrap_err();
    let fault = failure.fault().unwrap();
    assert_eq!(fault.source.as_str(), "planner");
    assert!(matches!(
        fault.cause().unwrap().downcast_ref::<PlanningError>(),
        Some(PlanningError::Metric(_)),
    ));
    assert_eq!(executor.state(), ExecutionState::Faulted);
    assert_eq!(
        executor.snapshot().commanded_position(),
        accepted.snapshot().commanded_position()
    );
}

/**
 * Resolve an incremental target from a position established by an earlier queued movement.
 */
#[test]
fn linear_movement_resolves_incremental_targets_at_activation() {
    let mut executor = MotionExecutor::new(position(1.0, 2.0)).unwrap();
    for movement in [
        LinearMovement::builder().axis("Y", 9.0),
        LinearMovement::builder().axis("Y", -1.0).incremental(),
    ] {
        executor
            .enqueue(movement.timing(Duration::from_secs(1)).build().unwrap())
            .unwrap();
    }
    executor.start().unwrap();
    let step = executor.tick(Duration::from_secs(2)).unwrap();
    assert_eq!(step.snapshot().commanded_position(), &position(1.0, 8.0));
}

/**
 * Keep a borrowed timed path discontinuity from publishing any coordinates.
 */
#[test]
fn timed_movement_requires_its_exact_committed_start() {
    let start = position(0.0, 0.0);
    let movement = MotionPlanner::new()
        .plan_linear(
            position(1.0, 0.0),
            position(2.0, 0.0),
            Duration::from_secs(1),
        )
        .unwrap();
    let mut executor = MotionExecutor::new(start.clone()).unwrap();
    executor
        .enqueue(TimedMovementPrimitive::borrowed(&movement))
        .unwrap();
    executor.start().unwrap();
    let error = executor.tick(Duration::from_secs(1)).unwrap_err();
    assert_eq!(
        error.fault().unwrap().code.as_str(),
        "boundless.motion.discontinuous_path"
    );
    assert_eq!(executor.snapshot().commanded_position(), &start);
}
