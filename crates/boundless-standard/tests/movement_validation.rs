use std::time::Duration;

use boundless_sdk::{
    AxisSpace, FeedRate, LinearPath, MetricError, MotionError, PlanningError, TimedMovement,
};
use boundless_sdk::{MotionExecutor, MotionPlanner};
use boundless_standard::TimedMovementPrimitive;

/**
 * Verify that an empty plan records only the commanded initial state.
 */
#[test]
fn empty_sequence() {
    let space = AxisSpace::builder().linear("slide").build().unwrap();
    let executor = MotionExecutor::new(space.position([3.5]).unwrap()).unwrap();
    let snapshot = executor.snapshot();
    assert_eq!(snapshot.execution_time(), Duration::ZERO);
    assert_eq!(snapshot.pending_count(), 0);
    assert_eq!(snapshot.commanded_position().as_slice(), [3.5]);
}

/**
 * Reject invalid dimensions, zero duration and incompatible endpoints.
 */
#[test]
fn invalid_movement() {
    let space = AxisSpace::builder().linear("slide").build().unwrap();
    assert!(space.position([0.; 2]).is_err());
    let origin = space.position([0.]).unwrap();
    let target = space.position([1.]).unwrap();
    let path = LinearPath::new(origin.clone(), target).unwrap();
    assert!(matches!(
        TimedMovement::new(path, Duration::ZERO),
        Err(MotionError::ZeroDuration)
    ));
    let incompatible = AxisSpace::builder().rotary("slide").build().unwrap();
    assert!(LinearPath::new(origin, incompatible.position([1.]).unwrap()).is_err());
}

/**
 * Reject an unsupported metric between two valid duration moves without disturbing the queue.
 */
#[test]
fn rejected_feed_preserves_queued_motion() {
    let axes = AxisSpace::builder()
        .linear("X")
        .rotary("A")
        .build()
        .unwrap();
    let planner = MotionPlanner::new();
    let duration = Duration::from_millis(2);
    let start = axes.position([0., 0.]).unwrap();
    let middle = axes.position([2., 3.]).unwrap();
    let mut executor = MotionExecutor::new(start.clone()).unwrap();
    let first = planner
        .plan_linear(start, middle.clone(), duration)
        .unwrap();
    executor
        .enqueue(TimedMovementPrimitive::new(first))
        .unwrap();
    let before = executor.snapshot();
    assert!(matches!(
        planner.plan_linear(
            middle.clone(),
            axes.position([10., 10.]).unwrap(),
            FeedRate::millimeters_per_minute(600.).unwrap()
        ),
        Err(PlanningError::Metric(MetricError::UnsupportedAxisSpace))
    ));
    assert_eq!(executor.snapshot(), before);
    let last = planner
        .plan_linear(middle, axes.position([6., 7.]).unwrap(), duration)
        .unwrap();
    executor.enqueue(TimedMovementPrimitive::new(last)).unwrap();
    executor.start().unwrap();
    let step = executor.tick(Duration::from_millis(3)).unwrap();
    assert_eq!(step.snapshot().commanded_position().as_slice(), [4., 5.]);
    let end = executor.tick(duration).unwrap();
    assert_eq!(end.snapshot().execution_time(), Duration::from_millis(4));
    assert_eq!(end.snapshot().commanded_position().as_slice(), [6., 7.]);
}
