use std::time::Duration;

use boundless_sdk::prelude::*;

/**
 * Verify downstream use of math, axis configuration and linear interpolation
 * using only the public SDK imports and without a simulation dependency.
 */
#[test]
fn construct_and_evaluate_motion_through_sdk() {
    let point = Point::new([-2.0, 3.5]).unwrap();
    let delta = Vector::new([2.0, -0.5]).unwrap();
    let target = point.translated(&delta).unwrap();
    let axes = AxisSpace::builder()
        .linear("slide")
        .rotary("swivel")
        .build()
        .unwrap();
    let path = LinearPath::new(
        axes.position(point.as_slice()).unwrap(),
        axes.position(target.as_slice()).unwrap(),
    )
    .unwrap();
    let movement = TimedMovement::new(path, Duration::from_millis(6)).unwrap();
    let position = movement.position_at(Duration::from_millis(3)).unwrap();
    assert_eq!(position.coordinate("slide").unwrap(), -1.0);
    assert_eq!(position.coordinate("swivel").unwrap(), 3.25);
}

/**
 * Verify duration planning is available without the optional simulation feature.
 */
#[test]
fn plan_duration_through_core_only_sdk() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let start = axes.position([2.0]).unwrap();
    let target = axes.position([12.0]).unwrap();
    let movement = MotionPlanner::default()
        .plan_linear(
            start,
            target,
            MotionTiming::Duration(Duration::from_secs(2)),
        )
        .unwrap();

    assert_eq!(movement.duration(), Duration::from_secs(2));
    assert_eq!(
        movement.timing(),
        MotionTiming::Duration(Duration::from_secs(2))
    );
    assert_eq!(movement.path_length().unwrap().value(), 10.0);
}

/**
 * Verify feed planning and velocity metadata are available in core-only mode.
 */
#[test]
fn plan_feed_through_core_only_sdk() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let movement = MotionPlanner::default()
        .plan_linear(
            axes.position([0.0, 0.0]).unwrap(),
            axes.position([3.0, 4.0]).unwrap(),
            FeedRate::millimeters_per_minute(600.0).unwrap(),
        )
        .unwrap();

    assert_eq!(movement.duration(), Duration::from_millis(500));
    assert_eq!(movement.path_length().unwrap().value(), 5.0);
    let velocity = movement.commanded_velocity().unwrap();
    assert_eq!(velocity.axis_velocities(), &[Some(6.0), Some(8.0)]);
    assert_eq!(velocity.path_velocity().unwrap().value(), 10.0);
}
