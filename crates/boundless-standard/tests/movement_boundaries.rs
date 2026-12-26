use boundless_sdk::prelude::*;
use boundless_standard::TimedMovementPrimitive;
use std::time::Duration;

/**
 * Check every millisecond of two identical XYZ executor runs.
 */
#[test]
fn reference_ticks_are_repeatable() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let movement = MotionPlanner::new()
        .plan_linear(
            axes.position([0.0; 3]).unwrap(),
            axes.position([10., 20., 30.]).unwrap(),
            Duration::from_secs(2),
        )
        .unwrap();
    let run = || {
        let mut executor = MotionExecutor::new(movement.start().clone()).unwrap();
        executor
            .enqueue(TimedMovementPrimitive::borrowed(&movement))
            .unwrap();
        executor.start().unwrap();
        let mut positions = vec![executor.snapshot().commanded_position().clone()];
        for index in 1..=2000 {
            let step = executor.tick(Duration::from_millis(1)).unwrap();
            assert_eq!(
                step.snapshot().execution_time(),
                Duration::from_millis(index)
            );
            positions.push(step.snapshot().commanded_position().clone());
        }
        assert_eq!(executor.state(), ExecutionState::Completed);
        positions
    };
    let positions = run();
    assert_eq!(positions, run());
    assert_eq!(positions[0].as_slice(), [0.; 3]);
    assert_eq!(positions[1000].as_slice(), [5., 10., 15.]);
    assert_eq!(positions[2000].as_slice(), [10., 20., 30.]);
}

/**
 * Check exact completion events and intermediate setpoints across short blocks.
 */
#[test]
fn multiple_boundaries_between_ticks() {
    let axes = AxisSpace::builder()
        .linear("slide")
        .linear("fixed")
        .build()
        .unwrap();
    let mut start = axes.position([0., 9.]).unwrap();
    let mut executor = MotionExecutor::new(start.clone()).unwrap();
    for (duration, target) in [(2, 1.), (3, -2.), (10, 8.), (5, 8.), (3, 5.)] {
        let end = axes.position([target, 9.]).unwrap();
        let movement = MotionPlanner::new()
            .plan_linear(start, end.clone(), Duration::from_nanos(duration))
            .unwrap();
        executor
            .enqueue(TimedMovementPrimitive::new(movement))
            .unwrap();
        start = end;
    }
    executor.start().unwrap();
    let mut boundaries = Vec::new();
    for (time, x) in [(10, 3.), (20, 8.), (23, 5.)] {
        let step = executor.tick(Duration::from_nanos(10)).unwrap();
        assert_eq!(step.snapshot().execution_time(), Duration::from_nanos(time));
        assert_eq!(step.snapshot().commanded_position().as_slice(), [x, 9.]);
        for event in step.events() {
            if let ExecutionEvent::PrimitiveCompleted {
                execution_time,
                position,
                ..
            } = event
            {
                assert_eq!(position.as_slice()[1], 9.);
                boundaries.push((execution_time.as_nanos(), position.as_slice()[0]));
            }
        }
    }
    assert_eq!(
        boundaries,
        [(2, 1.), (5, -2.), (15, 8.), (20, 8.), (23, 5.)]
    );
}

/**
 * Check shared endpoints across duration and feed programming.
 */
#[test]
fn mixed_timings_preserve_boundaries() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let positions =
        [[0., 0.], [10., 0.], [10., 20.], [0., 20.]].map(|values| axes.position(values).unwrap());
    let planner = MotionPlanner::new();
    let mut executor = MotionExecutor::new(positions[0].clone()).unwrap();
    for (index, timing) in [
        MotionTiming::FeedRate(FeedRate::millimeters_per_minute(600.).unwrap()),
        MotionTiming::FeedRate(FeedRate::millimeters_per_minute(1200.).unwrap()),
        MotionTiming::Duration(Duration::from_secs(2)),
    ]
    .into_iter()
    .enumerate()
    {
        let movement = planner
            .plan_linear(
                positions[index].clone(),
                positions[index + 1].clone(),
                timing,
            )
            .unwrap();
        executor
            .enqueue(TimedMovementPrimitive::new(movement))
            .unwrap();
    }
    executor.start().unwrap();
    for index in 1..=4000 {
        let step = executor.tick(Duration::from_millis(1)).unwrap();
        assert_eq!(
            step.snapshot().execution_time(),
            Duration::from_millis(index)
        );
        if let Some(endpoint) = match index {
            1000 => Some(1),
            2000 => Some(2),
            4000 => Some(3),
            _ => None,
        } {
            assert_eq!(step.snapshot().commanded_position(), &positions[endpoint]);
            assert!(step.snapshot().commanded_velocity().is_none());
        }
    }
    assert_eq!(executor.state(), ExecutionState::Completed);
}

/**
 * Velocity depends on feed and geometry independently of sampling period.
 */
#[test]
fn feed_programmed_move_uses_planned_duration() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let movement = MotionPlanner::new()
        .plan_linear(
            axes.position([0., 0.]).unwrap(),
            axes.position([12., 16.]).unwrap(),
            FeedRate::millimeters_per_second(10.).unwrap(),
        )
        .unwrap();
    assert_eq!(movement.duration(), Duration::from_secs(2));
    for period in [250, 500] {
        for time in (period..2000).step_by(period as usize) {
            let sample = movement.sample_at(Duration::from_millis(time)).unwrap();
            let velocity = sample.commanded_velocity().unwrap();
            assert_eq!(velocity.axis_velocities(), [Some(6.), Some(8.)]);
            assert_eq!(velocity.path_velocity().unwrap().value(), 10.);
            if time == 1000 {
                assert_eq!(sample.position().as_slice(), [6., 8.]);
            }
        }
    }
    assert_eq!(movement.target().as_slice(), [12., 16.]);
}
