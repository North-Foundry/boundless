use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::TimedMovementPrimitive;
use boundless_standard::TrapezoidalProfileGenerator;

#[derive(Clone, Copy)]
struct AxisLimit {
    velocity: Scalar,
    acceleration: Scalar,
    deceleration: Scalar,
}

/**
 * Compare values with a small absolute and relative allowance.
 */
fn close(actual: Scalar, expected: Scalar) {
    let tolerance = 1e-9 + expected.abs().max(1.0) * 1e-12;
    assert!(
        (actual - expected).abs() <= tolerance,
        "expected {expected}, found {actual}"
    );
}

/**
 * Build a dynamic axis space with the supplied names.
 */
fn space(names: &[&str]) -> AxisSpace {
    let mut builder = AxisSpace::builder();
    for name in names {
        builder = builder.linear(*name);
    }
    builder.build().unwrap()
}

/**
 * Plan a constrained affine movement using independently configured limits.
 */
fn plan(
    space: &AxisSpace,
    start: &[Scalar],
    target: &[Scalar],
    limits: &[AxisLimit],
    feed: Scalar,
) -> TimedMovement {
    let mut builder = AxisKinematicLimits::builder(space.clone());
    for (axis, limit) in space.axes().iter().zip(limits) {
        builder = builder.axis(
            axis.name(),
            AxisKinematicLimit::default()
                .with_velocity(limit.velocity)
                .unwrap()
                .with_acceleration(limit.acceleration)
                .unwrap()
                .with_deceleration(limit.deceleration)
                .unwrap(),
        );
    }
    MotionPlanner::new()
        .plan_linear_constrained(
            space.position(start.to_vec()).unwrap(),
            space.position(target.to_vec()).unwrap(),
            FeedRate::millimeters_per_second(feed).unwrap(),
            &builder.build().unwrap(),
            &TrapezoidalProfileGenerator,
        )
        .unwrap()
}

/**
 * Verify affine position, velocity, and acceleration relationships against the
 * configured per-axis limits throughout the represented movement.
 */
fn verify_affine_progression(
    movement: &TimedMovement,
    start: &Position,
    target: &Position,
    limits: &[AxisLimit],
) {
    let deltas: Vec<Scalar> = start
        .as_slice()
        .iter()
        .zip(target.as_slice())
        .map(|(&start, &target)| target - start)
        .collect();
    let duration = movement.duration();
    let mut previous_progress = 0.0;
    let mut saw_motion = false;
    for step in 0..=2000 {
        let elapsed = duration.mul_f64(step as f64 / 2000.0);
        let profile = movement.profile_sample_at(elapsed).unwrap();
        assert!((0.0..=1.0).contains(&profile.progress()));
        assert!(profile.progress() >= previous_progress - 1e-12);
        previous_progress = profile.progress();

        let position = movement.position_at(elapsed).unwrap();
        for (index, (&coordinate, &delta)) in position.as_slice().iter().zip(&deltas).enumerate() {
            close(
                coordinate,
                start.as_slice()[index] + delta * profile.progress(),
            );
        }

        if let Some(velocity) = profile.velocity() {
            let commanded = movement.commanded_velocity_at(elapsed).unwrap().unwrap();
            for (index, &delta) in deltas.iter().enumerate() {
                let physical = delta * velocity;
                assert!(
                    physical.abs() <= limits[index].velocity + 1e-9,
                    "axis {index} velocity {physical} exceeds {}",
                    limits[index].velocity
                );
                close(commanded.axis_velocities()[index].unwrap(), physical);
                saw_motion |= physical.abs() > 0.0;
            }
        }

        if let Some(acceleration) = profile.acceleration() {
            for (index, &delta) in deltas.iter().enumerate() {
                let physical = delta * acceleration;
                let limit = if acceleration > 0.0 {
                    limits[index].acceleration
                } else if acceleration < 0.0 {
                    limits[index].deceleration
                } else {
                    continue;
                };
                assert!(
                    physical.abs() <= limit + 1e-9,
                    "axis {index} acceleration {physical} exceeds {limit} for normalized {acceleration}"
                );
            }
        }
    }
    assert!(saw_motion);
    assert_eq!(movement.position_at(Duration::ZERO).unwrap(), *start);
    assert_eq!(movement.position_at(duration).unwrap(), *target);
    let initial = movement.profile_sample_at(Duration::ZERO).unwrap();
    assert_eq!(initial.progress(), 0.0);
    assert_eq!(initial.velocity(), Some(0.0));
    let final_sample = movement.profile_sample_at(duration).unwrap();
    assert_eq!(final_sample.progress(), 1.0);
    assert_eq!(final_sample.velocity(), Some(0.0));
}

/**
 * Use the configured two-to-one geometry for the original synchronization case.
 */
fn two_to_one_case() -> (AxisSpace, TimedMovement, Position, Position) {
    let space = space(&["X", "Y"]);
    let start = space.position([0.0, 0.0]).unwrap();
    let target = space.position([100.0, 50.0]).unwrap();
    let length = (100.0_f64 * 100.0 + 50.0 * 50.0).sqrt();
    let movement = plan(
        &space,
        start.as_slice(),
        target.as_slice(),
        &[
            AxisLimit {
                velocity: 100.0,
                acceleration: 1000.0,
                deceleration: 1000.0,
            },
            AxisLimit {
                velocity: 50.0,
                acceleration: 500.0,
                deceleration: 500.0,
            },
        ],
        length,
    );
    (space, movement, start, target)
}

/**
 * Verify deterministic execution, synchronization, and time-dependent diagnostics.
 */
#[test]
fn trapezoidal_execution_keeps_axes_synchronized() {
    let (_, movement, start, target) = two_to_one_case();
    let length = (100.0_f64 * 100.0 + 50.0 * 50.0).sqrt();
    let limits = [
        AxisLimit {
            velocity: 100.0,
            acceleration: 1000.0,
            deceleration: 1000.0,
        },
        AxisLimit {
            velocity: 50.0,
            acceleration: 500.0,
            deceleration: 500.0,
        },
    ];
    verify_affine_progression(&movement, &start, &target, &limits);

    let samples = snapshots(&movement, Duration::from_millis(10));
    assert_eq!(movement.duration().as_nanos(), 1_100_000_000);
    let last = samples.last().unwrap();
    assert_eq!(last.commanded_position().as_slice(), [100.0, 50.0]);
    assert_eq!(last.execution_time().as_nanos(), 1_100_000_000);

    let mut saw_nonzero_velocity = false;
    for sample in &samples {
        let coordinates = sample.commanded_position().as_slice();
        assert!((coordinates[1] - coordinates[0] * 0.5).abs() < 1e-9);
        if let Some(velocity) = sample.commanded_velocity() {
            let axis = velocity.axis_velocities();
            assert!(axis[0].unwrap() <= 100.0 + 1e-9);
            assert!(axis[1].unwrap() <= 50.0 + 1e-9);
            assert!((axis[1].unwrap() - axis[0].unwrap() * 0.5).abs() < 1e-9);
            if let Some(path) = velocity.path_velocity() {
                assert!(path.value() <= length + 1e-9);
            }
            saw_nonzero_velocity |= axis[0].unwrap() > 0.0;
        }
    }
    assert!(saw_nonzero_velocity);
    assert!(samples[0].commanded_velocity().is_none());
}

/**
 * Verify nonzero starts, negative displacement, asymmetric limits, and a
 * stationary axis independently.
 */
#[test]
fn asymmetric_affine_movement_matches_displacements_and_limits() {
    let space = space(&["X", "Y", "Z"]);
    let start = space.position([50.0, -20.0, 5.0]).unwrap();
    let target = space.position([-50.0, 40.0, 5.0]).unwrap();
    let limits = [
        AxisLimit {
            velocity: 80.0,
            acceleration: 1200.0,
            deceleration: 600.0,
        },
        AxisLimit {
            velocity: 40.0,
            acceleration: 300.0,
            deceleration: 900.0,
        },
        AxisLimit {
            velocity: 0.001,
            acceleration: 0.001,
            deceleration: 0.001,
        },
    ];
    let movement = plan(&space, start.as_slice(), target.as_slice(), &limits, 60.0);
    verify_affine_progression(&movement, &start, &target, &limits);

    let samples = snapshots(&movement, Duration::from_millis(5));
    for sample in &samples {
        let coordinates = sample.commanded_position().as_slice();
        assert_eq!(coordinates[2], 5.0);
        let x_progress = (coordinates[0] - 50.0) / -100.0;
        let y_progress = (coordinates[1] + 20.0) / 60.0;
        assert!((x_progress - y_progress).abs() < 1e-9);
        if let Some(velocity) = sample.commanded_velocity() {
            let axis = velocity.axis_velocities();
            let vx = axis[0].unwrap();
            let vy = axis[1].unwrap();
            assert!((vx * 60.0 - vy * -100.0).abs() < 1e-6);
            assert_eq!(axis[2], Some(0.0));
        }
    }
}

/**
 * Use different axes to limit velocity and acceleration independently.
 */
#[test]
fn different_axes_limit_velocity_and_acceleration() {
    let space = space(&["X", "Y"]);
    let start = space.position([0.0, 0.0]).unwrap();
    let target = space.position([100.0, 100.0]).unwrap();
    let limits = [
        AxisLimit {
            velocity: 1000.0,
            acceleration: 100.0,
            deceleration: 100.0,
        },
        AxisLimit {
            velocity: 10.0,
            acceleration: 1000.0,
            deceleration: 200.0,
        },
    ];
    let movement = plan(&space, start.as_slice(), target.as_slice(), &limits, 1000.0);
    verify_affine_progression(&movement, &start, &target, &limits);
    let duration = movement.duration();
    let mut maximum_velocity: Scalar = 0.0;
    for step in 0..=1000 {
        let elapsed = duration.mul_f64(step as f64 / 1000.0);
        maximum_velocity = maximum_velocity.max(
            movement
                .profile_sample_at(elapsed)
                .unwrap()
                .velocity()
                .unwrap(),
        );
    }
    assert!(maximum_velocity <= 0.1 + 1e-9);
}

/**
 * Use separate axes for velocity, acceleration, and deceleration limits.
 */
#[test]
fn velocity_acceleration_and_deceleration_can_have_different_limits() {
    let space = space(&["X", "Y", "Z"]);
    let start = space.position([0.0, 0.0, 0.0]).unwrap();
    let target = space.position([100.0, 100.0, 100.0]).unwrap();
    let limits = [
        AxisLimit {
            velocity: 100.0,
            acceleration: 10_000.0,
            deceleration: 10_000.0,
        },
        AxisLimit {
            velocity: 10_000.0,
            acceleration: 100.0,
            deceleration: 10_000.0,
        },
        AxisLimit {
            velocity: 10_000.0,
            acceleration: 10_000.0,
            deceleration: 100.0,
        },
    ];
    let feed = (3.0_f64 * 100.0 * 100.0).sqrt();
    let movement = plan(&space, start.as_slice(), target.as_slice(), &limits, feed);
    verify_affine_progression(&movement, &start, &target, &limits);
}

/**
 * Verify repeatable traces for non-uniform movements.
 */
#[test]
fn profiled_execution_is_repeatable() {
    let run = || {
        let (_, movement, _, _) = two_to_one_case();
        snapshots(&movement, Duration::from_millis(10))
    };
    assert_eq!(run(), run());
}

/**
 * Compare owned executor snapshots from an initial position through completion.
 */
fn snapshots(movement: &TimedMovement, period: Duration) -> Vec<ExecutionSnapshot> {
    let mut executor = MotionExecutor::new(movement.start().clone()).unwrap();
    executor
        .enqueue(TimedMovementPrimitive::borrowed(movement))
        .unwrap();
    executor.start().unwrap();
    let mut samples = vec![executor.snapshot()];
    for _ in 0..movement.duration().as_nanos().div_ceil(period.as_nanos()) {
        samples.push(executor.tick(period).unwrap().snapshot().clone());
    }
    assert_eq!(executor.state(), ExecutionState::Completed);
    samples
}
