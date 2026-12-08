use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_sim::Simulation;
use boundless_standard::TrapezoidalProfileGenerator;

/**
 * Build proportional X and Y axes with equal normalized limits.
 */
fn space() -> AxisSpace {
    AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap()
}

/**
 * Configure per-axis limits matching the required two-to-one geometry.
 */
fn limits(space: &AxisSpace) -> AxisKinematicLimits {
    AxisKinematicLimits::builder(space.clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_velocity(100.0)
                .unwrap()
                .with_acceleration(1000.0)
                .unwrap()
                .with_deceleration(1000.0)
                .unwrap(),
        )
        .axis(
            "Y",
            AxisKinematicLimit::default()
                .with_velocity(50.0)
                .unwrap()
                .with_acceleration(500.0)
                .unwrap()
                .with_deceleration(500.0)
                .unwrap(),
        )
        .build()
        .unwrap()
}

/**
 * Verify deterministic simulation, synchronization, and time-dependent diagnostics.
 */
#[test]
fn trapezoidal_simulation_keeps_axes_synchronized() {
    let space = space();
    let start = space.position([0.0, 0.0]).unwrap();
    let target = space.position([100.0, 50.0]).unwrap();
    let length = (100.0_f64 * 100.0 + 50.0 * 50.0).sqrt();
    let feed = FeedRate::millimeters_per_second(length).unwrap();
    let movement = MotionPlanner::new()
        .plan_linear_constrained(
            start.clone(),
            target.clone(),
            feed,
            &limits(&space),
            &TrapezoidalProfileGenerator,
        )
        .unwrap();

    assert_eq!(
        movement
            .commanded_velocity_at(Duration::ZERO)
            .unwrap()
            .unwrap()
            .axis_velocities(),
        [Some(0.0), Some(0.0)]
    );
    assert_eq!(
        movement
            .commanded_velocity_at(movement.duration())
            .unwrap()
            .unwrap()
            .axis_velocities(),
        [Some(0.0), Some(0.0)]
    );

    let duration = movement.duration();
    let mut previous_progress = 0.0;
    for step in 0..=1100 {
        let elapsed = duration.mul_f64(step as f64 / 1100.0);
        let position = movement.position_at(elapsed).unwrap();
        let coordinates = position.as_slice();
        assert!((coordinates[1] - coordinates[0] * 0.5).abs() < 1e-9);
        let sample = movement.profile_sample_at(elapsed).unwrap();
        let velocity = sample.velocity().unwrap();
        assert!(velocity <= 1.0 + 1e-12);
        assert!(sample.progress() >= previous_progress - 1e-12);
        previous_progress = sample.progress();
        if let Some(acceleration) = sample.acceleration() {
            assert!((coordinates[0] * acceleration).abs() <= 1000.0 + 1e-9);
            assert!((coordinates[1] * acceleration).abs() <= 500.0 + 1e-9);
        }
        if let Some(commanded) = movement.commanded_velocity_at(elapsed).unwrap() {
            let axis = commanded.axis_velocities();
            assert!(axis[0].unwrap() <= 100.0 + 1e-9);
            assert!(axis[1].unwrap() <= 50.0 + 1e-9);
            assert!((axis[1].unwrap() - axis[0].unwrap() * 0.5).abs() < 1e-9);
            if let Some(path) = commanded.path_velocity() {
                assert!(path.value() <= length + 1e-9);
            }
        }
    }
    assert_eq!(movement.position_at(duration).unwrap(), target);

    let mut simulation = Simulation::builder()
        .axis_space(space)
        .initial_position([0.0, 0.0])
        .cycle_time(Duration::from_millis(10))
        .build()
        .unwrap();
    simulation.append(movement).unwrap();
    let trace = simulation.run().unwrap();
    assert_eq!(trace.metadata().duration_ns(), 1_100_000_000);
    let last = trace.samples().last().unwrap();
    assert_eq!(last.coordinates(), [100.0, 50.0]);
    assert_eq!(last.time_ns(), 1_100_000_000);

    let mut saw_nonzero_velocity = false;
    for sample in trace.samples() {
        let coordinates = sample.coordinates();
        assert!((coordinates[1] - coordinates[0] * 0.5).abs() < 1e-9);
        if let Some(velocity) = sample.commanded_velocity() {
            let axis = velocity.axis_velocities();
            assert!(axis[0].unwrap() <= 100.0 + 1e-9);
            assert!(axis[1].unwrap() <= 50.0 + 1e-9);
            assert!((axis[1].unwrap() - axis[0].unwrap() * 0.5).abs() < 1e-9);
            saw_nonzero_velocity |= axis[0].unwrap() > 0.0;
        }
    }
    assert!(saw_nonzero_velocity);
    assert!(trace.samples()[0].commanded_velocity().is_none());
}

/**
 * Verify repeatable traces for non-uniform movements.
 */
#[test]
fn profiled_simulation_is_repeatable() {
    let space = space();
    let run = || {
        let movement = MotionPlanner::new()
            .plan_linear_constrained(
                space.position([0.0, 0.0]).unwrap(),
                space.position([100.0, 50.0]).unwrap(),
                FeedRate::millimeters_per_second(100.0).unwrap(),
                &limits(&space),
                &TrapezoidalProfileGenerator,
            )
            .unwrap();
        let mut simulation = Simulation::builder()
            .axis_space(space.clone())
            .initial_position([0.0, 0.0])
            .cycle_time(Duration::from_millis(10))
            .build()
            .unwrap();
        simulation.append(movement).unwrap();
        simulation.run().unwrap()
    };
    assert_eq!(run(), run());
}
