#![cfg(feature = "simulation")]

use std::time::Duration;

use boundless_sdk::prelude::*;

/**
 * Verify planned feed timing and analytical velocity reach simulation traces.
 */
#[test]
fn feed_programming_records_planning_and_velocity_metadata() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let mut simulation = Simulation::builder()
        .axis_space(axes)
        .initial_position([0.0, 0.0])
        .cycle_time(Duration::from_millis(100))
        .build()
        .unwrap();
    simulation
        .move_linear([3.0, 4.0], FeedRate::millimeters_per_minute(600.0).unwrap())
        .unwrap();

    let trace = simulation.run().unwrap();
    let movement = &trace.metadata().movements()[0];
    assert_eq!(
        movement.timing(),
        MotionTiming::FeedRate(FeedRate::millimeters_per_minute(600.0).unwrap())
    );
    assert_eq!(movement.duration_ns(), 500_000_000);
    assert_eq!(movement.path_length().unwrap().value(), 5.0);
    assert_eq!(movement.path_velocity().unwrap().value(), 10.0);
    assert_eq!(movement.start_time_ns(), 0);
    assert_eq!(movement.end_time_ns(), 500_000_000);

    let first_motion_sample = &trace.samples()[1];
    assert_eq!(
        first_motion_sample
            .commanded_velocity()
            .unwrap()
            .axis_velocities(),
        &[Some(6.0), Some(8.0)]
    );
}
