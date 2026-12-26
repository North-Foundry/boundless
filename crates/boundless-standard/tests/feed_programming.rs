use std::time::Duration;

use boundless_sdk::prelude::*;

/**
 * Check programmed timing, path length and analytical velocity.
 */
#[test]
fn feed_programming_records_planning_and_velocity_metadata() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let movement = MotionPlanner::new()
        .plan_linear(
            axes.position([0.0, 0.0]).unwrap(),
            axes.position([3.0, 4.0]).unwrap(),
            FeedRate::millimeters_per_minute(600.0).unwrap(),
        )
        .unwrap();
    assert_eq!(
        movement.timing(),
        MotionTiming::FeedRate(FeedRate::millimeters_per_minute(600.0).unwrap())
    );
    assert_eq!(movement.duration().as_nanos(), 500_000_000);
    assert_eq!(movement.path_length().unwrap().value(), 5.0);
    assert_eq!(
        movement
            .commanded_velocity()
            .unwrap()
            .path_velocity()
            .unwrap()
            .value(),
        10.0
    );
    let first_motion_sample = movement.sample_at(Duration::from_millis(100)).unwrap();
    assert_eq!(
        first_motion_sample
            .commanded_velocity()
            .unwrap()
            .axis_velocities(),
        &[Some(6.0), Some(8.0)]
    );
}
struct CustomPath(AxisSpace);

impl Path for CustomPath {
    /**
     * Return the fixed axis space for the custom test geometry.
     */
    fn axis_space(&self) -> &AxisSpace {
        &self.0
    }

    /**
     * Interpolate the custom path coordinates for the supplied progress.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        validate_path_sample(&self.0, progress, output)?;
        output.copy_from_slice(&[progress * 10.0]);
        Ok(())
    }
}

/**
 * Check custom geometry without inferring an analytical velocity.
 */
#[test]
fn custom_geometry_has_no_commanded_velocity() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let movement = TimedMovement::new(CustomPath(axes), Duration::from_millis(2)).unwrap();
    for index in 0..=2 {
        let sample = movement.sample_at(Duration::from_millis(index)).unwrap();
        assert_eq!(sample.position().as_slice(), [index as Scalar * 5.0]);
        assert!(sample.commanded_velocity().is_none());
    }
}
