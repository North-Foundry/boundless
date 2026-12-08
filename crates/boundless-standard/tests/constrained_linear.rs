use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::{LinearMovement, TrapezoidalProfileGenerator};

/**
 * Build the two-axis linear space used by the constrained primitive cases.
 */
fn axes() -> AxisSpace {
    AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap()
}

/**
 * Configure equal normalized limits for proportional axes.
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
 * Execute a constrained feed-fed move and verify coordination and limits.
 */
#[test]
fn constrained_linear_movement_respects_axis_limits() {
    let space = axes();
    let start = space.position([0.0, 0.0]).unwrap();
    let feed = FeedRate::millimeters_per_second(111.803_398_874_989_48).unwrap();
    let mut executor = MotionExecutor::new(start).unwrap();
    executor
        .enqueue(
            LinearMovement::builder()
                .axis("X", 100.0)
                .axis("Y", 50.0)
                .timing(feed)
                .kinematic_limits(limits(&space))
                .profile_generator(TrapezoidalProfileGenerator)
                .build()
                .unwrap(),
        )
        .unwrap();
    executor.start().unwrap();

    let middle = executor.tick(Duration::from_millis(550)).unwrap();
    let position = middle.snapshot().commanded_position().as_slice();
    assert!((position[0] - 50.0).abs() < 1e-6);
    assert!((position[1] - 25.0).abs() < 1e-6);
    let velocity = middle.snapshot().commanded_velocity().unwrap();
    assert!(velocity.axis_velocities()[0].unwrap() <= 100.0 + 1e-9);
    assert!(velocity.axis_velocities()[1].unwrap() <= 50.0 + 1e-9);
    assert!((velocity.axis_velocities()[0].unwrap() - 100.0).abs() < 1e-6);
    assert!((velocity.axis_velocities()[1].unwrap() - 50.0).abs() < 1e-6);

    let complete = executor.tick(Duration::from_secs(2)).unwrap();
    assert_eq!(
        complete.snapshot().commanded_position().as_slice(),
        [100.0, 50.0]
    );
}

/**
 * Reject incomplete constrained configuration and explicit durations.
 */
#[test]
fn constrained_configuration_requires_both_parts_and_a_feed() {
    let space = axes();
    let error = LinearMovement::builder()
        .axis("X", 100.0)
        .timing(FeedRate::millimeters_per_second(10.0).unwrap())
        .kinematic_limits(limits(&space))
        .build()
        .err()
        .unwrap();
    assert_eq!(
        error.diagnostic().code.as_str(),
        "boundless.motion.primitive.incomplete_constraints"
    );
    let error = LinearMovement::builder()
        .axis("X", 100.0)
        .timing(Duration::from_secs(1))
        .kinematic_limits(limits(&space))
        .profile_generator(TrapezoidalProfileGenerator)
        .build()
        .err()
        .unwrap();
    assert_eq!(
        error.diagnostic().code.as_str(),
        "boundless.motion.primitive.constrained_duration"
    );
}

/**
 * Reject a finite jerk constraint through the standard generator.
 */
#[test]
fn constrained_linear_movement_rejects_finite_jerk() {
    let space = axes();
    let limits = AxisKinematicLimits::builder(space.clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_velocity(100.0)
                .unwrap()
                .with_acceleration(1000.0)
                .unwrap()
                .with_deceleration(1000.0)
                .unwrap()
                .with_jerk(5000.0)
                .unwrap(),
        )
        .build()
        .unwrap();
    let mut executor = MotionExecutor::new(space.position([0.0, 0.0]).unwrap()).unwrap();
    executor
        .enqueue(
            LinearMovement::builder()
                .axis("X", 100.0)
                .timing(FeedRate::millimeters_per_second(10.0).unwrap())
                .kinematic_limits(limits)
                .profile_generator(TrapezoidalProfileGenerator)
                .build()
                .unwrap(),
        )
        .unwrap();
    executor.start().unwrap();
    let error = executor.tick(Duration::from_secs(1)).unwrap_err();
    assert!(matches!(
        error
            .fault()
            .unwrap()
            .cause()
            .unwrap()
            .downcast_ref::<PlanningError>(),
        Some(PlanningError::Profile(
            ProfileError::UnsupportedConstraint {
                parameter: "max_jerk"
            }
        ))
    ));
}

/**
 * A custom uniform profile supplied by a consumer of the public SDK.
 */
struct ConsumerProfile {
    duration: Duration,
}

impl MotionProfile for ConsumerProfile {
    /**
     * Return the requested duration.
     */
    fn duration(&self) -> Duration {
        self.duration
    }

    /**
     * Sample uniform progress through the public contract.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        if elapsed > self.duration {
            return Err(ProfileError::ElapsedOutOfRange {
                elapsed,
                duration: self.duration,
            });
        }
        let progress = if elapsed.is_zero() {
            0.0
        } else if elapsed == self.duration {
            1.0
        } else {
            elapsed.as_secs_f64() / self.duration.as_secs_f64()
        };
        Ok(ProfileSample::new(
            progress,
            Some(1.0),
            Some(0.0),
            Some(0.0),
        ))
    }
}

/**
 * A consumer generator accepted by the standard primitive.
 */
struct ConsumerGenerator;

impl MotionProfileGenerator for ConsumerGenerator {
    /**
     * Build a ten-second movement ignoring the constraints for this test.
     */
    fn generate(&self, _: &ProgressConstraints) -> Result<Box<dyn MotionProfile>, ProfileError> {
        Ok(Box::new(ConsumerProfile {
            duration: Duration::from_secs(10),
        }))
    }
}

/**
 * Allow application generator implementations through the standard primitive.
 */
#[test]
fn custom_generator_integrates_with_the_standard_primitive() {
    let space = axes();
    let mut executor = MotionExecutor::new(space.position([0.0, 0.0]).unwrap()).unwrap();
    executor
        .enqueue(
            LinearMovement::builder()
                .axis("X", 100.0)
                .timing(FeedRate::millimeters_per_second(10.0).unwrap())
                .kinematic_limits(limits(&space))
                .profile_generator(ConsumerGenerator)
                .build()
                .unwrap(),
        )
        .unwrap();
    executor.start().unwrap();
    let middle = executor.tick(Duration::from_secs(5)).unwrap();
    assert_eq!(
        middle.snapshot().commanded_position().as_slice(),
        [50.0, 0.0]
    );
    assert_eq!(middle.snapshot().primitive_progress(), Some(0.5));
}
