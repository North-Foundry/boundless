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
 * A cubic smoothstep profile with consistent analytical derivatives.
 */
struct SmoothstepProfile {
    duration: Duration,
}

impl MotionProfile for SmoothstepProfile {
    /**
     * Return the conservatively rounded duration.
     */
    fn duration(&self) -> Duration {
        self.duration
    }

    /**
     * Evaluate smoothstep progression and its first three derivatives.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        if elapsed > self.duration {
            return Err(ProfileError::ElapsedOutOfRange {
                elapsed,
                duration: self.duration,
            });
        }
        let total = self.duration.as_secs_f64();
        let ratio = elapsed.as_secs_f64() / total;
        let progress = 3.0 * ratio * ratio - 2.0 * ratio * ratio * ratio;
        let velocity = (6.0 * ratio - 6.0 * ratio * ratio) / total;
        let acceleration = (6.0 - 12.0 * ratio) / (total * total);
        let jerk = if elapsed.is_zero() || elapsed == self.duration {
            None
        } else {
            Some(-12.0 / (total * total * total))
        };
        Ok(ProfileSample::new(
            progress,
            Some(velocity),
            Some(acceleration),
            jerk,
        ))
    }
}

/**
 * A consumer generator that respects the normalized constraints it receives.
 */
struct ConsumerGenerator;

impl MotionProfileGenerator for ConsumerGenerator {
    /**
     * Build a smoothstep profile whose duration respects every constraint.
     */
    fn generate(
        &self,
        constraints: &ProgressConstraints,
    ) -> Result<Box<dyn MotionProfile>, ProfileError> {
        if constraints.max_jerk().is_some() {
            return Err(ProfileError::UnsupportedConstraint {
                parameter: "max_jerk",
            });
        }
        let velocity = constraints
            .max_velocity()
            .ok_or(ProfileError::InsufficientConstraint {
                parameter: "max_velocity",
            })?;
        let acceleration =
            constraints
                .max_acceleration()
                .ok_or(ProfileError::InsufficientConstraint {
                    parameter: "max_acceleration",
                })?;
        let deceleration =
            constraints
                .max_deceleration()
                .ok_or(ProfileError::InsufficientConstraint {
                    parameter: "max_deceleration",
                })?;
        let seconds = (1.5 / velocity)
            .max((6.0 / acceleration).sqrt())
            .max((6.0 / deceleration).sqrt());
        if !seconds.is_finite() || seconds <= 0.0 {
            return Err(ProfileError::NumericalFailure {
                operation: "smoothstep duration",
            });
        }
        let nanos = (seconds * 1e9).ceil();
        if !nanos.is_finite() || nanos < 1.0 || nanos >= 18_446_744_073_709_551_616.0 {
            return Err(ProfileError::UnrepresentableDuration);
        }
        Ok(Box::new(SmoothstepProfile {
            duration: Duration::from_nanos(nanos as u64),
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
    let ratio = 1.0 / 3.0;
    let progress = 3.0 * ratio * ratio - 2.0 * ratio * ratio * ratio;
    let velocity = (6.0 * ratio - 6.0 * ratio * ratio) / 15.0;
    assert!((middle.snapshot().commanded_position().as_slice()[0] - 100.0 * progress).abs() < 1e-9);
    assert!((middle.snapshot().primitive_progress().unwrap() - progress).abs() < 1e-12);
    let commanded = middle.snapshot().commanded_velocity().unwrap();
    assert!(commanded.axis_velocities()[0].unwrap() <= 10.0 + 1e-9);
    assert!((commanded.axis_velocities()[0].unwrap() - 100.0 * velocity).abs() < 1e-9);

    let complete = executor.tick(Duration::from_secs(20)).unwrap();
    assert_eq!(
        complete.snapshot().commanded_position().as_slice(),
        [100.0, 0.0]
    );
}

/**
 * Verify the custom smoothstep fixture honors velocity and acceleration
 * constraints and rejects unsupported jerk.
 */
#[test]
fn custom_generator_fixture_is_mathematically_consistent() {
    let constraints = ProgressConstraints::new(Some(0.1), Some(10.0), Some(10.0), None).unwrap();
    let profile = ConsumerGenerator.generate(&constraints).unwrap();
    assert_eq!(profile.duration(), Duration::from_secs(15));
    assert_eq!(profile.sample(Duration::ZERO).unwrap().progress(), 0.0);
    assert_eq!(
        profile.sample(Duration::ZERO).unwrap().velocity(),
        Some(0.0)
    );
    assert_eq!(profile.sample(profile.duration()).unwrap().progress(), 1.0);
    assert_eq!(
        profile.sample(profile.duration()).unwrap().velocity(),
        Some(0.0)
    );
    let mut previous = 0.0;
    for step in 0..=2000 {
        let elapsed = profile.duration().mul_f64(step as f64 / 2000.0);
        let sample = profile.sample(elapsed).unwrap();
        assert!(sample.progress() >= previous - 1e-12);
        assert!((0.0..=1.0).contains(&sample.progress()));
        previous = sample.progress();
        assert!(sample.velocity().unwrap() <= 0.1 + 1e-12);
        if let Some(acceleration) = sample.acceleration() {
            assert!(acceleration <= 10.0 + 1e-9);
            assert!(-acceleration <= 10.0 + 1e-9);
        }
    }
    let unsupported =
        ProgressConstraints::new(Some(0.1), Some(10.0), Some(10.0), Some(1.0)).unwrap();
    assert_eq!(
        ConsumerGenerator.generate(&unsupported).err(),
        Some(ProfileError::UnsupportedConstraint {
            parameter: "max_jerk"
        })
    );
}
