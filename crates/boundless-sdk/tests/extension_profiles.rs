use std::time::Duration;

use boundless_sdk::prelude::*;

/**
 * A cubic smoothstep profile implemented using only the public SDK.
 */
struct ExternalProfile {
    duration: Duration,
}

impl MotionProfile for ExternalProfile {
    /**
     * Return the conservatively rounded duration.
     */
    fn duration(&self) -> Duration {
        self.duration
    }

    /**
     * Sample smoothstep progression with consistent derivatives.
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
 * A generator implemented using only the public SDK.
 */
struct ExternalGenerator;

impl MotionProfileGenerator for ExternalGenerator {
    /**
     * Build a smoothstep profile whose duration respects the constraints.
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
        Ok(Box::new(ExternalProfile {
            duration: Duration::from_nanos(nanos as u64),
        }))
    }
}

/**
 * Compose geometry with an external profile through the SDK.
 */
#[test]
fn composes_an_external_profile() {
    let axes = AxisSpace::builder().linear("slide").build().unwrap();
    let path =
        LinearPath::new(axes.position([0.0]).unwrap(), axes.position([8.0]).unwrap()).unwrap();
    let movement = TimedMovement::with_profile(
        path,
        ExternalProfile {
            duration: Duration::from_secs(2),
        },
    )
    .unwrap();
    assert_eq!(
        movement
            .position_at(Duration::from_secs(1))
            .unwrap()
            .as_slice(),
        [4.0]
    );
    assert_eq!(
        movement
            .commanded_velocity_at(Duration::from_secs(1))
            .unwrap()
            .unwrap()
            .axis_velocities(),
        [Some(6.0)]
    );
    assert_eq!(
        movement
            .commanded_velocity_at(Duration::ZERO)
            .unwrap()
            .unwrap()
            .axis_velocities(),
        [Some(0.0)]
    );
    assert_eq!(
        movement
            .commanded_velocity_at(movement.duration())
            .unwrap()
            .unwrap()
            .axis_velocities(),
        [Some(0.0)]
    );
}

/**
 * Resolve constraints and supply an external generator to the planner.
 */
#[test]
fn plans_with_an_external_generator() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let limits = AxisKinematicLimits::builder(axes.clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_velocity(40.0)
                .unwrap()
                .with_acceleration(400.0)
                .unwrap()
                .with_deceleration(400.0)
                .unwrap(),
        )
        .build()
        .unwrap();
    let start = axes.position([0.0, 0.0]).unwrap();
    let target = axes.position([40.0, 20.0]).unwrap();
    let movement = MotionPlanner::new()
        .plan_linear_constrained(
            start,
            target.clone(),
            FeedRate::millimeters_per_second(10.0).unwrap(),
            &limits,
            &ExternalGenerator,
        )
        .unwrap();
    let length = (40.0_f64 * 40.0 + 20.0 * 20.0).sqrt();
    let velocity = 10.0 / length;
    let expected = 1.5 / velocity;
    assert!((movement.duration().as_secs_f64() - expected).abs() < 1e-9);
    assert_eq!(movement.position_at(movement.duration()).unwrap(), target);
    assert_eq!(
        movement
            .commanded_velocity_at(Duration::ZERO)
            .unwrap()
            .unwrap()
            .axis_velocities(),
        [Some(0.0), Some(0.0)]
    );
    let mut maximum_velocity: Scalar = 0.0;
    for step in 0..=1000 {
        let elapsed = movement.duration().mul_f64(step as f64 / 1000.0);
        let profile = movement.profile_sample_at(elapsed).unwrap();
        maximum_velocity = maximum_velocity.max(profile.velocity().unwrap());
        if let Some(acceleration) = profile.acceleration() {
            assert!(acceleration.abs() <= 10.0 + 1e-9);
        }
    }
    assert!(maximum_velocity <= velocity + 1e-9);
}
