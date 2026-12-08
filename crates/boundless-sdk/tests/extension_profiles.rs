use std::time::Duration;

use boundless_sdk::prelude::*;

/**
 * A profile implemented using only the public SDK.
 */
struct ExternalProfile {
    duration: Duration,
}

impl MotionProfile for ExternalProfile {
    /**
     * Return the requested duration.
     */
    fn duration(&self) -> Duration {
        self.duration
    }

    /**
     * Sample smooth-step-like quadratic progression.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        if elapsed > self.duration {
            return Err(ProfileError::ElapsedOutOfRange {
                elapsed,
                duration: self.duration,
            });
        }
        let time = elapsed.as_secs_f64();
        let total = self.duration.as_secs_f64();
        let progress = time / total;
        Ok(ProfileSample::new(
            progress,
            Some(total.recip()),
            Some(0.0),
            Some(0.0),
        ))
    }

    /**
     * Declare uniform progression for this example.
     */
    fn has_uniform_progress(&self) -> bool {
        true
    }
}

/**
 * A generator implemented using only the public SDK.
 */
struct ExternalGenerator;

impl MotionProfileGenerator for ExternalGenerator {
    /**
     * Build a uniform profile whose peak velocity honors the supplied limit.
     */
    fn generate(
        &self,
        constraints: &ProgressConstraints,
    ) -> Result<Box<dyn MotionProfile>, ProfileError> {
        let velocity = constraints
            .max_velocity()
            .ok_or(ProfileError::InsufficientConstraint {
                parameter: "max_velocity",
            })?;
        Ok(Box::new(ExternalProfile {
            duration: Duration::from_secs_f64(velocity.recip()),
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
        [Some(4.0)]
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
    let movement = MotionPlanner::new()
        .plan_linear_constrained(
            axes.position([0.0, 0.0]).unwrap(),
            axes.position([40.0, 20.0]).unwrap(),
            FeedRate::millimeters_per_second(10.0).unwrap(),
            &limits,
            &ExternalGenerator,
        )
        .unwrap();
    let duration = movement.duration();
    assert!((duration.as_secs_f64() - (40.0_f64 * 40.0 + 20.0 * 20.0).sqrt() / 10.0).abs() < 1e-9);
    assert_eq!(
        movement.position_at(duration).unwrap().as_slice(),
        [40.0, 20.0]
    );
}
