use std::{cell::RefCell, time::Duration};

use boundless_core::*;

/**
 * A cubic smoothstep profile with consistent analytical derivatives.
 */
struct SmoothstepTestProfile {
    duration: Duration,
}

impl MotionProfile for SmoothstepTestProfile {
    /**
     * Return the conservatively rounded duration.
     */
    fn duration(&self) -> Duration {
        self.duration
    }

    /**
     * Evaluate smoothstep progression and its derivatives.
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
 * Record the constraints and optionally reject generation.
 */
struct RecordingGenerator {
    constraints: RefCell<Option<ProgressConstraints>>,
    error: Option<ProfileError>,
}

impl RecordingGenerator {
    /**
     * Create a generator that returns a profile honoring the velocity limit.
     */
    fn new() -> Self {
        Self {
            constraints: RefCell::new(None),
            error: None,
        }
    }

    /**
     * Create a generator that reports the supplied structured error.
     */
    fn failing(error: ProfileError) -> Self {
        Self {
            constraints: RefCell::new(None),
            error: Some(error),
        }
    }
}

impl MotionProfileGenerator for RecordingGenerator {
    /**
     * Record the constraints and build a unit movement at the velocity limit.
     */
    fn generate(
        &self,
        constraints: &ProgressConstraints,
    ) -> Result<Box<dyn MotionProfile>, ProfileError> {
        if let Some(error) = &self.error {
            return Err(error.clone());
        }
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
        *self.constraints.borrow_mut() = Some(*constraints);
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
        Ok(Box::new(SmoothstepTestProfile {
            duration: Duration::from_nanos(nanos as u64),
        }))
    }
}

/**
 * Build the two-axis space used by planner cases.
 */
fn axes() -> AxisSpace {
    AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap()
}

/**
 * Combine a requested feed upper bound with the projected axis velocity.
 */
#[test]
fn requested_feed_and_axis_velocity_are_combined() {
    let space = axes();
    let limits = AxisKinematicLimits::builder(space.clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_velocity(50.0)
                .unwrap()
                .with_acceleration(500.0)
                .unwrap()
                .with_deceleration(500.0)
                .unwrap(),
        )
        .build()
        .unwrap();
    let start = space.position([0.0, 0.0]).unwrap();
    let target = space.position([100.0, 0.0]).unwrap();

    let generator = RecordingGenerator::new();
    let movement = MotionPlanner::new()
        .plan_linear_constrained(
            start.clone(),
            target.clone(),
            FeedRate::millimeters_per_second(100.0).unwrap(),
            &limits,
            &generator,
        )
        .unwrap();
    let constraints = generator.constraints.borrow().unwrap();
    assert_eq!(constraints.max_velocity(), Some(0.5));
    assert_eq!(constraints.max_acceleration(), Some(5.0));
    assert_eq!(movement.duration(), Duration::from_secs(3));
    assert_eq!(movement.path_length().unwrap().value(), 100.0);
    assert_eq!(
        movement.timing(),
        MotionTiming::FeedRate(FeedRate::millimeters_per_second(100.0).unwrap())
    );

    let feed_limited = MotionPlanner::new()
        .plan_linear_constrained(
            start,
            target,
            FeedRate::millimeters_per_second(20.0).unwrap(),
            &limits,
            &generator,
        )
        .unwrap();
    assert_eq!(
        generator.constraints.borrow().unwrap().max_velocity(),
        Some(0.2)
    );
    assert_eq!(feed_limited.duration(), Duration::from_millis(7500));
}

/**
 * Pass independently limiting axis derivatives to the generator.
 */
#[test]
fn projected_axis_constraints_reach_the_generator() {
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
        .unwrap();
    let generator = RecordingGenerator::new();
    MotionPlanner::new()
        .plan_linear_constrained(
            space.position([0.0, 0.0]).unwrap(),
            space.position([100.0, 10.0]).unwrap(),
            FeedRate::millimeters_per_second(1000.0).unwrap(),
            &limits,
            &generator,
        )
        .unwrap();
    let constraints = generator.constraints.borrow().unwrap();
    assert_eq!(constraints.max_velocity(), Some(1.0));
    assert_eq!(constraints.max_acceleration(), Some(10.0));
    assert_eq!(constraints.max_deceleration(), Some(10.0));
}

/**
 * Preserve the existing unconstrained planning behavior.
 */
#[test]
fn unconstrained_planning_is_unchanged() {
    let space = axes();
    let movement = MotionPlanner::new()
        .plan_linear(
            space.position([0.0, 0.0]).unwrap(),
            space.position([8.0, 4.0]).unwrap(),
            Duration::from_secs(2),
        )
        .unwrap();
    assert!(movement.has_uniform_progress());
    assert!(movement.commanded_velocity().is_some());
    assert_eq!(movement.duration(), Duration::from_secs(2));
    assert_eq!(
        movement
            .position_at(Duration::from_secs(1))
            .unwrap()
            .as_slice(),
        [4.0, 2.0]
    );
}

/**
 * Preserve structured generator failures in planning errors.
 */
#[test]
fn generator_errors_are_preserved() {
    let space = axes();
    let limits = AxisKinematicLimits::builder(space.clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_velocity(100.0)
                .unwrap()
                .with_acceleration(100.0)
                .unwrap()
                .with_deceleration(100.0)
                .unwrap(),
        )
        .build()
        .unwrap();
    let generator = RecordingGenerator::failing(ProfileError::UnsupportedConstraint {
        parameter: "max_jerk",
    });
    let error = MotionPlanner::new()
        .plan_linear_constrained(
            space.position([0.0, 0.0]).unwrap(),
            space.position([100.0, 0.0]).unwrap(),
            FeedRate::millimeters_per_second(10.0).unwrap(),
            &limits,
            &generator,
        )
        .err()
        .unwrap();
    assert!(matches!(
        error,
        PlanningError::Profile(ProfileError::UnsupportedConstraint {
            parameter: "max_jerk"
        })
    ));
}

/**
 * Reject incompatible limit spaces and zero-length constrained movement.
 */
#[test]
fn rejects_invalid_constrained_planning_requests() {
    let space = axes();
    let limits = AxisKinematicLimits::builder(space.clone())
        .axis(
            "X",
            AxisKinematicLimit::default().with_velocity(100.0).unwrap(),
        )
        .build()
        .unwrap();
    let generator = RecordingGenerator::new();
    let start = space.position([0.0, 0.0]).unwrap();
    assert!(matches!(
        MotionPlanner::new().plan_linear_constrained(
            start.clone(),
            start.clone(),
            FeedRate::millimeters_per_second(10.0).unwrap(),
            &limits,
            &generator,
        ),
        Err(PlanningError::ZeroLength)
    ));

    let other = AxisSpace::builder().linear("W").build().unwrap();
    assert!(matches!(
        MotionPlanner::new().plan_linear_constrained(
            start,
            other.position([10.0]).unwrap(),
            FeedRate::millimeters_per_second(10.0).unwrap(),
            &limits,
            &generator,
        ),
        Err(PlanningError::Geometry(MotionError::IncompatibleAxisSpace))
    ));

    let mixed = AxisSpace::builder()
        .linear("X")
        .rotary("A")
        .build()
        .unwrap();
    let mixed_limits = AxisKinematicLimits::builder(mixed.clone())
        .axis(
            "X",
            AxisKinematicLimit::default().with_velocity(100.0).unwrap(),
        )
        .build()
        .unwrap();
    assert!(matches!(
        MotionPlanner::new().plan_linear_constrained(
            mixed.position([0.0, 0.0]).unwrap(),
            mixed.position([100.0, 90.0]).unwrap(),
            FeedRate::millimeters_per_second(10.0).unwrap(),
            &mixed_limits,
            &generator,
        ),
        Err(PlanningError::Metric(MetricError::UnsupportedAxisSpace))
    ));
}
