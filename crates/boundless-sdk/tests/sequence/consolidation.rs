use std::time::Duration;

use boundless_sdk::prelude::*;

use super::{HermiteLaw, sequence_fixture};

/**
 * Select a bounded shared physical speed at every boundary for the cubic law.
 */
struct CubicBoundaryStrategy;

impl LookAheadStrategy for CubicBoundaryStrategy {
    /**
     * Keep each internal junction at or below the cubic law's demonstrated
     * physical reachability while preserving caller-required endpoint speeds.
     */
    fn plan(
        &self,
        _segments: &[PlanningSegment],
        caps: &[Scalar],
        _law: &dyn MotionLaw,
    ) -> Result<Vec<Scalar>, PlanningError> {
        Ok(caps.iter().map(|cap| cap.min(0.5)).collect())
    }
}

/**
 * Verify external cubic profiles can plan explicit open boundary fragments.
 */
#[test]
fn external_cubic_law_preserves_explicit_fragment_boundary_velocities() {
    let (blocks, limits) = sequence_fixture();
    let law = HermiteLaw {
        mismatch_derivative: false,
    };
    let fragment = MotionPlanner::new()
        .plan_sequence_with_boundaries(
            &blocks,
            &limits,
            &law,
            &CubicBoundaryStrategy,
            MotionBoundary::velocity(0.5),
            MotionBoundary::velocity(0.5),
        )
        .unwrap();

    assert_eq!(fragment.boundary_velocities(), &[0.5, 0.5, 0.5]);
    assert_eq!(
        fragment.boundaries(),
        (MotionBoundary::velocity(0.5), MotionBoundary::velocity(0.5))
    );
    assert_eq!(
        fragment
            .sample_at(Duration::ZERO)
            .unwrap()
            .commanded_velocity()
            .unwrap()
            .axis_velocities(),
        &[Some(0.5)]
    );
    assert_eq!(
        fragment
            .sample_at(fragment.duration())
            .unwrap()
            .commanded_velocity()
            .unwrap()
            .axis_velocities(),
        &[Some(0.5)]
    );
    assert!(matches!(
        fragment.into_closed(),
        Err(PlanningError::OpenBoundary {
            endpoint: "initial"
        })
    ));
}

/**
 * A law whose generated curves work but whose reachability is not single-pass.
 */
struct NonPropagatingLaw {
    cubic: HermiteLaw,
}

impl MotionProfileGenerator for NonPropagatingLaw {
    /**
     * Delegate rest-to-rest generation to the external cubic implementation.
     */
    fn generate(
        &self,
        constraints: &ProgressConstraints,
    ) -> Result<Box<dyn MotionProfile>, ProfileError> {
        self.cubic.generate(constraints)
    }
}

impl MotionLaw for NonPropagatingLaw {
    /**
     * Report that a common monotone propagation domain is unavailable.
     */
    fn propagation_limit(
        &self,
        _constraints: &ProgressConstraints,
    ) -> Result<Scalar, ProfileError> {
        Err(ProfileError::UnsupportedConstraint {
            parameter: "single_pass_reachability",
        })
    }

    /**
     * Reject forward reachability queries for this law.
     */
    fn reachable_exit(
        &self,
        _constraints: &ProgressConstraints,
        _entry: Scalar,
    ) -> Result<Scalar, ProfileError> {
        Err(ProfileError::UnsupportedConstraint {
            parameter: "single_pass_reachability",
        })
    }

    /**
     * Reject backward reachability queries for this law.
     */
    fn reachable_entry(
        &self,
        _constraints: &ProgressConstraints,
        _exit: Scalar,
    ) -> Result<Scalar, ProfileError> {
        Err(ProfileError::UnsupportedConstraint {
            parameter: "single_pass_reachability",
        })
    }

    /**
     * Delegate explicit profile generation, which remains supported.
     */
    fn generate_between(
        &self,
        constraints: &ProgressConstraints,
        entry: Scalar,
        exit: Scalar,
    ) -> Result<Box<dyn MotionProfile>, ProfileError> {
        self.cubic.generate_between(constraints, entry, exit)
    }
}

/**
 * Use a zero-boundary policy after detecting that propagation is unsupported.
 */
struct StopAtEveryBoundary;

impl LookAheadStrategy for StopAtEveryBoundary {
    /**
     * Select only zero speeds, avoiding reachability queries entirely.
     */
    fn plan(
        &self,
        segments: &[PlanningSegment],
        caps: &[Scalar],
        law: &dyn MotionLaw,
    ) -> Result<Vec<Scalar>, PlanningError> {
        assert!(matches!(
            segments[0].propagation_limit(law),
            Err(PlanningError::Profile(
                ProfileError::UnsupportedConstraint {
                    parameter: "single_pass_reachability"
                }
            ))
        ));
        Ok(vec![0.0; caps.len()])
    }
}

/**
 * Verify a custom strategy can plan with a law that rejects propagation.
 */
#[test]
fn incompatible_propagation_uses_a_custom_strategy() {
    let (blocks, limits) = sequence_fixture();
    let law = NonPropagatingLaw {
        cubic: HermiteLaw {
            mismatch_derivative: false,
        },
    };
    let plan = MotionPlanner::new()
        .plan_sequence(&blocks, &limits, &law, &StopAtEveryBoundary)
        .unwrap();
    assert_eq!(plan.boundary_velocities(), &[0.0, 0.0, 0.0]);
}

/**
 * Reject even an explicitly specified zero acceleration for a velocity-only law.
 */
#[test]
fn velocity_only_law_rejects_required_boundary_acceleration() {
    let (blocks, limits) = sequence_fixture();
    let law = HermiteLaw {
        mismatch_derivative: false,
    };
    let result = MotionPlanner::new().plan_sequence_with_boundaries(
        &blocks,
        &limits,
        &law,
        &CubicBoundaryStrategy,
        MotionBoundary {
            velocity: 0.0,
            acceleration: Some(0.0),
        },
        MotionBoundary::velocity(0.0),
    );
    let error = match result {
        Ok(_) => panic!("the velocity-only law accepted boundary acceleration"),
        Err(error) => error,
    };
    assert!(matches!(
        error,
        PlanningError::UnsupportedBoundaryAcceleration {
            endpoint: "initial",
            value: 0.0
        }
    ));
}

/**
 * Return only normalized progress from a deterministic external profile.
 */
struct ProgressOnlyProfile;

impl MotionProfile for ProgressOnlyProfile {
    /**
     * Use a fixed one-second duration for the diagnostic availability case.
     */
    fn duration(&self) -> Duration {
        Duration::from_secs(1)
    }

    /**
     * Sample monotone progress while leaving all derivatives unavailable.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        if elapsed > self.duration() {
            return Err(ProfileError::ElapsedOutOfRange {
                elapsed,
                duration: self.duration(),
            });
        }
        Ok(ProfileSample::new(elapsed.as_secs_f64(), None, None, None))
    }
}

/**
 * Preserve unavailable derivatives in public samples and physical diagnostics.
 */
#[test]
fn derivative_availability_is_not_inferred_by_timed_diagnostics() {
    let law = HermiteLaw {
        mismatch_derivative: false,
    };
    let cubic = law.profile(0.0, 0.0);
    let midpoint = cubic.sample(Duration::from_secs(10)).unwrap();
    assert!(midpoint.velocity().is_some());
    assert!(midpoint.acceleration().is_some());
    assert_eq!(midpoint.jerk(), None);

    let space = AxisSpace::builder().linear("X").build().unwrap();
    let cubic_movement = TimedMovement::with_profile(
        LinearPath::new(
            space.position(vec![0.0]).unwrap(),
            space.position(vec![20.0]).unwrap(),
        )
        .unwrap(),
        law.profile(0.0, 0.0),
    )
    .unwrap();
    let cubic_velocity = cubic_movement
        .commanded_velocity_at(Duration::from_secs(10))
        .unwrap()
        .unwrap();
    assert_eq!(cubic_velocity.axis_velocities(), &[Some(1.5)]);
    assert_eq!(
        cubic_movement
            .axis_acceleration_at(Duration::from_secs(10))
            .unwrap(),
        Some(vec![0.0])
    );

    let movement = TimedMovement::with_profile(
        LinearPath::new(
            space.position(vec![0.0]).unwrap(),
            space.position(vec![10.0]).unwrap(),
        )
        .unwrap(),
        ProgressOnlyProfile,
    )
    .unwrap();
    assert_eq!(
        movement
            .commanded_velocity_at(Duration::from_millis(500))
            .unwrap(),
        None
    );
    assert_eq!(
        movement
            .axis_acceleration_at(Duration::from_millis(500))
            .unwrap(),
        None
    );
}
