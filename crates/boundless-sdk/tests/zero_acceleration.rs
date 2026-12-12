use std::time::Duration;

use boundless_sdk::prelude::*;

/// An external constant-speed law restricted to an open unit movement.
struct Coast(Option<Scalar>);

impl MotionProfile for Coast {
    /**
     * Travel one normalized unit at unit speed.
     */
    fn duration(&self) -> Duration {
        Duration::from_secs(1)
    }

    /**
     * Allow the test to inject an unavailable or inconsistent acceleration.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        if elapsed > self.duration() {
            return Err(ProfileError::ElapsedOutOfRange {
                elapsed,
                duration: self.duration(),
            });
        }
        Ok(ProfileSample::new(
            elapsed.as_secs_f64(),
            Some(1.0),
            self.0,
            Some(0.0),
        ))
    }
}

impl MotionProfileGenerator for Coast {
    /**
     * This law cannot travel from rest.
     */
    fn generate(&self, _: &ProgressConstraints) -> Result<Box<dyn MotionProfile>, ProfileError> {
        Err(ProfileError::UnsupportedConstraint { parameter: "rest" })
    }
}

impl MotionLaw for Coast {
    /**
     * Advertise the precise acceleration promise verified by the planner.
     */
    fn guarantees_zero_boundary_acceleration(&self) -> bool {
        true
    }

    /**
     * Require explicit speed selection.
     */
    fn reachable_entry(&self, _: &ProgressConstraints, _: Scalar) -> Result<Scalar, ProfileError> {
        Err(ProfileError::UnsupportedConstraint {
            parameter: "propagation",
        })
    }

    /**
     * Require explicit speed selection in both directions.
     */
    fn reachable_exit(
        &self,
        constraints: &ProgressConstraints,
        entry: Scalar,
    ) -> Result<Scalar, ProfileError> {
        self.reachable_entry(constraints, entry)
    }

    /**
     * Admit only the constant feasible unit speed.
     */
    fn generate_between(
        &self,
        constraints: &ProgressConstraints,
        entry: Scalar,
        exit: Scalar,
    ) -> Result<Box<dyn MotionProfile>, ProfileError> {
        if entry != 1.0 || exit != entry || constraints.max_velocity().is_some_and(|v| v < entry) {
            return Err(ProfileError::InfeasibleProfile {
                reason: "unit speed required",
            });
        }
        Ok(Box::new(Self(self.0)))
    }
}

struct AtCap;

impl LookAheadStrategy for AtCap {
    /**
     * Use the exact supplied pins on this single segment.
     */
    fn plan(
        &self,
        _: &[PlanningSegment],
        caps: &[Scalar],
        _: &dyn MotionLaw,
    ) -> Result<Vec<Scalar>, PlanningError> {
        Ok(caps.to_vec())
    }
}

/**
 * Check the guarantee even when acceleration was omitted. Missing information
 * cannot satisfy a zero requirement.
 */
#[test]
fn external_law_must_deliver_its_boundary_promise() {
    let axes = AxisSpace::builder().linear("slide").build().unwrap();
    let limits = AxisKinematicLimits::builder(axes.clone()).build().unwrap();
    let line =
        LinearPath::new(axes.position([0.0]).unwrap(), axes.position([3.0]).unwrap()).unwrap();
    let blocks = [MotionBlock::new(
        line,
        FeedRate::millimeters_per_second(3.0).unwrap(),
    )];
    let plan = |acceleration, reported| {
        MotionPlanner::new().plan_sequence_with_boundaries(
            &blocks,
            &limits,
            &Coast(reported),
            &AtCap,
            MotionBoundary {
                velocity: 3.0,
                acceleration,
            },
            MotionBoundary::velocity(3.0),
        )
    };
    for acceleration in [None, Some(-0.0)] {
        let fragment = plan(acceleration, Some(0.0)).unwrap();
        assert_eq!(fragment.boundaries().0.acceleration, acceleration);
        for reported in [None, Some(Scalar::MIN_POSITIVE)] {
            assert!(matches!(
                plan(acceleration, reported),
                Err(PlanningError::Profile(
                    ProfileError::InfeasibleProfile { .. }
                ))
            ));
        }
    }
    assert!(matches!(
        plan(Some(1.0), Some(0.0)),
        Err(PlanningError::UnsupportedBoundaryAcceleration { .. })
    ));
}
