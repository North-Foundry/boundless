use std::time::Duration;

use boundless_sdk::prelude::*;

struct HermiteLaw {
    mismatch_derivative: bool,
}

impl HermiteLaw {
    /**
     * Construct the fixed-duration profile, optionally corrupting its exit slope.
     */
    fn profile(&self, entry: Scalar, exit: Scalar) -> HermiteProfile {
        HermiteProfile {
            duration: Duration::from_secs(20),
            entry,
            exit: if self.mismatch_derivative { 0.0 } else { exit },
        }
    }

    /**
     * Check the cubic law's required limits and reject finite jerk constraints.
     */
    fn validate_constraints(constraints: &ProgressConstraints) -> Result<(), ProfileError> {
        if constraints.max_jerk().is_some() {
            return Err(ProfileError::UnsupportedConstraint {
                parameter: "max_jerk",
            });
        }
        for (parameter, value, minimum) in [
            ("max_velocity", constraints.max_velocity(), 3.0 / 20.0),
            (
                "max_acceleration",
                constraints.max_acceleration(),
                6.0 / (20.0 * 20.0),
            ),
            (
                "max_deceleration",
                constraints.max_deceleration(),
                6.0 / (20.0 * 20.0),
            ),
        ] {
            let value = value.ok_or(ProfileError::InsufficientConstraint { parameter })?;
            if value < minimum {
                return Err(ProfileError::InfeasibleProfile {
                    reason: "constraints are below cubic Hermite feasibility bounds",
                });
            }
        }
        Ok(())
    }

    /**
     * Reject a boundary slope outside the fixed-duration Hermite feasibility interval.
     */
    fn validate_boundary(speed: Scalar) -> Result<(), ProfileError> {
        if !speed.is_finite() || !(0.0..=1.0 / 20.0).contains(&speed) {
            return Err(ProfileError::InfeasibleProfile {
                reason: "boundary speed is unreachable for the cubic Hermite duration",
            });
        }
        Ok(())
    }
}

impl MotionProfileGenerator for HermiteLaw {
    /**
     * Generate a valid rest-entry Hermite profile under the supplied limits.
     */
    fn generate(
        &self,
        constraints: &ProgressConstraints,
    ) -> Result<Box<dyn MotionProfile>, ProfileError> {
        self.generate_between(constraints, 0.0, 0.0)
    }
}

impl MotionLaw for HermiteLaw {
    /**
     * Limit provisional speeds before either pass queries this cubic law.
     */
    fn propagation_limit(&self, constraints: &ProgressConstraints) -> Result<Scalar, ProfileError> {
        Self::validate_constraints(constraints)?;
        Ok(1.0 / 20.0)
    }

    /**
     * Return the fixed reachable exit speed after validating the entry slope.
     */
    fn reachable_exit(
        &self,
        constraints: &ProgressConstraints,
        entry: Scalar,
    ) -> Result<Scalar, ProfileError> {
        HermiteLaw::validate_constraints(constraints)?;
        HermiteLaw::validate_boundary(entry)?;
        Ok(1.0 / 20.0)
    }

    /**
     * Return the fixed reachable entry speed before validating the exit slope.
     */
    fn reachable_entry(
        &self,
        constraints: &ProgressConstraints,
        exit: Scalar,
    ) -> Result<Scalar, ProfileError> {
        HermiteLaw::validate_constraints(constraints)?;
        HermiteLaw::validate_boundary(exit)?;
        Ok(1.0 / 20.0)
    }

    /**
     * Generate a Hermite profile only when both boundary slopes are feasible.
     */
    fn generate_between(
        &self,
        constraints: &ProgressConstraints,
        entry: Scalar,
        exit: Scalar,
    ) -> Result<Box<dyn MotionProfile>, ProfileError> {
        HermiteLaw::validate_constraints(constraints)?;
        HermiteLaw::validate_boundary(entry)?;
        HermiteLaw::validate_boundary(exit)?;
        // Bernstein coefficients of velocity are entry, 3/T-entry-exit,
        // exit. Bounds of 1/T on both ends keep them in [0, 3/T].
        Ok(Box::new(self.profile(entry, exit)))
    }
}

struct HermiteProfile {
    duration: Duration,
    entry: Scalar,
    exit: Scalar,
}

impl MotionProfile for HermiteProfile {
    /**
     * Return the profile's immutable fixed duration.
     */
    fn duration(&self) -> Duration {
        self.duration
    }

    /**
     * Evaluate the cubic Hermite progression at an explicit elapsed time.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        if elapsed > self.duration {
            return Err(ProfileError::ElapsedOutOfRange {
                elapsed,
                duration: self.duration,
            });
        }
        let time = elapsed.as_secs_f64();
        let span = self.duration.as_secs_f64();
        let t = time / span;
        let start_slope = self.entry * span;
        let end_slope = self.exit * span;
        let t2 = t * t;
        let t3 = t2 * t;
        let progress =
            (t3 - 2.0 * t2 + t) * start_slope + (-2.0 * t3 + 3.0 * t2) + (t3 - t2) * end_slope;
        let derivative = (3.0 * t2 - 4.0 * t + 1.0) * start_slope
            + (-6.0 * t2 + 6.0 * t)
            + (3.0 * t2 - 2.0 * t) * end_slope;
        let acceleration =
            ((6.0 * t - 4.0) * start_slope + (-12.0 * t + 6.0) + (6.0 * t - 2.0) * end_slope)
                / (span * span);
        Ok(ProfileSample::new(
            progress,
            Some(derivative / span),
            Some(acceleration),
            None,
        ))
    }
}

struct ReachabilityLookAhead;

impl LookAheadStrategy for ReachabilityLookAhead {
    /**
     * Derive a junction speed from segment reachability in physical units.
     */
    fn plan(
        &self,
        segments: &[PlanningSegment],
        caps: &[Scalar],
        law: &dyn MotionLaw,
    ) -> Result<Vec<Scalar>, PlanningError> {
        assert_eq!(caps.len(), segments.len() + 1);
        assert_eq!(segments.len(), 2);

        // The strategy receives physical speeds; the segment performs the
        // physical-to-normalized conversion before consulting the law.
        assert_eq!(segments[0].propagation_limit(law)?, 0.5);
        assert_eq!(segments[1].propagation_limit(law)?, 1.0);
        let forward = segments[0].reachable_exit(law, 0.0)?;
        let backward = segments[1].reachable_entry(law, 0.0)?;
        assert!((forward - 0.5).abs() < 1e-12);
        assert!((backward - 1.0).abs() < 1e-12);
        let junction = forward.min(backward).min(caps[1]);
        Ok(vec![0.0, junction, 0.0])
    }
}

struct InvalidLookAhead;

impl LookAheadStrategy for InvalidLookAhead {
    /**
     * Deliberately return the wrong number of speeds for planner validation.
     */
    fn plan(
        &self,
        _segments: &[PlanningSegment],
        _caps: &[Scalar],
        _law: &dyn MotionLaw,
    ) -> Result<Vec<Scalar>, PlanningError> {
        Ok(vec![0.0])
    }
}

/**
 * Build two connected 20 mm blocks with feed and axis limits above 5 mm/s.
 */
fn sequence_fixture() -> (Vec<MotionBlock>, AxisKinematicLimits) {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let limits = AxisKinematicLimits::builder(axes.clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_velocity(5.0)
                .unwrap()
                .with_acceleration(0.3)
                .unwrap()
                .with_deceleration(0.3)
                .unwrap(),
        )
        .build()
        .unwrap();
    let position = |value| axes.position(vec![value]).unwrap();
    let feed = FeedRate::millimeters_per_second(5.0).unwrap();
    let blocks = vec![
        MotionBlock::new(
            LinearPath::new(position(0.0), position(10.0)).unwrap(),
            feed,
        ),
        MotionBlock::new(
            LinearPath::new(position(10.0), position(30.0)).unwrap(),
            feed,
        ),
    ];
    (blocks, limits)
}

/**
 * Plan through external contracts and verify the executed Hermite samples.
 */
#[test]
fn external_law_and_strategy_plan_and_execute_connected_movements() {
    let (blocks, limits) = sequence_fixture();
    let law = HermiteLaw {
        mismatch_derivative: false,
    };
    let plan = MotionPlanner::new()
        .plan_sequence(&blocks, &limits, &law, &ReachabilityLookAhead)
        .unwrap();

    assert_eq!(plan.movements().len(), 2);
    assert_eq!(plan.boundary_velocities().len(), 3);
    assert_eq!(plan.boundary_velocities()[0], 0.0);
    assert_eq!(plan.boundary_velocities()[2], 0.0);
    assert_eq!(plan.boundary_velocities()[1], 0.5);
    assert_eq!(plan.end_times().len(), 2);
    assert_eq!(plan.duration(), Duration::from_secs(40));

    let mut buffer = MovementBuffer::new(plan.movements()[0].axis_space()).unwrap();
    for movement in plan.movements() {
        for elapsed in [Duration::ZERO, movement.duration() / 2, movement.duration()] {
            let owned = movement.sample_at(elapsed).unwrap();
            let profile = movement.sample_into(elapsed, &mut buffer, true).unwrap();
            assert_eq!(buffer.position(), owned.position());
            assert_eq!(buffer.commanded_velocity(), owned.commanded_velocity());
            assert_eq!(&profile, owned.profile_sample());
        }
    }

    let first = plan.sample_at(Duration::from_secs(10)).unwrap();
    assert!((first.position().as_slice()[0] - 3.75).abs() < 1e-12);
    let joint = plan.sample_at(Duration::from_secs(20)).unwrap();
    assert!((joint.position().as_slice()[0] - 10.0).abs() < 1e-12);
    let second = plan.sample_at(Duration::from_secs(30)).unwrap();
    assert!((second.position().as_slice()[0] - 21.25).abs() < 1e-12);
    let end = plan.sample_at(plan.duration()).unwrap();
    assert_eq!(end.position().as_slice(), &[30.0]);
}

/**
 * Reject a profile whose reported endpoint derivative disagrees with planning.
 */
#[test]
fn planner_rejects_profile_boundary_derivative_mismatch() {
    let (blocks, limits) = sequence_fixture();
    let law = HermiteLaw {
        mismatch_derivative: true,
    };
    assert!(
        MotionPlanner::new()
            .plan_sequence(&blocks, &limits, &law, &ReachabilityLookAhead)
            .is_err()
    );
}

/**
 * Reject a strategy result that does not contain one speed per boundary.
 */
#[test]
fn planner_rejects_invalid_strategy_boundary_count() {
    let (blocks, limits) = sequence_fixture();
    let law = HermiteLaw {
        mismatch_derivative: false,
    };
    assert!(
        MotionPlanner::new()
            .plan_sequence(&blocks, &limits, &law, &InvalidLookAhead)
            .is_err()
    );
}

/**
 * Reject finite jerk assumptions and boundary slopes outside the Hermite law.
 */
#[test]
fn hermite_law_rejects_unsupported_and_unreachable_requests() {
    let law = HermiteLaw {
        mismatch_derivative: false,
    };
    let jerk_limited =
        ProgressConstraints::new(Some(0.2), Some(0.02), Some(0.02), Some(0.1)).unwrap();
    assert!(matches!(
        law.reachable_exit(&jerk_limited, 0.0),
        Err(ProfileError::UnsupportedConstraint {
            parameter: "max_jerk"
        })
    ));

    let feasible_limits =
        ProgressConstraints::new(Some(0.2), Some(0.02), Some(0.02), None).unwrap();
    assert!(matches!(
        law.reachable_entry(&feasible_limits, 0.051),
        Err(ProfileError::InfeasibleProfile { .. })
    ));
}

#[path = "sequence/curves.rs"]
mod curves;

#[path = "sequence/consolidation.rs"]
mod consolidation;
