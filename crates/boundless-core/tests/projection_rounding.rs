use std::{cell::Cell, time::Duration};

use boundless_core::*;

/**
 * Retain the normalized velocity supplied to the profile generator.
 */
struct CapturingGenerator<'a> {
    velocity: &'a Cell<Option<f64>>,
}

impl MotionProfileGenerator for CapturingGenerator<'_> {
    /**
     * Capture the requested cap and return a valid unit-duration profile.
     */
    fn generate(
        &self,
        constraints: &ProgressConstraints,
    ) -> Result<Box<dyn MotionProfile>, ProfileError> {
        self.velocity.set(constraints.max_velocity());
        Ok(Box::new(UnitProfile))
    }
}

struct UnitProfile;

impl MotionProfile for UnitProfile {
    /**
     * Return a positive duration for planner composition.
     */
    fn duration(&self) -> Duration {
        Duration::from_secs(1)
    }

    /**
     * Sample the exact unit interval with a valid uniform derivative.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        if elapsed > self.duration() {
            return Err(ProfileError::ElapsedOutOfRange {
                elapsed,
                duration: self.duration(),
            });
        }
        let progress = elapsed.as_secs_f64();
        Ok(ProfileSample::new(
            progress,
            Some(1.0),
            Some(0.0),
            Some(0.0),
        ))
    }

    /**
     * Declare this test profile's exact uniform progression.
     */
    fn has_uniform_progress(&self) -> bool {
        true
    }
}

/**
 * The affine projection must correct the quotient that exceeds its physical
 * numerator when multiplied by the supplied displacement.
 */
#[test]
fn affine_projection_corrects_upward_rounded_quotient() {
    let physical_limit = f64::from_bits(0x408f_3907_441c_03ec);
    let displacement = f64::from_bits(0x406a_2cfa_2aa4_fc20);
    let space = AxisSpace::builder().linear("X").build().unwrap();
    let limits = AxisKinematicLimits::builder(space.clone())
        .axis(
            "X",
            AxisKinematicLimit::default()
                .with_acceleration(physical_limit)
                .unwrap(),
        )
        .build()
        .unwrap();
    let projected = project_linear_constraints(
        &space.position([0.0]).unwrap(),
        &space.position([displacement]).unwrap(),
        &limits,
    )
    .unwrap();
    let normalized = projected.max_acceleration().unwrap();

    assert_eq!(normalized, (physical_limit / displacement).next_down());
    assert!(normalized * displacement <= physical_limit);
}

/**
 * Exact quotients remain unchanged, and feed normalization applies the same
 * checked correction as affine physical-limit projection.
 */
#[test]
fn exact_projection_and_feed_quotients_are_preserved_or_corrected() {
    let space = AxisSpace::builder().linear("X").build().unwrap();
    let limits = AxisKinematicLimits::builder(space.clone())
        .axis(
            "X",
            AxisKinematicLimit::default().with_velocity(10.0).unwrap(),
        )
        .build()
        .unwrap();
    let projected = project_linear_constraints(
        &space.position([0.0]).unwrap(),
        &space.position([2.0]).unwrap(),
        &limits,
    )
    .unwrap();
    assert_eq!(projected.max_velocity(), Some(5.0));

    let physical_limit = f64::from_bits(0x408f_3907_441c_03ec);
    let displacement = f64::from_bits(0x406a_2cfa_2aa4_fc20);
    let generator_space = space.clone();
    let feed = FeedRate::millimeters_per_second(physical_limit).unwrap();
    let captured = Cell::new(None);
    let generator = CapturingGenerator {
        velocity: &captured,
    };
    MotionPlanner::new()
        .plan_linear_constrained(
            generator_space.position([0.0]).unwrap(),
            generator_space.position([displacement]).unwrap(),
            feed,
            &AxisKinematicLimits::builder(generator_space.clone())
                .axis("X", AxisKinematicLimit::default())
                .build()
                .unwrap(),
            &generator,
        )
        .unwrap();
    let normalized = captured.get().unwrap();
    assert_eq!(normalized, (physical_limit / displacement).next_down());
    assert!(normalized * displacement <= physical_limit);
}

/**
 * An ordinary rounded product can hide an overshoot. Also check the tiny
 * budget case where the unscaled fused residual rounds to zero.
 */
#[test]
fn affine_bounds_cover_hidden_positive_residuals() {
    let axes = AxisSpace::builder().linear("slide").build().unwrap();
    for (limit, magnitude) in [
        (
            f64::from_bits(0x5079_e609_26af_939a),
            f64::from_bits(0x5e5c_c998_9f2a_360a),
        ),
        (f64::from_bits(1), 0.1),
    ] {
        let limits = AxisKinematicLimits::new(
            axes.clone(),
            [AxisKinematicLimit::default()
                .with_acceleration(limit)
                .unwrap()],
        )
        .unwrap();
        let q = limit / magnitude;
        assert_eq!(q * magnitude, limit);
        let caps = project_linear_constraints(
            &axes.position([0.0]).unwrap(),
            &axes.position([magnitude]).unwrap(),
            &limits,
        )
        .unwrap();
        assert_eq!(caps.max_acceleration(), Some(q.next_down()));
    }
}
