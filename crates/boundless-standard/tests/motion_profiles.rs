use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::{
    ConstantVelocityProfile, TrapezoidalProfileGenerator, TrapezoidalVelocityProfile,
};

/**
 * Compare analytical profile values with a tight but non-zero tolerance.
 */
fn close(actual: Scalar, expected: Scalar) {
    assert!(
        (actual - expected).abs() <= 1e-12,
        "expected {expected}, found {actual}"
    );
}

/**
 * Sample a profile at a fractional number of seconds.
 */
fn sample(profile: &dyn MotionProfile, seconds: Scalar) -> ProfileSample {
    profile.sample(Duration::from_secs_f64(seconds)).unwrap()
}

/**
 * Verify the required two-second constant-velocity table.
 */
#[test]
fn constant_velocity_matches_the_required_table() {
    let profile = ConstantVelocityProfile::new(Duration::from_secs(2)).unwrap();
    assert_eq!(profile.duration(), Duration::from_secs(2));
    assert!(profile.has_uniform_progress());
    for (elapsed, progress) in [(0.0, 0.0), (0.5, 0.25), (1.0, 0.5), (1.5, 0.75), (2.0, 1.0)] {
        let sample = sample(&profile, elapsed);
        close(sample.progress(), progress);
        assert_eq!(sample.velocity(), Some(0.5));
        assert_eq!(sample.acceleration(), Some(0.0));
        assert_eq!(sample.jerk(), Some(0.0));
    }
}

/**
 * Reject zero duration and elapsed time beyond the profile.
 */
#[test]
fn constant_velocity_rejects_invalid_timing() {
    assert_eq!(
        ConstantVelocityProfile::new(Duration::ZERO).err(),
        Some(ProfileError::ZeroDuration)
    );
    let profile = ConstantVelocityProfile::new(Duration::from_secs(1)).unwrap();
    assert!(matches!(
        profile.sample(Duration::from_millis(1001)),
        Err(ProfileError::ElapsedOutOfRange { .. })
    ));
}

/**
 * Compose the public profile with a timed movement and preserve legacy
 * uniform diagnostics.
 */
#[test]
fn constant_velocity_composes_with_timed_movement() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let start = axes.position([0.0]).unwrap();
    let target = axes.position([10.0]).unwrap();
    let path = LinearPath::new(start.clone(), target.clone()).unwrap();
    let profile = ConstantVelocityProfile::new(Duration::from_secs(2)).unwrap();
    let movement = TimedMovement::with_profile(path, profile).unwrap();
    assert_eq!(movement.duration(), Duration::from_secs(2));
    assert!(movement.has_uniform_progress());
    assert_eq!(movement.duration(), movement.profile().duration());
    assert_eq!(
        movement
            .position_at(Duration::from_secs(1))
            .unwrap()
            .as_slice(),
        [5.0]
    );
    assert_eq!(movement.position_at(Duration::ZERO).unwrap(), start);
    assert_eq!(
        movement.position_at(Duration::from_secs(2)).unwrap(),
        target
    );
    assert_eq!(
        movement.commanded_velocity().unwrap().axis_velocities(),
        [Some(5.0)]
    );
}

/**
 * Verify the required trapezoidal phase parameters and sample table.
 */
#[test]
fn trapezoidal_matches_the_required_table() {
    let profile = TrapezoidalVelocityProfile::new(0.5, 1.0, 1.0).unwrap();
    close(profile.acceleration_time(), 0.5);
    close(profile.cruise_time(), 1.5);
    close(profile.deceleration_time(), 0.5);
    close(profile.peak_velocity(), 0.5);
    close(profile.acceleration_distance(), 0.125);
    close(profile.cruise_distance(), 0.75);
    assert_eq!(profile.duration(), Duration::from_millis(2500));

    for (elapsed, progress, velocity) in [
        (0.0, 0.0, 0.0),
        (0.25, 0.03125, 0.25),
        (0.5, 0.125, 0.5),
        (1.25, 0.5, 0.5),
        (2.0, 0.875, 0.5),
        (2.25, 0.96875, 0.25),
        (2.5, 1.0, 0.0),
    ] {
        let sample = sample(&profile, elapsed);
        close(sample.progress(), progress);
        close(sample.velocity().unwrap(), velocity);
    }
}

/**
 * Define acceleration and jerk semantics at endpoints and phase boundaries.
 */
#[test]
fn trapezoidal_reports_boundary_derivative_semantics() {
    let profile = TrapezoidalVelocityProfile::new(0.5, 1.0, 1.0).unwrap();
    let initial = sample(&profile, 0.0);
    assert_eq!(initial.acceleration(), Some(1.0));
    assert_eq!(initial.jerk(), None);

    let acceleration_end = sample(&profile, 0.5);
    assert_eq!(acceleration_end.acceleration(), Some(0.0));
    assert_eq!(acceleration_end.jerk(), None);

    let cruise_end = sample(&profile, 2.0);
    assert_eq!(cruise_end.acceleration(), Some(-1.0));
    assert_eq!(cruise_end.jerk(), None);

    assert_eq!(sample(&profile, 1.25).acceleration(), Some(0.0));
    assert_eq!(sample(&profile, 1.25).jerk(), Some(0.0));
    assert_eq!(sample(&profile, 2.25).acceleration(), Some(-1.0));
    assert_eq!(sample(&profile, 2.25).jerk(), Some(0.0));

    let final_sample = sample(&profile, 2.5);
    assert_eq!(final_sample.acceleration(), Some(-1.0));
    assert_eq!(final_sample.jerk(), None);
}

/**
 * Verify automatic triangular generation for an unreachable peak velocity.
 */
#[test]
fn triangular_profile_uses_the_short_movement_formula() {
    let profile = TrapezoidalVelocityProfile::new(10.0, 1.0, 1.0).unwrap();
    close(profile.peak_velocity(), 1.0);
    close(profile.acceleration_time(), 1.0);
    close(profile.cruise_time(), 0.0);
    close(profile.deceleration_time(), 1.0);
    assert_eq!(profile.duration(), Duration::from_secs(2));

    let middle = sample(&profile, 1.0);
    close(middle.progress(), 0.5);
    close(middle.velocity().unwrap(), 1.0);
    assert_eq!(middle.acceleration(), Some(-1.0));
    assert_eq!(middle.jerk(), None);
}

/**
 * Preserve continuity with different acceleration and deceleration limits.
 */
#[test]
fn asymmetric_profile_matches_the_required_parameters() {
    let profile = TrapezoidalVelocityProfile::new(0.5, 1.0, 0.5).unwrap();
    close(profile.acceleration_time(), 0.5);
    close(profile.cruise_time(), 1.25);
    close(profile.deceleration_time(), 1.0);
    close(profile.acceleration_distance(), 0.125);
    close(profile.cruise_distance(), 0.625);
    assert_eq!(profile.duration(), Duration::from_millis(2750));

    for (elapsed, progress) in [(0.5, 0.125), (1.75, 0.75)] {
        let sample = sample(&profile, elapsed);
        close(sample.progress(), progress);
        close(sample.velocity().unwrap(), 0.5);
    }
    let before = sample(&profile, 1.75 - 1e-6);
    let after = sample(&profile, 1.75 + 1e-6);
    assert!((before.progress() - 0.75).abs() < 1e-6);
    assert!((after.progress() - 0.75).abs() < 1e-6);
    assert!((before.velocity().unwrap() - 0.5).abs() < 1e-6);
    assert!((after.velocity().unwrap() - 0.5).abs() < 1e-6);
}

/**
 * Check monotonic progression, finite derivatives, and configured bounds.
 */
#[test]
fn trapezoidal_is_monotonic_and_respects_limits() {
    let profile = TrapezoidalVelocityProfile::new(0.5, 1.0, 0.8).unwrap();
    let duration = profile.duration().as_secs_f64();
    let mut previous = 0.0;
    for step in 0..=2000 {
        let elapsed = duration * step as Scalar / 2000.0;
        let sample = sample(&profile, elapsed);
        assert!(sample.progress() >= previous);
        assert!((0.0..=1.0).contains(&sample.progress()));
        assert!(sample.velocity().unwrap() <= 0.5 + 1e-12);
        assert!(sample.acceleration().unwrap().abs() <= 1.0 + 1e-12);
        previous = sample.progress();
    }
    assert_eq!(sample(&profile, duration).progress(), 1.0);
}

/**
 * Represent very short movements as whole nanoseconds with exact endpoints.
 */
#[test]
fn trapezoidal_represents_short_movements_conservatively() {
    let profile = TrapezoidalVelocityProfile::new(1e9, 1e18, 1e18).unwrap();
    assert_eq!(profile.duration(), Duration::from_nanos(2));
    assert_eq!(profile.sample(Duration::ZERO).unwrap().progress(), 0.0);
    assert_eq!(
        profile.sample(Duration::from_nanos(2)).unwrap().progress(),
        1.0
    );
    let middle = profile.sample(Duration::from_nanos(1)).unwrap();
    close(middle.progress(), 0.5);
}

/**
 * Reject unrepresentable durations rather than silently changing limits.
 */
#[test]
fn trapezoidal_rejects_unrepresentable_duration() {
    assert_eq!(
        TrapezoidalVelocityProfile::new(1e-300, 1.0, 1.0).err(),
        Some(ProfileError::UnrepresentableDuration)
    );
}

/**
 * Reject non-finite and non-positive profile parameters.
 */
#[test]
fn trapezoidal_rejects_invalid_parameters() {
    for (velocity, acceleration, deceleration) in [
        (0.0, 1.0, 1.0),
        (-1.0, 1.0, 1.0),
        (1.0, 0.0, 1.0),
        (1.0, 1.0, Scalar::NAN),
        (1.0, Scalar::INFINITY, 1.0),
    ] {
        assert!(matches!(
            TrapezoidalVelocityProfile::new(velocity, acceleration, deceleration),
            Err(ProfileError::InvalidParameter { .. })
        ));
    }
}

/**
 * Require velocity, acceleration, and deceleration while rejecting finite jerk.
 */
#[test]
fn trapezoidal_generator_validates_constraints() {
    let generator = TrapezoidalProfileGenerator;
    assert!(matches!(
        generator.generate(&ProgressConstraints::default()),
        Err(ProfileError::InsufficientConstraint {
            parameter: "max_velocity"
        })
    ));
    let constraints = ProgressConstraints::new(Some(0.5), Some(1.0), Some(1.0), Some(5.0)).unwrap();
    assert_eq!(
        generator.generate(&constraints).err(),
        Some(ProfileError::UnsupportedConstraint {
            parameter: "max_jerk"
        })
    );
    let constraints = ProgressConstraints::new(Some(0.5), Some(1.0), Some(1.0), None).unwrap();
    let profile = generator.generate(&constraints).unwrap();
    assert_eq!(profile.duration(), Duration::from_millis(2500));
}

/**
 * Accept feasible triangular profiles without deriving a negative cruise
 * distance from independently rounded phase distances.
 */
#[test]
fn triangular_construction_does_not_reject_rounding_residuals() {
    for (velocity, acceleration, deceleration) in
        [(10.0, 2.0, 2.0), (10.0, 1.0, 4.0), (10.0, 3.0, 5.0)]
    {
        let profile =
            TrapezoidalVelocityProfile::new(velocity, acceleration, deceleration).unwrap();
        assert_eq!(profile.cruise_distance(), 0.0);
        assert_eq!(profile.cruise_time(), 0.0);
        assert!(profile.acceleration_time() > 0.0);
        assert!(profile.deceleration_time() > 0.0);
        let lower = acceleration.min(deceleration);
        let upper = acceleration.max(deceleration);
        let expected = lower.sqrt() * (2.0 / (1.0 + lower / upper)).sqrt();
        close(profile.peak_velocity(), expected / profile.time_scale());

        let duration = profile.duration().as_secs_f64();
        let boundary = profile.acceleration_time();
        let before = sample(&profile, boundary - 1e-9);
        let after = sample(&profile, boundary + 1e-9);
        assert!((after.progress() - before.progress()).abs() < 1e-7);
        assert!((after.velocity().unwrap() - before.velocity().unwrap()).abs() < 1e-7);
        assert_eq!(sample(&profile, 0.0).velocity(), Some(0.0));
        assert_eq!(sample(&profile, duration).progress(), 1.0);
        assert_eq!(sample(&profile, duration).velocity(), Some(0.0));

        let mut previous = 0.0;
        for step in 0..=2000 {
            let sample = sample(&profile, duration * step as Scalar / 2000.0);
            assert!(sample.progress() >= previous - 1e-12);
            assert!((0.0..=1.0).contains(&sample.progress()));
            previous = sample.progress();
        }
    }
}

/**
 * Verify the required short symmetric triangular temporal dilation.
 */
#[test]
fn short_triangular_profile_is_temporally_dilated() {
    let profile = TrapezoidalVelocityProfile::new(1e9, 5e17, 5e17).unwrap();
    assert_eq!(profile.duration(), Duration::from_nanos(3));
    assert!(profile.time_scale() > 1.0);
    let peak = profile.peak_velocity();
    let expected_peak = 2.0e9 / 3.0;
    assert!((peak - expected_peak).abs() <= expected_peak * 1e-12);
    assert!(peak <= 1e9);

    let expected = [0.0, 2.0 / 9.0, 7.0 / 9.0, 1.0];
    let mut previous = 0.0;
    for (nanos, expected_progress) in expected.into_iter().enumerate() {
        let sample = profile.sample(Duration::from_nanos(nanos as u64)).unwrap();
        close(sample.progress(), expected_progress);
        assert!(sample.progress() >= previous);
        previous = sample.progress();
        assert!(sample.velocity().unwrap() >= 0.0);
        assert!(sample.velocity().unwrap() <= 1e9);
        if let Some(acceleration) = sample.acceleration() {
            if acceleration >= 0.0 {
                assert!(acceleration <= 5e17);
            } else {
                assert!(-acceleration <= 5e17);
            }
        }
    }
    assert_eq!(
        profile.sample(Duration::ZERO).unwrap().velocity(),
        Some(0.0)
    );
    let final_sample = profile.sample(profile.duration()).unwrap();
    assert_eq!(final_sample.progress(), 1.0);
    assert_eq!(final_sample.velocity(), Some(0.0));
}

/**
 * Check conservative representation at and around whole-nanosecond boundaries.
 */
#[test]
fn reconciles_represented_duration_with_evaluated_profile() {
    let exact = TrapezoidalVelocityProfile::new(1e9, 1e18, 1e18).unwrap();
    assert_eq!(exact.duration(), Duration::from_nanos(2));
    close(exact.time_scale(), 1.0);

    let just_below = TrapezoidalVelocityProfile::new(1e9, 1.000_000_1e18, 1.000_000_1e18).unwrap();
    assert_eq!(just_below.duration(), Duration::from_nanos(2));
    assert!(just_below.time_scale() >= 1.0);

    let just_above = TrapezoidalVelocityProfile::new(1e9, 0.999_999_9e18, 0.999_999_9e18).unwrap();
    assert_eq!(just_above.duration(), Duration::from_nanos(3));
    assert!(just_above.time_scale() > 1.0);
    assert_eq!(
        just_above.sample(just_above.duration()).unwrap().progress(),
        1.0
    );
    assert!(
        just_above
            .sample(just_above.duration() - Duration::from_nanos(1))
            .unwrap()
            .progress()
            < 1.0
    );

    let long = TrapezoidalVelocityProfile::new(1.0, 1e-19, 1e-19).unwrap();
    assert!(long.duration() > Duration::from_secs(6_000_000_000));
    assert_eq!(long.sample(long.duration()).unwrap().progress(), 1.0);
    assert_eq!(
        TrapezoidalVelocityProfile::new(1.0, 1e-20, 1e-20).err(),
        Some(ProfileError::UnrepresentableDuration)
    );
}
