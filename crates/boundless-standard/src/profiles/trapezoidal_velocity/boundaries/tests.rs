use super::*;

/**
 * Check both pinned velocities and the unit-distance progress endpoints.
 */
fn assert_endpoints(profile: &TrapezoidalVelocityProfile, entry: Scalar, exit: Scalar) {
    for (time, progress, velocity) in [
        (Duration::ZERO, 0.0, entry),
        (profile.duration(), 1.0, exit),
    ] {
        let sample = profile.sample(time).unwrap();
        assert_eq!(sample.progress(), progress);
        assert_eq!(sample.velocity(), Some(velocity));
        assert_eq!(sample.jerk(), None);
    }
}

/**
 * Check the integral reconstructed from just the published phase times, peak
 * or dip, and endpoints.
 */
fn assert_integral(profile: &TrapezoidalVelocityProfile, entry: Scalar, exit: Scalar) {
    let plateau = profile.cruise_velocity;
    let first = profile.acceleration_time();
    let cruise = profile.cruise_time();
    let last = profile.deceleration_time();
    assert!(
        (first + cruise + last - profile.duration().as_secs_f64()).abs()
            <= 4.0 * Scalar::EPSILON * profile.duration().as_secs_f64()
    );
    let integral =
        (entry + plateau) * 0.5 * first + plateau * cruise + (plateau + exit) * 0.5 * last;
    assert!((integral - 1.0).abs() <= 16.0 * Scalar::EPSILON);
}

/**
 * Cover pure acceleration and deceleration with zero cruise.
 */
#[test]
fn pure_ramps_pin_endpoints_and_use_one_sided_acceleration() {
    for (entry, exit, acceleration, deceleration, slope, midpoint_progress) in [
        (1.0, 3.0, 4.0, 7.0, 4.0, 0.375),
        (3.0, 1.0, 7.0, 4.0, -4.0, 0.625),
    ] {
        let profile = TrapezoidalVelocityProfile::with_boundaries(
            3.0,
            acceleration,
            deceleration,
            entry,
            exit,
        )
        .unwrap();
        assert_eq!(profile.duration(), Duration::from_millis(500));
        assert_eq!(profile.cruise_time(), 0.0);
        assert_endpoints(&profile, entry, exit);
        assert_integral(&profile, entry, exit);
        for time in [Duration::ZERO, profile.duration()] {
            assert_eq!(profile.sample(time).unwrap().acceleration(), Some(slope));
        }
        let midpoint = profile.sample(Duration::from_millis(250)).unwrap();
        assert_eq!(midpoint.progress(), midpoint_progress);
        assert_eq!(midpoint.velocity(), Some(2.0));
        assert_eq!(midpoint.acceleration(), Some(slope));
        assert_eq!(midpoint.jerk(), Some(0.0));
    }
}

/**
 * An interior sample keeps its ramp slope when binary64 elapsed seconds
 * round to the full duration.
 */
#[test]
fn long_pure_ramp_keeps_its_derivatives_through_the_last_tick() {
    let entry = 2.0_f64.powi(-31);
    let exit = 3.0 * entry;
    let slope = 2.0_f64.powi(-60);
    let profile =
        TrapezoidalVelocityProfile::with_boundaries(exit, slope, slope, entry, exit).unwrap();
    assert_eq!(profile.duration(), Duration::from_secs(1 << 30));
    let time = profile.duration() - Duration::from_nanos(1);
    assert_eq!(time.as_secs_f64(), profile.duration().as_secs_f64());
    let sample = profile.sample(time).unwrap();
    assert_eq!(sample.acceleration(), Some(slope));
    assert_eq!(sample.jerk(), Some(0.0));
}

/**
 * A cruise at cap can cover the entire movement at an exactly represented duration.
 */
#[test]
fn constant_speed_at_cap_has_no_ramps() {
    let profile = TrapezoidalVelocityProfile::with_boundaries(2.0, 4.0, 3.0, 2.0, 2.0).unwrap();
    assert_eq!(profile.duration(), Duration::from_millis(500));
    assert_eq!(profile.acceleration_time(), 0.0);
    assert_eq!(profile.deceleration_time(), 0.0);
    assert_eq!(profile.cruise_time(), 0.5);
    assert_endpoints(&profile, 2.0, 2.0);
    assert_integral(&profile, 2.0, 2.0);
    let sample = profile.sample(Duration::from_millis(125)).unwrap();
    assert_eq!(sample.progress(), 0.25);
    assert_eq!(sample.velocity(), Some(2.0));
    assert_eq!(sample.acceleration(), Some(0.0));
    assert_eq!(sample.jerk(), Some(0.0));
}

/**
 * Cross-check progress, velocity, acceleration, and jerk at known points.
 */
#[test]
fn asymmetric_phases_match_analytical_samples() {
    let profile = TrapezoidalVelocityProfile::with_boundaries(2.0, 4.0, 2.0, 1.0, 1.5).unwrap();
    assert_eq!(profile.duration(), Duration::from_micros(593_750));
    assert_endpoints(&profile, 1.0, 1.5);
    assert_integral(&profile, 1.0, 1.5);
    for (micros, progress, velocity, acceleration, jerk) in [
        (62_500, 0.0703125, 1.25, 4.0, Some(0.0)),
        (250_000, 0.375, 2.0, 0.0, None),
        (312_500, 0.5, 2.0, 0.0, Some(0.0)),
        (343_750, 0.5625, 2.0, -2.0, None),
        (468_750, 0.796875, 1.75, -2.0, Some(0.0)),
    ] {
        let sample = profile.sample(Duration::from_micros(micros)).unwrap();
        assert_eq!(sample.progress(), progress);
        assert_eq!(sample.velocity(), Some(velocity));
        assert_eq!(sample.acceleration(), Some(acceleration));
        assert_eq!(sample.jerk(), jerk);
    }
}

/**
 * Finite differences of sampled progress and velocity agree with the reported
 * derivatives in each phase, including on both sides of a dip.
 */
#[test]
fn finite_differences_match_derivatives() {
    for (profile, times, step) in [
        (
            TrapezoidalVelocityProfile::with_boundaries(2.0, 4.0, 2.0, 1.0, 1.5).unwrap(),
            [62_500_000, 312_500_000, 468_750_000],
            1000,
        ),
        (
            TrapezoidalVelocityProfile::with_boundaries(0.9e8, 2.0e15, 4.0e15, 0.9e8, 0.9e8)
                .unwrap(),
            [1, 5, 10],
            1,
        ),
    ] {
        for nanos in times {
            let time = Duration::from_nanos(nanos);
            let delta = Duration::from_nanos(step);
            let before = profile.sample(time - delta).unwrap();
            let after = profile.sample(time + delta).unwrap();
            let sample = profile.sample(time).unwrap();
            let interval = 2.0 * delta.as_secs_f64();
            let velocity = (after.progress() - before.progress()) / interval;
            let acceleration = (after.velocity().unwrap() - before.velocity().unwrap()) / interval;
            assert!(
                (velocity - sample.velocity().unwrap()).abs() <= 1e-8 * velocity.abs().max(1.0),
                "time {time:?}: finite-difference velocity {velocity}, sample {sample:?}"
            );
            assert!(
                (acceleration - sample.acceleration().unwrap()).abs()
                    <= 1e-8 * acceleration.abs().max(1.0)
            );
        }
    }
}

/**
 * A subnanosecond move may need an asymmetric dip after duration rounding.
 */
#[test]
fn short_profiles_fit_quantization_or_report_infeasibility() {
    let short = TrapezoidalVelocityProfile::with_boundaries(4e9, 1e19, 6e18, 1e9, 0.5e9).unwrap();
    assert_eq!(short.duration(), Duration::from_nanos(1));
    assert_endpoints(&short, 1e9, 0.5e9);
    assert_integral(&short, 1e9, 0.5e9);

    let speed = 0.9e9;
    let dip = TrapezoidalVelocityProfile::with_boundaries(speed, 1e18, 2e18, speed, speed).unwrap();
    assert_eq!(dip.duration(), Duration::from_nanos(2));
    assert_endpoints(&dip, speed, speed);
    assert_integral(&dip, speed, speed);
    assert_eq!(dip.peak_velocity(), speed);
    let entry = dip.sample(Duration::ZERO).unwrap();
    let exit = dip.sample(dip.duration()).unwrap();
    assert!(entry.acceleration().unwrap() < 0.0);
    assert!(exit.acceleration().unwrap() > 0.0);
    assert!(
        dip.sample(Duration::from_nanos(1))
            .unwrap()
            .velocity()
            .unwrap()
            < speed
    );

    assert!(matches!(
        TrapezoidalVelocityProfile::with_boundaries(speed, 5e17, 1e18, speed, speed),
        Err(ProfileError::InfeasibleProfile { .. })
    ));
}

/**
 * Check both sides of the cruise-to-triangular transition and verify the
 * represented duration against the continuous peak formula.
 */
#[test]
fn near_triangular_profiles_cover_unit_distance() {
    let triangular = 3.0_f64.sqrt();
    for cap in [
        triangular * (1.0 - 1e-8),
        triangular,
        triangular * (1.0 + 1e-8),
    ] {
        let peak = cap.min(triangular);
        let ramp_distance = (peak * peak - 1.0) / 8.0 + peak * peak / 4.0;
        let continuous_seconds =
            (peak - 1.0) / 4.0 + peak / 2.0 + (1.0 - ramp_distance).max(0.0) / peak;
        let profile = TrapezoidalVelocityProfile::with_boundaries(cap, 4.0, 2.0, 1.0, 0.0).unwrap();
        assert_eq!(
            profile.duration().as_nanos(),
            (continuous_seconds * 1e9).ceil() as u128
        );
        assert_endpoints(&profile, 1.0, 0.0);
        assert_integral(&profile, 1.0, 0.0);
        assert!(profile.peak_velocity() <= cap);
        // Close to a triangle, area varies quadratically with a change in peak.
        assert!((profile.peak_velocity() - peak).abs() < 1e-4);
        let mut previous_progress = 0.0;
        for index in 1..100 {
            let elapsed = Duration::from_nanos(profile.duration().as_nanos() as u64 * index / 100);
            let sample = profile.sample(elapsed).unwrap();
            assert!(sample.progress() >= previous_progress);
            assert!((0.0..=cap).contains(&sample.velocity().unwrap()));
            assert!(
                (-2.0 * (1.0 + ROUNDING)..=4.0 * (1.0 + ROUNDING))
                    .contains(&sample.acceleration().unwrap())
            );
            previous_progress = sample.progress();
        }
    }
}

/**
 * Tolerate an eight-ULP cap round trip while preserving the original velocity,
 * including near the largest finite scalar.
 */
#[test]
fn boundary_cap_rounding_preserves_the_pinned_values() {
    let over_cap = Scalar::from_bits(2.0_f64.to_bits() + 8);
    let profile =
        TrapezoidalVelocityProfile::with_boundaries(2.0, 4.0, 4.0, over_cap, 1.0).unwrap();
    assert_endpoints(&profile, over_cap, 1.0);
    let rejected = over_cap.next_up();
    assert!(matches!(
        TrapezoidalVelocityProfile::with_boundaries(2.0, 4.0, 4.0, rejected, 1.0),
        Err(ProfileError::InvalidParameter {
            parameter: "entry",
            ..
        })
    ));
    assert!(matches!(
        TrapezoidalVelocityProfile::with_boundaries(
            Scalar::MAX.next_down(),
            1.0,
            1.0,
            Scalar::MAX,
            Scalar::MAX,
        ),
        Err(ProfileError::InfeasibleProfile { .. })
    ));
}

/**
 * The zero-boundary constructor uses the same sampling behavior as the
 * original rest-to-rest constructor, including subnanosecond dilation.
 */
#[test]
fn zero_boundaries_preserve_the_original_profile() {
    for limits in [(2.0, 10.0, 8.0), (1e11, 1e19, 1e19)] {
        let (velocity, acceleration, deceleration) = limits;
        let legacy = TrapezoidalVelocityProfile::new(velocity, acceleration, deceleration).unwrap();
        let pinned = TrapezoidalVelocityProfile::with_boundaries(
            velocity,
            acceleration,
            deceleration,
            0.0,
            0.0,
        )
        .unwrap();
        assert_eq!(legacy.duration(), pinned.duration());
        assert_eq!(legacy.time_scale(), pinned.time_scale());
        for time in [Duration::ZERO, legacy.duration() / 2, legacy.duration()] {
            assert_eq!(legacy.sample(time).unwrap(), pinned.sample(time).unwrap());
        }
    }
}
