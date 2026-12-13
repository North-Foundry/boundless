use std::time::Duration;

use boundless_sdk::{MotionProfile, ProfileError, ProgressConstraints, Scalar};
use boundless_standard::SCurveProfile;

#[path = "s_curve_math/analytical.rs"]
mod analytical;
#[path = "s_curve_math/properties.rs"]
mod properties;
#[path = "s_curve_math/reachability.rs"]
mod reachability;

use analytical::{assert_close, check_profile};

/**
 * Convert physical limits into derivatives of unit progress.
 */
fn constraints(
    length: Scalar,
    velocity: Scalar,
    acceleration: Scalar,
    braking: Scalar,
    jerk: Scalar,
) -> ProgressConstraints {
    ProgressConstraints::new(
        Some(velocity / length),
        Some(acceleration / length),
        Some(braking / length),
        Some(jerk / length),
    )
    .unwrap()
}

/**
 * Check the seven-phase 100 mm reference against its closed-form timing.
 */
#[test]
fn full_seven_phase_reference() {
    let limits = constraints(100.0, 50.0, 100.0, 100.0, 1_000.0);
    let profile = SCurveProfile::with_boundaries(&limits, 0.0, 0.0).unwrap();
    let times = profile.phase_durations();
    for (actual, expected) in times.into_iter().zip([0.1, 0.4, 0.1, 1.4, 0.1, 0.4, 0.1]) {
        assert!(actual > 0.0 && (actual - expected).abs() <= 2.0e-9);
    }
    assert!((2_600_000_000..=2_600_000_001).contains(&profile.duration().as_nanos()));
    let (progress, speed) = check_profile(&profile, &limits, 0.0, 0.0);
    assert!((progress[2] * 100.0 - 15.0).abs() <= 1.0e-7);
    assert!((progress[3] * 100.0 - 85.0).abs() <= 1.0e-7);
    assert!((speed[2] * 100.0 - 50.0).abs() <= 1.0e-7);
}

/**
 * Check the short-move cubic root and verify that neither limit is reached.
 */
#[test]
fn short_move_reference_is_jerk_triangular() {
    let limits = constraints(1.0, 100.0, 100.0, 100.0, 1_000.0);
    let profile = SCurveProfile::with_boundaries(&limits, 0.0, 0.0).unwrap();
    let times = profile.phase_durations();
    let ramp = (1.0_f64 / 2_000.0).cbrt();
    let represented = profile.duration().as_secs_f64();
    assert!((4.0 * ramp..=4.0 * ramp + 1.0e-9).contains(&represented));
    assert_eq!(times[1], 0.0);
    assert_eq!(times[5], 0.0);
    assert!(times[3] <= 1.0e-9);
    for index in [0, 2, 4, 6] {
        assert!((times[index] - ramp).abs() <= 1.0e-9);
    }
    let (_, speed) = check_profile(&profile, &limits, 0.0, 0.0);
    assert!((speed[2] - 1_000.0 * ramp * ramp).abs() <= 1.0e-7);
    assert!(speed[2] < 100.0 && 1_000.0 * times[0] < 100.0);
}

/**
 * Pin 20 and 40 mm/s in both directions using asymmetric signed limits.
 */
#[test]
fn nonzero_boundary_reference_accepts_length_and_rejects_short_move() {
    let limits = constraints(100.0, 50.0, 100.0, 60.0, 1_000.0);
    for (entry, exit) in [(0.2, 0.4), (0.4, 0.2)] {
        let profile = SCurveProfile::with_boundaries(&limits, entry, exit).unwrap();
        check_profile(&profile, &limits, entry, exit);
    }
    let too_short = constraints(1.0, 50.0, 100.0, 60.0, 1_000.0);
    assert!(matches!(
        SCurveProfile::with_boundaries(&too_short, 20.0, 40.0),
        Err(ProfileError::InfeasibleProfile { .. })
    ));
}

/**
 * Let the accelerating leg cross A²/J while the braking leg stays triangular.
 */
#[test]
fn acceleration_saturation_switches_at_the_velocity_change_threshold() {
    let threshold = 1.0_f64;
    let offset = 2.0_f64.powi(-20);
    for cap in [
        threshold - offset,
        threshold.next_down(),
        threshold,
        threshold.next_up(),
        threshold + offset,
    ] {
        let limits = constraints(1.0, cap, 4.0, 8.0, 16.0);
        let profile = SCurveProfile::with_boundaries(&limits, 0.0, 0.0).unwrap();
        let times = profile.phase_durations();
        let raw_ramp = (cap / 16.0).sqrt().min(0.25);
        let raw_hold = (cap / 4.0 - 0.25).max(0.0);
        let raw_brake = (cap / 16.0).sqrt();
        let raw_total = 1.0 / cap + raw_ramp + raw_hold / 2.0 + raw_brake;
        let scale = profile.duration().as_secs_f64() / raw_total;
        assert!((times[0] - raw_ramp * scale).abs() <= 2.0e-9);
        if cap <= threshold {
            assert_eq!(times[1], 0.0);
        } else if cap == threshold + offset {
            assert_close(times[1], raw_hold * scale, raw_hold, "saturated hold time");
        }
        assert_eq!(times[5], 0.0);
        check_profile(&profile, &limits, 0.0, 0.0);
    }
}

/**
 * Exercise zero-length transitions at a constant, exactly grid-aligned speed.
 */
#[test]
fn constant_velocity_has_zero_acceleration_and_jerk() {
    let limits = constraints(1.0, 2.0, 1.0, 2.0, 4.0);
    let profile = SCurveProfile::with_boundaries(&limits, 2.0, 2.0).unwrap();
    assert_eq!(profile.duration(), Duration::from_millis(500));
    assert_eq!(
        profile.phase_durations(),
        [0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.0]
    );
    check_profile(&profile, &limits, 2.0, 2.0);
}

/**
 * Check an off-grid peak lowered at fixed transition times.
 */
#[test]
fn fixed_duration_peak_lowers_both_jerks_without_changing_endpoints() {
    let tick = 1.0e-9;
    let length = 7.0;
    let limits = constraints(
        length,
        2.0 / tick,
        2.0 / tick.powi(2),
        2.0 / tick.powi(2),
        1.0 / tick.powi(3),
    );
    let boundary = 1.0 / tick / length;
    let profile = SCurveProfile::with_boundaries(&limits, boundary, boundary).unwrap();
    assert_eq!(profile.duration(), Duration::from_nanos(5));
    for (actual, expected) in profile
        .phase_durations()
        .into_iter()
        .zip([tick, 0.0, tick, tick, tick, 0.0, tick])
    {
        assert_close(actual, expected, tick, "fixed peak phase duration");
    }
    let peak = profile.sample(Duration::from_nanos(2)).unwrap();
    assert_close(peak.progress(), 8.0 / 21.0, 1.0, "fixed peak position");
    assert_close(
        peak.velocity().unwrap() * length * tick,
        5.0 / 3.0,
        2.0,
        "fixed peak speed",
    );
    analytical::check_endpoints(&profile, boundary, boundary);
}

/**
 * Require a dip when endpoint coasts cannot absorb even one rounded tick.
 */
#[test]
fn equal_and_adjacent_boundary_speeds_dip_at_the_first_tick() {
    let tick = 1.0e-9;
    let length = 13.0 / 4.0;
    let speed: Scalar = 1.0 / tick / length;
    for (entry, exit) in [
        (speed, speed),
        (speed.next_down(), speed),
        (speed, speed.next_down()),
    ] {
        let limits = constraints(
            length,
            1.0 / tick,
            1.0 / tick.powi(2),
            2.0 / tick.powi(2),
            1.0 / tick.powi(3),
        );
        let profile = SCurveProfile::with_boundaries(&limits, entry, exit).unwrap();
        assert_eq!(profile.duration(), Duration::from_nanos(4));
        analytical::check_endpoints(&profile, entry, exit);
        let middle = profile.sample(Duration::from_nanos(2)).unwrap();
        assert!(middle.velocity().unwrap() < entry.min(exit));
        assert_close(middle.progress(), 0.5, 1.0, "dip midpoint position");
        assert_close(
            middle.velocity().unwrap() * length * tick,
            0.75,
            1.0,
            "dip plateau speed",
        );
        for (actual, expected) in profile
            .phase_durations()
            .into_iter()
            .zip([0.5, 0.0, 0.5, 2.0, 0.5, 0.0, 0.5])
        {
            assert_close(actual / tick, expected, 4.0, "dip phase duration in ticks");
        }
    }
}

/**
 * Verify split endpoint coasts when a middle plateau would overrun four ticks.
 */
#[test]
fn split_endpoint_coasts_bridge_the_infeasible_middle_plateau() {
    let tick = 1.0e-9;
    let length = 8.0;
    let entry = 1.0 / tick / length;
    let exit = 3.25 / tick / length;
    let limits = ProgressConstraints::new(
        Some(exit),
        Some(2.0 / tick.powi(2) / length),
        Some(2.0 / tick.powi(2) / length),
        Some(1.0 / tick.powi(3) / length),
    )
    .unwrap();
    let profile = SCurveProfile::with_boundaries(&limits, entry, exit).unwrap();
    assert_eq!(profile.duration(), Duration::from_nanos(4));
    analytical::check_endpoints(&profile, entry, exit);

    // High coast 5/18 tick and low coast 13/18 tick follow from the direct area 51/8.
    let low_coast = 13.0 / 18.0;
    for nanos in [1_u64, 2, 3] {
        let local = nanos as Scalar - low_coast;
        let sample = profile.sample(Duration::from_nanos(nanos)).unwrap();
        let ramp = analytical::State {
            progress: low_coast,
            velocity: 1.0,
            acceleration: 0.0,
        };
        let expected = if local <= 1.5 {
            ramp.advance(local, 1.0)
        } else {
            ramp.advance(1.5, 1.0).advance(local - 1.5, -1.0)
        };
        assert_close(
            sample.progress(),
            expected.progress / length,
            1.0,
            "coast position",
        );
        assert_close(
            sample.velocity().unwrap() * length * tick,
            expected.velocity,
            4.0,
            "coast speed",
        );
        assert_close(
            sample.acceleration().unwrap() * length * tick * tick,
            expected.acceleration,
            2.0,
            "coast acceleration",
        );
    }
}

/**
 * A half-tick cruise at two distance units per tick cannot be reconciled.
 */
#[test]
fn continuous_move_can_have_no_feasible_grid_duration() {
    let tick = 1.0e-9;
    let speed = 2.0 / tick;
    let limits = constraints(
        1.0,
        speed,
        1.0 / tick.powi(2),
        1.0 / tick.powi(2),
        1.0 / tick.powi(3),
    );
    // The first tick alone needs at least 11/6 distance by bounded jerk.
    assert!(matches!(
        SCurveProfile::with_boundaries(&limits, speed, speed),
        Err(ProfileError::InfeasibleProfile { .. })
    ));
}

/**
 * Reject a low-speed profile whose duration exceeds the logical grid range.
 */
#[test]
fn unrepresentable_velocity_and_jerk_scales_fail_explicitly() {
    let limits = constraints(1.0, Scalar::MIN_POSITIVE, 1.0, 1.0, 1.0);
    assert!(matches!(
        SCurveProfile::with_boundaries(&limits, 0.0, 0.0),
        Err(ProfileError::UnrepresentableDuration)
    ));
    let limits = constraints(1.0, 1.0, 1.0, 1.0, Scalar::from_bits(1));
    assert!(matches!(
        SCurveProfile::with_boundaries(&limits, 0.0, 0.0),
        Err(ProfileError::UnrepresentableDuration | ProfileError::NumericalFailure { .. })
    ));
}

/**
 * Validate each limit and reject missing limits and invalid endpoint speeds.
 */
#[test]
fn invalid_scales_and_boundaries_return_structured_errors() {
    for index in 0..4 {
        for invalid in [Scalar::NAN, Scalar::INFINITY, -1.0, -0.0, 0.0] {
            let mut limits = [Some(1.0); 4];
            limits[index] = Some(invalid);
            let [velocity, acceleration, braking, jerk] = limits;
            assert!(ProgressConstraints::new(velocity, acceleration, braking, jerk).is_err());
        }
        let mut limits = [Some(1.0); 4];
        limits[index] = None;
        let [velocity, acceleration, braking, jerk] = limits;
        let limits = ProgressConstraints::new(velocity, acceleration, braking, jerk).unwrap();
        assert!(matches!(
            SCurveProfile::with_boundaries(&limits, 0.0, 0.0),
            Err(ProfileError::InsufficientConstraint { .. })
        ));
    }
    let limits = constraints(1.0, 1.0, 1.0, 2.0, 9.0);
    for invalid in [
        Scalar::NAN,
        Scalar::INFINITY,
        -Scalar::INFINITY,
        -0.125,
        1.125,
    ] {
        assert!(SCurveProfile::with_boundaries(&limits, invalid, 0.0).is_err());
        assert!(SCurveProfile::with_boundaries(&limits, 0.0, invalid).is_err());
    }
    let profile = SCurveProfile::with_boundaries(&limits, -0.0, -0.0).unwrap();
    check_profile(&profile, &limits, 0.0, 0.0);
}

/**
 * Check the continuous 20-to-40 mm/s reference over 100 mm with a 100 mm/s
 * cap. This profile has no cruise and reaches 98.561576 mm/s.
 */
#[test]
fn nonzero_reference_reaches_exact_continuous_peak_and_duration() {
    let limits = constraints(100.0, 100.0, 100.0, 100.0, 1_000.0);
    let profile = SCurveProfile::with_boundaries(&limits, 0.2, 0.4).unwrap();
    let times = profile.phase_durations();
    let duration = profile.duration().as_secs_f64();
    // Sum the two saturated transition areas to get p² + 0.1p - 1.07 = 0.
    let p = (4.29_f64.sqrt() - 0.1) / 2.0;
    let raw = 2.0 * p - 0.4;
    assert!((raw..=raw + 1.0e-9).contains(&duration));
    for (actual, expected) in
        times
            .into_iter()
            .zip([0.1, p - 0.3, 0.1, duration - raw, 0.1, p - 0.5, 0.1])
    {
        assert_close(actual, expected, raw, "nonzero phase");
    }
    let peak = profile
        .sample(Duration::from_secs_f64(p - 0.1))
        .unwrap()
        .velocity()
        .unwrap();
    let fitted = p - p * (duration - raw) / (duration - raw / 2.0);
    assert_close(peak, fitted, 1.0, "nonzero peak speed");
    check_profile(&profile, &limits, 0.2, 0.4);
    let short = constraints(5.0, 100.0, 100.0, 100.0, 1_000.0);
    assert!(matches!(
        SCurveProfile::with_boundaries(&short, 4.0, 8.0),
        Err(ProfileError::InfeasibleProfile { .. })
    ));
}

/**
 * A pure triangular change can round both its time and area up by one ulp.
 * At 59 ms the two half ramps already cover one normalized unit.
 */
#[test]
fn minimum_distance_roundoff_keeps_the_grid_aligned_transition() {
    let seconds = 0.059;
    let speed = 2.0 / seconds;
    let jerk = 4.0 * speed / (seconds * seconds);
    let limits = constraints(1.0, speed, 2000.0, 2000.0, jerk);
    for (entry, exit) in [(0.0, speed), (speed, 0.0)] {
        let p = SCurveProfile::with_boundaries(&limits, entry, exit).unwrap();
        assert_eq!(p.duration(), Duration::from_millis(59));
        check_profile(&p, &limits, entry, exit);
        assert!(p.sample(Duration::ZERO).unwrap().jerk().unwrap().abs() > 0.0);
    }
}
