use super::*;
use boundless_sdk::MotionLaw;
use boundless_standard::SCurveMotionLaw;

/**
 * Choose independent physical scales and pins inside the certified directional
 * interval. Every case must fit. Repeat at a different length unit.
 */
#[test]
fn seeded_profiles_preserve_endpoints_and_monotonic_progress() {
    let mut state = 0x6a09_e667_f3bc_c909_u64;
    let mut random = || {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1);
        ((state >> 11) as Scalar) / ((1_u64 << 53) as Scalar)
    };
    let law = SCurveMotionLaw;
    for index in 0..2000 {
        let length = 10.0_f64.powf(-5.0 + 10.0 * random());
        let v = 10.0_f64.powf(-2.0 + 6.0 * random());
        let a = 10.0_f64.powf(-1.0 + 6.0 * random());
        let b = 10.0_f64.powf(-1.0 + 6.0 * random());
        let j = 10.0_f64.powf(-1.0 + 9.0 * random());
        let limits = constraints(length, v, a, b, j);
        let low = law.propagation_limit(&limits).unwrap() * random();
        let high = if index % 2 == 0 {
            law.reachable_exit(&limits, low)
        } else {
            law.reachable_entry(&limits, low)
        }
        .unwrap();
        let speed = if index % 3 == 0 {
            high
        } else {
            low + (high - low) * random()
        };
        let (entry, exit) = if index % 2 == 0 {
            (low, speed)
        } else {
            (speed, low)
        };
        let profile = SCurveProfile::with_boundaries(&limits, entry, exit)
            .unwrap_or_else(|e| panic!("{index}: {limits:?} {entry} {exit}: {e}"));
        let scaled = constraints(length * 8.0, v * 8.0, a * 8.0, b * 8.0, j * 8.0);
        let repeat = SCurveProfile::with_boundaries(&scaled, entry, exit).unwrap();
        assert_eq!(profile.duration(), repeat.duration());
        assert_eq!(profile.phase_durations(), repeat.phase_durations());
        analytical::check_endpoints(&profile, entry, exit);
        let mut previous = 0.0;
        let factor = 1.0 + 64.0 * Scalar::EPSILON;
        for sample in 0..=128 {
            let at = Duration::from_nanos((profile.duration().as_nanos() * sample / 128) as u64);
            let observed = profile.sample(at).unwrap();
            assert!((previous..=1.0).contains(&observed.progress()));
            previous = observed.progress();
            assert!((0.0..=v / length * factor).contains(&observed.velocity().unwrap()));
            assert!(
                (-b / length * factor..=a / length * factor)
                    .contains(&observed.acceleration().unwrap())
            );
            assert!(observed.jerk().unwrap().abs() <= j / length * factor);
        }
        // A direct change from rest to twice the speed reachable under
        // acceleration alone cannot fit, even with unlimited jerk.
        let impossible = 2.0 * (2.0 * a / length).sqrt();
        let invalid = constraints(length, impossible * length * 2.0, a, b, j);
        assert!(matches!(
            SCurveProfile::with_boundaries(&invalid, 0.0, impossible),
            Err(ProfileError::InfeasibleProfile { .. })
        ));
    }
}

/**
 * With endpoint speeds x² and y² and sqrt(J) = x³ + y³ the two
 * triangular transitions through zero cover exactly one unit.
 */
#[test]
fn zero_plateau_area_roundoff_does_not_add_seconds_or_reject_the_fit() {
    for (x, nanos) in [(0.375_f64, 18_285_714_286), (0.625, 6_095_238_096)] {
        let y = 0.125_f64;
        let jerk = (x.powi(3) + y.powi(3)).powi(2);
        let limits = constraints(1.0, x * x, 10.0, 20.0, jerk);
        for (entry, exit) in [(x * x, y * y), (y * y, x * x)] {
            let profile = SCurveProfile::with_boundaries(&limits, entry, exit).unwrap();
            assert_eq!(profile.duration(), Duration::from_nanos(nanos));
            check_profile(&profile, &limits, entry, exit);
        }
    }
}

/**
 * The signed acceleration-to-jerk ratio rounds to zero in both directions.
 * A finite ramp still exists and must not become an instantaneous step.
 */
#[test]
fn underflowing_ramp_keeps_finite_jerk_and_moving_pins() {
    let v = 2.0_f64.powi(-10);
    let offset = 2.0_f64.powi(-53);
    let limits = constraints(1.0, v + offset, 2.4e-16, 2.0e-16, 1.0e308);
    for (entry, exit) in [(v - offset, v + offset), (v + offset, v - offset)] {
        let profile = SCurveProfile::with_boundaries(&limits, entry, exit).unwrap();
        analytical::check_endpoints(&profile, entry, exit);
        assert!(profile.duration() <= Duration::from_secs(1024));
        for at in [Duration::ZERO, profile.duration()] {
            assert!(profile.sample(at).unwrap().jerk().unwrap().abs() <= 1.0e308);
        }
    }
}
