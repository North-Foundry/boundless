use super::*;
use boundless_sdk::MotionProfile;

/**
 * Check analytical rest-to-rest durations in the saturated and triangular regimes.
 */
#[test]
fn rest_profiles_fit_the_duration_grid() {
    let saturated = Limits {
        velocity: 0.5,
        acceleration: 1.0,
        deceleration: 1.0,
        jerk: 10.0,
    };
    let triangular = Limits {
        velocity: 100.0,
        acceleration: 100.0,
        deceleration: 100.0,
        jerk: 1000.0,
    };
    for (limits, expected) in [(saturated, 2.6), (triangular, 4.0 * 0.0005_f64.cbrt())] {
        let profile = generate(limits, 0.0, 0.0).unwrap();
        let duration = profile.duration().as_secs_f64();
        assert!((duration - expected).abs() <= 1.1e-9, "{duration}");
        check_endpoints(&profile, 0.0, 0.0);
    }
}

/**
 * Fit pure acceleration and braking with no coast time to redistribute.
 */
#[test]
fn pure_transitions_keep_their_boundary_velocities() {
    let limits = Limits {
        velocity: 1.0,
        acceleration: 2.0,
        deceleration: 3.0,
        jerk: 1.0,
    };
    for (entry, exit) in [(0.0, 1.0), (1.0, 0.0)] {
        let profile = generate(limits, entry, exit).unwrap();
        assert_eq!(profile.duration(), Duration::from_secs(2));
        check_endpoints(&profile, entry, exit);
    }
}

/**
 * A four-nanosecond grid fit may need coasts at both pinned speeds.
 */
#[test]
fn intermediate_fit_splits_the_endpoint_coasts() {
    let limits = Limits {
        velocity: 13.0 / 32.0 * 1.0e9,
        acceleration: 2.0 / 8.0 * 1.0e18,
        deceleration: 2.0 / 8.0 * 1.0e18,
        jerk: 1.0 / 8.0 * 1.0e27,
    };
    let slower = 1.0 / 8.0 * 1.0e9;
    for (entry, exit) in [(slower, limits.velocity), (limits.velocity, slower)] {
        let profile = generate(limits, entry, exit).unwrap();
        assert_eq!(profile.duration(), Duration::from_nanos(4));
        check_endpoints(&profile, entry, exit);
        let middle = profile.sample(Duration::from_nanos(2)).unwrap();
        assert!(
            middle
                .velocity()
                .is_some_and(|speed| (slower..limits.velocity).contains(&speed))
        );
    }
}

/**
 * Equal moving boundaries may need a dip to avoid excess area after rounding.
 */
#[test]
fn equal_boundary_speeds_support_constant_motion_and_a_quantized_dip() {
    let limits = Limits {
        velocity: 4.0e8,
        acceleration: 1.0e19,
        deceleration: 2.0e19,
        jerk: 1.0e27,
    };
    let constant_limits = Limits {
        velocity: 0.5,
        ..limits
    };
    let constant = generate(constant_limits, 0.5, 0.5).unwrap();
    assert_eq!(constant.duration(), Duration::from_secs(2));
    check_endpoints(&constant, 0.5, 0.5);

    let speed = limits.velocity;
    let dip = generate(limits, speed, speed).unwrap();
    assert_eq!(dip.duration(), Duration::from_nanos(3));
    check_endpoints(&dip, speed, speed);
    assert!(
        dip.sample(Duration::from_nanos(1))
            .unwrap()
            .velocity()
            .unwrap()
            < speed
    );
}

/**
 * A signed dip can fit a pair whose direct transition uses too much distance.
 */
#[test]
fn dip_fits_when_the_direct_transition_overruns() {
    let limits = Limits {
        velocity: 1.0,
        acceleration: 2.0,
        deceleration: 3.0,
        jerk: 1.0,
    };
    for (entry, exit) in [(0.975, 0.1), (0.1, 0.975)] {
        assert!(limits.transition(entry, exit).distance(entry, exit) > 1.0);
        let dip = generate(limits, entry, exit).unwrap();
        check_endpoints(&dip, entry, exit);
        let near_dip = if entry > exit {
            Duration::from_millis(1970)
        } else {
            Duration::from_millis(620)
        };
        assert!(dip.sample(near_dip).unwrap().velocity().unwrap() < 0.1);
    }
}

/**
 * Recover on the deeper dip branch when the first grid point fits neither
 * a direct transition nor any of its time-feasible shallow dips.
 */
#[test]
fn deep_dip_jumps_to_a_later_grid_point() {
    let limits = Limits {
        velocity: 0.26e9,
        acceleration: 1.0e18,
        deceleration: 1.0e18,
        jerk: 0.02e27,
    };
    let entry = limits.velocity;
    let exit = 0.04e9;
    let fit = Fit {
        limits,
        entry,
        exit,
    };
    let first = Duration::from_nanos(7);
    let floor = fit.dip_floor(first.as_secs_f64()).unwrap();
    assert!(fit.ramp_distance(fit.plateau(floor)) > 1.0);
    assert!(fit.ramp_distance(fit.plateau(0.0)) < 1.0);

    let profile = generate(limits, entry, exit).unwrap();
    assert_eq!(profile.duration(), Duration::from_nanos(10));
    check_endpoints(&profile, entry, exit);
}

/**
 * The continuous constant-speed solution may have no nanosecond-grid fit.
 */
#[test]
fn rejects_grid_infeasibility() {
    let limits = Limits {
        velocity: 9.0e8,
        acceleration: 1.0e17,
        deceleration: 1.0e17,
        jerk: 1.0e24,
    };
    // At 1 ns the cap limits area to 0.9. At 2 ns the jerk bound
    // gives area >= entry * t - jerk * t^3 / 6 > 1.79.
    assert!(matches!(
        generate(limits, limits.velocity, limits.velocity),
        Err(ProfileError::InfeasibleProfile { .. })
    ));
}

/**
 * Check exact progress, pinned velocities, and available zero acceleration.
 */
fn check_endpoints(profile: &SCurveProfile, entry: Scalar, exit: Scalar) {
    let first = profile.sample(Duration::ZERO).unwrap();
    let last = profile.sample(profile.duration()).unwrap();
    assert_eq!(first.progress(), 0.0);
    assert_eq!(last.progress(), 1.0);
    assert_eq!(first.velocity(), Some(entry));
    assert_eq!(last.velocity(), Some(exit));
    assert_eq!(first.acceleration(), Some(0.0));
    assert_eq!(last.acceleration(), Some(0.0));
}
