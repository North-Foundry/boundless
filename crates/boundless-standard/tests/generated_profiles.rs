use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::TrapezoidalVelocityProfile;

const VALUES: [Scalar; 12] = [
    0.001, 0.01, 0.1, 0.5, 1.0, 2.0, 3.0, 4.0, 5.0, 10.0, 100.0, 1000.0,
];

/**
 * Verify invariants and analytical derivative consistency for one profile.
 */
fn check_profile(velocity: Scalar, acceleration: Scalar, deceleration: Scalar) {
    let profile = TrapezoidalVelocityProfile::new(velocity, acceleration, deceleration)
        .unwrap_or_else(|error| {
            panic!("V={velocity} A={acceleration} B={deceleration} failed: {error:?}")
        });
    let duration = profile.duration();
    let total_ns = u64::try_from(duration.as_nanos()).unwrap();
    let total = duration.as_secs_f64();
    assert!(total > 0.0);
    assert!(profile.time_scale() >= 1.0);
    let phase_sum =
        profile.acceleration_time() + profile.cruise_time() + profile.deceleration_time();
    assert!(
        ((phase_sum - total) / total).abs() < 1e-9,
        "V={velocity} A={acceleration} B={deceleration} phases {phase_sum} total {total}"
    );

    let initial = profile.sample(Duration::ZERO).unwrap();
    assert_eq!(initial.progress(), 0.0);
    assert_eq!(initial.velocity(), Some(0.0));
    let final_sample = profile.sample(duration).unwrap();
    assert_eq!(final_sample.progress(), 1.0);
    assert_eq!(final_sample.velocity(), Some(0.0));

    let acceleration_end = profile.acceleration_time() * 1e9;
    let cruise_end = (profile.acceleration_time() + profile.cruise_time()) * 1e9;
    let mut times = vec![Duration::ZERO, duration];
    for step in 1..100 {
        times.push(duration.mul_f64(step as f64 / 100.0));
    }
    for boundary in [acceleration_end, cruise_end] {
        if boundary > 0.0 && boundary < total_ns as f64 {
            for offset in [-1.0, 1.0] {
                let nanos = (boundary + offset).clamp(0.0, total_ns as f64) as u64;
                times.push(Duration::from_nanos(nanos));
            }
        }
    }
    times.sort_unstable();
    times.dedup();

    let mut previous = 0.0;
    for time in &times {
        let sample = profile.sample(*time).unwrap();
        assert!(
            (0.0..=1.0).contains(&sample.progress()),
            "V={velocity} A={acceleration} B={deceleration} duration={duration:?} time={time:?} progress={}",
            sample.progress()
        );
        assert!(
            sample.progress() >= previous,
            "V={velocity} A={acceleration} B={deceleration} duration={duration:?} time={time:?} regressed from {previous} to {}",
            sample.progress()
        );
        previous = sample.progress();
        let normalized_velocity = sample.velocity().unwrap();
        assert!(
            normalized_velocity >= 0.0
                && normalized_velocity <= velocity + 1e-9 * velocity.max(1.0),
            "V={velocity} A={acceleration} B={deceleration} duration={duration:?} time={time:?} velocity={normalized_velocity}"
        );
        if let Some(normalized_acceleration) = sample.acceleration() {
            let limit = if normalized_acceleration > 0.0 {
                acceleration
            } else if normalized_acceleration < 0.0 {
                deceleration
            } else {
                continue;
            };
            assert!(
                normalized_acceleration.abs() <= limit + 1e-9 * limit.max(1.0),
                "V={velocity} A={acceleration} B={deceleration} duration={duration:?} time={time:?} acceleration={normalized_acceleration} limit={limit}"
            );
        }
        if let Some(jerk) = sample.jerk() {
            assert!(jerk.is_finite());
        }
    }

    if total_ns < 100 {
        return;
    }
    let step_ns = (total_ns / 10_000).max(1);
    for (numerator, denominator) in [(1_u64, 10_u64), (3, 10), (5, 10), (7, 10), (9, 10)] {
        let time_ns = u128::from(total_ns) * u128::from(numerator) / u128::from(denominator);
        let time_ns = u64::try_from(time_ns).unwrap();
        if time_ns < step_ns || time_ns + step_ns > total_ns {
            continue;
        }
        if (time_ns as f64 - acceleration_end).abs() < 8.0 * step_ns as f64
            || (time_ns as f64 - cruise_end).abs() < 8.0 * step_ns as f64
        {
            continue;
        }
        let minus = Duration::from_nanos(time_ns - step_ns);
        let plus = Duration::from_nanos(time_ns + step_ns);
        let center = Duration::from_nanos(time_ns);
        let span = (plus - minus).as_secs_f64();
        let minus_sample = profile.sample(minus).unwrap();
        let center_sample = profile.sample(center).unwrap();
        let plus_sample = profile.sample(plus).unwrap();
        let progress_derivative = (plus_sample.progress() - minus_sample.progress()) / span;
        let velocity_derivative =
            (plus_sample.velocity().unwrap() - minus_sample.velocity().unwrap()) / span;
        let velocity_tolerance = 1e-6 * center_sample.velocity().unwrap().max(1.0);
        assert!(
            (progress_derivative - center_sample.velocity().unwrap()).abs() <= velocity_tolerance,
            "V={velocity} A={acceleration} B={deceleration} duration={duration:?} time={center:?} u'={} finite-difference={progress_derivative}",
            center_sample.velocity().unwrap()
        );
        if let Some(center_acceleration) = center_sample.acceleration() {
            let acceleration_tolerance = 1e-5 * center_acceleration.abs().max(1.0);
            assert!(
                (velocity_derivative - center_acceleration).abs() <= acceleration_tolerance,
                "V={velocity} A={acceleration} B={deceleration} duration={duration:?} time={center:?} u''={center_acceleration} finite-difference={velocity_derivative}"
            );
        }
    }
}

/**
 * Cover symmetric, asymmetric, triangular, trapezoidal, and near-transition
 * profiles over a deterministic Cartesian product.
 */
#[test]
fn generated_profiles_preserve_invariants_and_derivatives() {
    let mut count = 0;
    for velocity in VALUES {
        for acceleration in VALUES {
            for deceleration in VALUES {
                check_profile(velocity, acceleration, deceleration);
                count += 1;
            }
        }
    }
    assert_eq!(count, VALUES.len().pow(3));
}

/**
 * Accept representable extremes and return structured errors for values that
 * cannot be represented.
 */
#[test]
fn extreme_parameter_combinations_are_structured() {
    for (velocity, acceleration, deceleration) in [
        (f64::MAX, f64::MAX, f64::MAX),
        (1e300, 1e300, 1e300),
        (1.0, 1e-19, 1e-19),
        (1e-9, 1e-9, 1e-9),
    ] {
        let profile = TrapezoidalVelocityProfile::new(velocity, acceleration, deceleration)
            .unwrap_or_else(|error| {
                panic!("V={velocity} A={acceleration} B={deceleration} failed: {error:?}")
            });
        assert_eq!(profile.sample(Duration::ZERO).unwrap().progress(), 0.0);
        assert_eq!(profile.sample(profile.duration()).unwrap().progress(), 1.0);
    }
    for (velocity, acceleration, deceleration) in
        [(1e-300, 1.0, 1.0), (1.0, 1e-20, 1e-20), (1.0, 1e-300, 1.0)]
    {
        let error = TrapezoidalVelocityProfile::new(velocity, acceleration, deceleration)
            .err()
            .unwrap_or_else(|| {
                panic!("V={velocity} A={acceleration} B={deceleration} unexpectedly succeeded")
            });
        assert!(
            matches!(
                error,
                ProfileError::UnrepresentableDuration | ProfileError::NumericalFailure { .. }
            ),
            "V={velocity} A={acceleration} B={deceleration} returned {error:?}"
        );
    }
}

/**
 * Keep the final braking velocity proportional to the remaining nanoseconds.
 */
#[test]
fn long_profile_retains_velocity_until_the_final_nanosecond() {
    let profile = TrapezoidalVelocityProfile::new(1e-9, 1e-18, 1e-18).unwrap();
    let endpoint = profile.sample(profile.duration()).unwrap();
    let step = Duration::from_nanos(1);
    let before_endpoint = profile.sample(profile.duration() - step).unwrap();
    let expected_velocity = -endpoint.acceleration().unwrap() * step.as_secs_f64();
    let actual_velocity = before_endpoint.velocity().unwrap();
    assert!(
        (actual_velocity / expected_velocity - 1.0).abs() <= 4.0 * Scalar::EPSILON,
        "velocity one nanosecond before completion: {actual_velocity:e}, expected {expected_velocity:e}"
    );
    assert_eq!(before_endpoint.acceleration(), endpoint.acceleration());
    assert_eq!(endpoint.velocity(), Some(0.0));
}

/**
 * Keep progress ordered where a short final ramp follows a very long cruise.
 */
#[test]
fn long_cruise_joins_short_braking_without_regressing() {
    let profile = TrapezoidalVelocityProfile::new(1e-8, 0.02, 1.0).unwrap();
    let endpoint = profile.duration();
    let mut previous = 0.0;
    for nanos in (1..=64).rev() {
        let elapsed = endpoint - Duration::from_nanos(nanos);
        let progress = profile.sample(elapsed).unwrap().progress();
        assert!(progress >= previous, "progress regressed at {elapsed:?}");
        previous = progress;
    }
    assert!(previous < 1.0);
    assert_eq!(profile.sample(endpoint).unwrap().progress(), 1.0);
}

/**
 * Sample immediately around the triangular/trapezoidal transition.
 */
#[test]
fn profiles_near_the_triangular_transition_stay_coherent() {
    let cases: [(Scalar, Scalar); 3] = [(1.0, 4.0), (3.0, 5.0), (2.0, 2.0)];
    for (acceleration, deceleration) in cases {
        let lower = acceleration.min(deceleration);
        let upper = acceleration.max(deceleration);
        let triangle = lower.sqrt() * (2.0 / (1.0 + lower / upper)).sqrt();
        for factor in [1.0 - 1e-12, 1.0, 1.0 + 1e-12] {
            let profile =
                TrapezoidalVelocityProfile::new(triangle * factor, acceleration, deceleration)
                    .unwrap();
            let duration = profile.duration().as_secs_f64();
            let boundary = profile.acceleration_time();
            let before = profile
                .sample(Duration::from_secs_f64(boundary - 1e-9))
                .unwrap();
            let after = profile
                .sample(Duration::from_secs_f64(boundary + 1e-9))
                .unwrap();
            assert!((after.progress() - before.progress()).abs() < 1e-7);
            assert!((after.velocity().unwrap() - before.velocity().unwrap()).abs() < 1e-7);
            let mut previous = 0.0;
            for step in 0..=1000 {
                let sample = profile
                    .sample(Duration::from_secs_f64(duration * step as f64 / 1000.0))
                    .unwrap();
                assert!(sample.progress() >= previous - 1e-12);
                previous = sample.progress();
            }
            assert_eq!(profile.sample(profile.duration()).unwrap().progress(), 1.0);
        }
    }
}
