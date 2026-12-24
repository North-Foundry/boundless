use std::time::Duration;

use boundless_core::{
    AxisKinematicLimit, AxisKinematicLimits, AxisSpace, LinearPath, OnlineMotionState,
    ReactiveLinearPath,
};

const PERIOD: Duration = Duration::from_millis(1);
const TOLERANCE: f64 = 1e-9;

/**
 * Construct a complete set of derivative limits in axis units.
 */
fn limit(velocity: f64, acceleration: f64, deceleration: f64, jerk: f64) -> AxisKinematicLimit {
    AxisKinematicLimit::new(
        Some(velocity),
        Some(acceleration),
        Some(deceleration),
        Some(jerk),
    )
    .unwrap()
}

/**
 * Construct a one-dimensional reactive line with explicit limits.
 */
fn line(start: f64, target: f64, limits: AxisKinematicLimit) -> ReactiveLinearPath {
    let space = AxisSpace::builder().linear("X").build().unwrap();
    let path = LinearPath::new(
        space.position([start]).unwrap(),
        space.position([target]).unwrap(),
    )
    .unwrap();
    let limits = AxisKinematicLimits::new(space, [limits]).unwrap();
    ReactiveLinearPath::new(path, &limits).unwrap()
}

/**
 * Compare finite values with an absolute tolerance.
 */
fn close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() <= TOLERANCE,
        "{actual} != {expected}"
    );
}

/**
 * Advance a fixed tick and check the published scalar state and path bounds.
 */
fn step(motion: &mut ReactiveLinearPath, request: f64) -> OnlineMotionState {
    let previous = motion.state();
    let state = motion
        .tick(request, PERIOD)
        .unwrap_or_else(|error| panic!("tick failed from {previous:?} for {request}: {error}"));
    assert_eq!(motion.state(), state);
    assert!(state.position >= -TOLERANCE);
    assert!(state.position <= motion.length().value() + TOLERANCE);
    let limits = motion.limits();
    assert!(state.velocity.abs() <= limits.max_velocity().unwrap() + TOLERANCE);
    assert!(state.acceleration.abs() <= limits.max_acceleration().unwrap() + TOLERANCE);
    assert!(
        (state.acceleration - previous.acceleration).abs()
            <= limits.max_jerk().unwrap() * PERIOD.as_secs_f64() + TOLERANCE
    );
    state
}

/**
 * Hold a request for enough fixed ticks to settle at an endpoint.
 */
fn hold(motion: &mut ReactiveLinearPath, request: f64) {
    for _ in 0..15_000 {
        step(motion, request);
    }
}

/**
 * Push against both endpoints, leave each one, and verify exact resting states.
 */
#[test]
fn endpoints_hold_and_release_in_both_directions() {
    let mut motion = line(12.0, 2.0, limit(4.0, 8.0, 6.0, 40.0));
    assert_eq!(motion.length().value(), 10.0);
    assert_eq!(motion.limits().max_acceleration(), Some(6.0));
    assert_eq!(motion.axes()[0].position, 12.0);
    assert_eq!(motion.state().position, 0.0);

    hold(&mut motion, -20.0);
    assert_eq!(motion.state().position, 0.0);
    assert_eq!(motion.state().velocity, 0.0);
    assert_eq!(motion.state().acceleration, 0.0);
    assert_eq!(motion.axes()[0].position, 12.0);

    hold(&mut motion, 20.0);
    assert_eq!(motion.state().position, 10.0);
    assert_eq!(motion.state().velocity, 0.0);
    assert_eq!(motion.state().acceleration, 0.0);
    assert_eq!(motion.axes()[0].position, 2.0);

    hold(&mut motion, 20.0);
    assert_eq!(motion.axes()[0].position, 2.0);
    hold(&mut motion, -20.0);
    assert_eq!(motion.state().position, 0.0);
    assert_eq!(motion.axes()[0].position, 12.0);
}

/**
 * Check signed projection and the tightest derivative bounds on an oblique line.
 */
#[test]
fn mixed_sign_axes_use_nonuniform_limits() {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()
        .unwrap();
    let path = LinearPath::new(
        space.position([1.0, 20.0, -3.0]).unwrap(),
        space.position([7.0, 12.0, -3.0]).unwrap(),
    )
    .unwrap();
    let limits = AxisKinematicLimits::new(
        space,
        [
            limit(3.0, 12.0, 6.0, 60.0),
            limit(8.0, 4.0, 10.0, 16.0),
            AxisKinematicLimit::default(),
        ],
    )
    .unwrap();
    let mut motion = ReactiveLinearPath::new(path, &limits).unwrap();
    close(motion.length().value(), 10.0);
    let projected = motion.limits();
    close(projected.max_velocity().unwrap(), 5.0);
    close(projected.max_acceleration().unwrap(), 5.0);
    close(projected.max_jerk().unwrap(), 20.0);

    for request in [12.0, -12.0] {
        for _ in 0..6000 {
            let state = step(&mut motion, request);
            let axes = motion.axes();
            close(axes[0].position, 1.0 + 0.6 * state.position);
            close(axes[1].position, 20.0 - 0.8 * state.position);
            close(axes[2].position, -3.0);
            close(axes[0].velocity, 0.6 * state.velocity);
            close(axes[1].velocity, -0.8 * state.velocity);
            close(axes[0].acceleration, 0.6 * state.acceleration);
            close(axes[1].acceleration, -0.8 * state.acceleration);
            assert_eq!(axes[2].velocity, 0.0);
            assert_eq!(axes[2].acceleration, 0.0);
        }
    }
    assert_eq!(motion.state().position, 0.0);
}

/**
 * Reverse while acceleration is positive, then retarget near the far endpoint.
 */
#[test]
fn reversal_and_retargeting_preserve_motion_continuity() {
    let mut motion = line(0.0, 20.0, limit(4.0, 8.0, 8.0, 40.0));
    for _ in 0..100 {
        step(&mut motion, 4.0);
    }
    let before = motion.state();
    assert!(before.acceleration > 0.0);
    let reversed = step(&mut motion, -4.0);
    assert!(reversed.velocity > before.velocity);
    assert!(reversed.acceleration < before.acceleration);
    hold(&mut motion, -4.0);
    assert_eq!(motion.state().position, 0.0);

    for _ in 0..20_000 {
        let state = step(&mut motion, 4.0);
        if state.position >= 19.0 {
            break;
        }
    }
    let near_end = motion.state();
    assert!(near_end.position >= 19.0 && near_end.position < 20.0);
    hold(&mut motion, -4.0);
    assert_eq!(motion.state().position, 0.0);
    assert_eq!(motion.state().velocity, 0.0);
}

/**
 * Reject stationary, incompatible and unsupported geometry and incomplete limits.
 */
#[test]
fn invalid_geometry_and_missing_limits_are_rejected() {
    let space = AxisSpace::builder().linear("X").build().unwrap();
    let other = AxisSpace::builder().linear("Y").build().unwrap();
    assert!(
        LinearPath::new(
            space.position([0.0]).unwrap(),
            other.position([1.0]).unwrap()
        )
        .is_err()
    );
    let stationary = LinearPath::new(
        space.position([1.0]).unwrap(),
        space.position([1.0]).unwrap(),
    )
    .unwrap();
    let complete = AxisKinematicLimits::new(space.clone(), [limit(1.0, 1.0, 1.0, 1.0)]).unwrap();
    assert!(ReactiveLinearPath::new(stationary, &complete).is_err());

    for incomplete in [
        AxisKinematicLimit::new(None, Some(1.0), None, Some(1.0)).unwrap(),
        AxisKinematicLimit::new(Some(1.0), None, None, Some(1.0)).unwrap(),
        AxisKinematicLimit::new(Some(1.0), Some(1.0), None, None).unwrap(),
    ] {
        let path = LinearPath::new(
            space.position([0.0]).unwrap(),
            space.position([1.0]).unwrap(),
        )
        .unwrap();
        let limits = AxisKinematicLimits::new(space.clone(), [incomplete]).unwrap();
        assert!(ReactiveLinearPath::new(path, &limits).is_err());
    }

    let path = LinearPath::new(
        space.position([0.0]).unwrap(),
        space.position([1.0]).unwrap(),
    )
    .unwrap();
    let wrong = AxisKinematicLimits::new(other, [limit(1.0, 1.0, 1.0, 1.0)]).unwrap();
    assert!(ReactiveLinearPath::new(path, &wrong).is_err());

    let mixed = AxisSpace::builder()
        .linear("X")
        .rotary("A")
        .build()
        .unwrap();
    let path = LinearPath::new(
        mixed.position([0.0, 0.0]).unwrap(),
        mixed.position([1.0, 1.0]).unwrap(),
    )
    .unwrap();
    let limits = AxisKinematicLimits::new(mixed, [limit(1.0, 1.0, 1.0, 1.0); 2]).unwrap();
    assert!(ReactiveLinearPath::new(path, &limits).is_err());
}

/**
 * Preserve the last committed state on invalid ticks and represented endpoints
 * at a large coordinate origin.
 */
#[test]
fn invalid_ticks_and_translated_geometry() {
    let origin = 1e12;
    let mut motion = line(origin, origin + 2.0, limit(2.0, 4.0, 4.0, 20.0));
    let state = motion.state();
    let axes = motion.axes().to_vec();
    for request in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(motion.tick(request, PERIOD).is_err());
        assert_eq!(motion.state(), state);
        assert_eq!(motion.axes(), axes);
    }
    assert!(motion.tick(1.0, Duration::ZERO).is_err());
    assert_eq!(motion.state(), state);
    assert_eq!(motion.axes(), axes);
    hold(&mut motion, 2.0);
    assert_eq!(motion.axes()[0].position, origin + 2.0);
    hold(&mut motion, -2.0);
    assert_eq!(motion.axes()[0].position, origin);
}

/**
 * Require limits on every moving axis, including axes after the first.
 */
#[test]
fn missing_limits_on_a_later_moving_axis() {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    for incomplete in [
        AxisKinematicLimit::new(None, Some(2.0), None, Some(4.0)).unwrap(),
        AxisKinematicLimit::new(Some(2.0), None, None, Some(4.0)).unwrap(),
        AxisKinematicLimit::new(Some(2.0), Some(2.0), None, None).unwrap(),
    ] {
        let path = LinearPath::new(
            space.position([0.0, 0.0]).unwrap(),
            space.position([3.0, -4.0]).unwrap(),
        )
        .unwrap();
        let limits =
            AxisKinematicLimits::new(space.clone(), [limit(2.0, 2.0, 2.0, 4.0), incomplete])
                .unwrap();
        assert!(ReactiveLinearPath::new(path, &limits).is_err());
    }
}

/**
 * Reject finite endpoints whose displacement cannot be represented.
 */
#[test]
fn unrepresentable_geometry_is_rejected() {
    let space = AxisSpace::builder().linear("X").build().unwrap();
    let path = LinearPath::new(
        space.position([-f64::MAX]).unwrap(),
        space.position([f64::MAX]).unwrap(),
    )
    .unwrap();
    let limits = AxisKinematicLimits::new(space, [limit(1.0, 1.0, 1.0, 1.0)]).unwrap();
    assert!(ReactiveLinearPath::new(path, &limits).is_err());
}

/**
 * Exercise the exponent fallback without exceeding the fixed probe budget.
 */
#[test]
fn tiny_line_reaches_its_endpoint_in_a_long_tick() {
    let length = 1e-150;
    let mut motion = line(0., length, limit(4., 8., 8., 40.));
    let (state, probes) = motion
        .tick_with_bisections(4., Duration::from_secs(1))
        .unwrap();
    assert!((97..=160).contains(&probes.unwrap()));
    assert_eq!(state.position, length);
    assert_eq!((state.velocity, state.acceleration), (0., 0.));
}

/**
 * Reproduce the CNC endpoint-braking workload at scalar level. The measured
 * tick starts in cruise and has to find the boundary switch within the tick.
 */
#[test]
fn endpoint_braking_reports_bisection_work() {
    let space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let length = 0.0405;
    let path = LinearPath::new(
        space.position([0.0, 0.0]).unwrap(),
        space.position([length * 0.6, length * 0.8]).unwrap(),
    )
    .unwrap();
    let limits = AxisKinematicLimits::new(
        space,
        [
            limit(0.6, 60.0, 60.0, 6000.0),
            limit(0.8, 80.0, 80.0, 8000.0),
        ],
    )
    .unwrap();
    let mut motion = ReactiveLinearPath::new(path, &limits).unwrap();
    close(motion.length().value(), length);
    close(motion.limits().max_velocity().unwrap(), 1.0);
    close(motion.limits().max_acceleration().unwrap(), 100.0);
    close(motion.limits().max_jerk().unwrap(), 10_000.0);
    for _ in 0..40 {
        motion.tick(1.0, PERIOD).unwrap();
    }
    let before = motion.state();
    close(
        0.6 * motion.axes()[0].velocity + 0.8 * motion.axes()[1].velocity,
        1.0,
    );
    assert_eq!(before.acceleration, 0.0);
    let (after, probes) = motion.tick_with_bisections(1.0, PERIOD).unwrap();
    close(before.velocity, 1.0);
    let probes = probes.expect("braking began during the measured tick");
    assert!((1..=160).contains(&probes));
    close(after.velocity, 1.0 - 0.00125);
    assert_eq!(probes, 1);
    // The following tick already starts on the braking boundary.
    let (_, probes) = motion.tick_with_bisections(1.0, PERIOD).unwrap();
    assert_eq!(probes, None);
}
