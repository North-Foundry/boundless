//! Regressions for finite updates near the limits of binary64 arithmetic.

use std::time::Duration;

use boundless_core::{AxisKinematicLimit, OnlineMotion, OnlineMotionError};

/**
 * Build a tracker with known finite derivative limits.
 */
fn tracker(position: f64, velocity: f64, acceleration: f64, jerk: f64) -> OnlineMotion {
    let limits =
        AxisKinematicLimit::new(Some(velocity), Some(acceleration), None, Some(jerk)).unwrap();
    OnlineMotion::new(position, limits).unwrap()
}

/**
 * The start and peak accelerations can sum to more than f64::MAX even
 * though the next state and the duration to the cap are representable.
 */
#[test]
fn large_ramp_finishes_without_intermediate_overflow() {
    let mut motion = tracker(0.0, 1e308, 1e308, 1e308);
    motion.tick(1e308, Duration::from_millis(900)).unwrap();
    let state = motion.tick(1e308, Duration::from_millis(100)).unwrap();
    assert!((state.acceleration / 1e308 - 1.0).abs() < 1e-14);
    assert!((state.velocity / 1e308 - 0.5).abs() < 1e-14);
    assert!((state.position / 1e308 - 1.0 / 6.0).abs() < 1e-14);
}

/**
 * Reverse between finite endpoints whose signed difference overflows.
 */
#[test]
fn large_reversal_stays_in_range() {
    let mut motion = tracker(1e308, 1e308, 1e308, 1e308);
    motion.tick(-1e308, Duration::from_secs(2)).unwrap();
    let state = motion.tick(1e308, Duration::from_secs(3)).unwrap();
    assert_eq!(state.velocity, 1e308);
    assert_eq!(state.acceleration, 0.0);
    assert!(state.position.abs() / 1e308 < 1e-14);
}

/**
 * Once settled, the next representable speed is reachable in under four
 * seconds even when one plateau increment rounds away individually.
 */
#[test]
fn small_plateau_increments_reach_the_adjacent_speed() {
    let mut motion = tracker(0.0, 2.0, 1e-16, 1e-16);
    motion
        .tick(1.0, Duration::from_secs(10_000_000_000_000_010))
        .unwrap();
    let target = 1.0_f64.next_up();
    for _ in 0..3 {
        motion.tick(target, Duration::from_secs(1)).unwrap();
    }
    // At 3 s the release still has (target - 1) / A - 2 seconds to go.
    let remaining = (target - 1.0) / 1e-16 - 2.0;
    assert!((motion.state().acceleration / 1e-16 - remaining).abs() < 1e-14);
    motion.tick(target, Duration::from_secs(1)).unwrap();
    assert_eq!(motion.state().velocity, target);
    assert_eq!(motion.state().acceleration, 0.0);
}

/**
 * Resolve a nanosecond partition of both jerk signs after a long ramp.
 */
#[test]
fn tiny_jerk_increments_accumulate_in_both_directions() {
    let mut motion = tracker(0.0, 1e9, 1.0, 1e-9);
    motion.tick(1e9, Duration::from_secs(500_000_000)).unwrap();
    for target in [1e9, 0.0] {
        let mut single = motion;
        let expected = single.tick(target, Duration::from_nanos(1000)).unwrap();
        for _ in 0..1000 {
            motion.tick(target, Duration::from_nanos(1)).unwrap();
        }
        assert!((motion.state().acceleration - expected.acceleration).abs() <= f64::EPSILON);
        assert!((motion.state().velocity - expected.velocity).abs() <= 1e-7);
    }
}

/**
 * Individual millisecond displacements below one ulp must accumulate
 * during sustained cruise at a large origin.
 */
#[test]
fn small_cruise_steps_accumulate_at_large_positions() {
    let mut motion = tracker(1e14, 1.0, 1.0, 1.0);
    let initial = motion.tick(1.0, Duration::from_secs(2)).unwrap();
    for _ in 0..1000 {
        motion.tick(1.0, Duration::from_millis(1)).unwrap();
    }
    assert_eq!(motion.state().position - initial.position, 1.0);
}

/**
 * Opposing jerk must move the velocity inward even when each individual
 * release-velocity update starts below half an ulp at the speed limit.
 */
#[test]
fn nanosecond_reversal_at_the_speed_limit() {
    for sign in [1.0, -1.0] {
        let mut motion = tracker(0.0, 1.0, 1.0, 1.0);
        motion.tick(sign, Duration::from_secs(3)).unwrap();
        for index in 1..=1000 {
            let state = motion.tick(-sign, Duration::from_nanos(1)).unwrap();
            let elapsed = f64::from(index) * 1e-9;
            assert!(state.velocity.abs() <= 1.0);
            assert!(
                (state.velocity - sign * (1.0 - 0.5 * elapsed * elapsed)).abs() <= f64::EPSILON
            );
            assert!((state.acceleration + sign * elapsed).abs() <= 1e-19);
        }
    }
}

/**
 * Even very small finite requests must survive the two sub-tick ramps.
 * The symmetric transition averages half the final velocity before cruise.
 */
#[test]
fn tiny_velocities_reach_cruise_within_one_tick() {
    for speed in [1e-14, -1e-30, 1e-150, -1e-300] {
        let mut motion = tracker(0.0, 1.0, 1.0, 1.0);
        let state = motion.tick(speed, Duration::from_millis(1)).unwrap();
        assert_eq!(state.velocity, speed);
        assert_eq!(state.acceleration, 0.0);
        assert!((state.position / speed - (0.001 - speed.abs().sqrt())).abs() < 1e-17);
    }
}

/**
 * A failed tick must preserve hidden rounding residuals as well as the
 * visible state. Compare subsequent ticks against an untouched copy.
 */
#[test]
fn rejected_ticks_preserve_the_continuation() {
    let mut motion = tracker(1e14, 1.0, 1.0, 1.0);
    motion.tick(1.0, Duration::from_secs(3)).unwrap();
    let period = Duration::from_nanos(1);
    motion.tick(-1.0, period).unwrap();
    let mut control = motion;
    for (target, dt, error) in [
        (0.0, Duration::ZERO, OnlineMotionError::ZeroTimestep),
        (f64::NAN, period, OnlineMotionError::NonFiniteInput),
        (f64::NEG_INFINITY, period, OnlineMotionError::NonFiniteInput),
    ] {
        assert_eq!(motion.tick(target, dt), Err(error));
        assert_eq!(motion.state(), control.state());
    }
    for _ in 0..1000 {
        assert_eq!(motion.tick(-1.0, period), control.tick(-1.0, period));
    }
}

/**
 * A jerk increment below even the smallest subnormal cannot be carried.
 * Report the unrepresentable transition instead of succeeding at rest.
 */
#[test]
fn underflowing_jerk_step_is_transactional() {
    let mut motion = tracker(0.0, 1.0, 1.0, f64::from_bits(1));
    let before = motion.state();
    assert_eq!(
        motion.tick(1.0, Duration::from_nanos(1)),
        Err(OnlineMotionError::NumericalFailure)
    );
    assert_eq!(motion.state(), before);
}

/**
 * Reject a release step that cannot change even the acceleration residual.
 */
#[test]
fn underflowing_release_step_is_transactional() {
    let mut motion = tracker(0., 1., 1., 1e-320);
    let before = motion.tick(1., Duration::from_secs(1)).unwrap();
    assert!(before.acceleration > 0.);
    let mut continuation = motion;
    assert_eq!(
        motion.tick(0., Duration::from_nanos(1)),
        Err(OnlineMotionError::NumericalFailure)
    );
    assert_eq!(motion.state(), before);
    assert_eq!(
        motion.tick(0., Duration::from_secs(2)),
        continuation.tick(0., Duration::from_secs(2))
    );
}
