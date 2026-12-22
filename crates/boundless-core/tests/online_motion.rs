use std::time::Duration;

use boundless_core::{AxisKinematicLimit, OnlineMotion, OnlineMotionError, OnlineMotionState};

const VELOCITY: f64 = 4.0;
const ACCELERATION: f64 = 8.0;
const JERK: f64 = 40.0;
const DT: f64 = 0.001;
const EPS: f64 = 1e-10;

/**
 * Build the limits used by the deterministic one millisecond samples.
 */
fn limits() -> AxisKinematicLimit {
    AxisKinematicLimit::new(Some(VELOCITY), Some(ACCELERATION), None, Some(JERK)).unwrap()
}

/**
 * Advance one tick and check bounds implied by bounded continuous jerk.
 */
fn step(motion: &mut OnlineMotion, target: f64) -> OnlineMotionState {
    let before = motion.state();
    let after = motion.tick(target, Duration::from_millis(1)).unwrap();
    assert_eq!(motion.state(), after);
    assert!(after.velocity.abs() <= VELOCITY);
    assert!(after.acceleration.abs() <= ACCELERATION);
    assert!((after.acceleration - before.acceleration).abs() <= JERK * DT + EPS);
    let predicted_velocity = before.velocity + before.acceleration * DT;
    let predicted_position =
        before.position + before.velocity * DT + 0.5 * before.acceleration * DT * DT;
    assert!((after.velocity - predicted_velocity).abs() <= JERK * DT * DT / 2.0 + EPS);
    assert!((after.position - predicted_position).abs() <= JERK * DT.powi(3) / 6.0 + EPS);
    after
}

/**
 * Hold a request long enough to reach its exact velocity and cruise.
 */
fn settle(motion: &mut OnlineMotion, request: f64, expected: f64) {
    for _ in 0..4000 {
        step(motion, request);
    }
    let settled = motion.state();
    assert_eq!(settled.velocity, expected);
    assert_eq!(settled.acceleration, 0.0);
    for _ in 0..20 {
        let next = step(motion, request);
        assert_eq!(next.velocity, expected);
        assert_eq!(next.acceleration, 0.0);
    }
}

/**
 * Exercise rest, both directions, saturation, cruise and full reversals.
 */
#[test]
fn rest_cruise_and_reversal() {
    let mut motion = OnlineMotion::new(12.0, limits()).unwrap();
    let initial = motion.state();
    assert_eq!(initial.position, 12.0);
    assert_eq!(initial.velocity, 0.0);
    assert_eq!(initial.acceleration, 0.0);
    settle(&mut motion, 0.0, 0.0);
    assert_eq!(motion.state().position, initial.position);
    settle(&mut motion, 2.0, 2.0);
    settle(&mut motion, -20.0, -VELOCITY);
    settle(&mut motion, 20.0, VELOCITY);
    settle(&mut motion, 0.0, 0.0);
}

/**
 * Retarget during acceleration and again during braking, then settle.
 */
#[test]
fn retarget_with_momentum() {
    let mut motion = OnlineMotion::new(0.0, limits()).unwrap();
    for _ in 0..150 {
        step(&mut motion, 4.0);
    }
    let before = motion.state();
    assert!(before.acceleration > 0.0);
    // Even maximum opposing jerk must initially increase velocity.
    let first = step(&mut motion, -2.0);
    assert!(first.velocity > before.velocity);
    assert!((first.acceleration - (before.acceleration - JERK * DT)).abs() < EPS);
    for _ in 1..250 {
        step(&mut motion, -2.0);
    }
    let braking = motion.state();
    assert!(braking.acceleration < 0.0);
    let next = step(&mut motion, 2.0);
    assert!(next.velocity < braking.velocity);
    assert!(next.acceleration > braking.acceleration);
    for _ in 1..100 {
        step(&mut motion, 0.5);
    }
    for index in 0..1200 {
        let target = [3.0, -3.0, 0.0, 1.0][(index / 37) % 4];
        step(&mut motion, target);
    }
    settle(&mut motion, -1.25, -1.25);
}

/**
 * The symmetric transition from rest travels at half its final speed on
 * average. Compare a long tick to 1 ms samples on both sides of the cap.
 */
#[test]
fn analytic_transitions_and_coasting_match_partitioned_ticks() {
    for (target, transition_seconds) in [(0.4, 0.2), (-1.6, 0.4), (4.0, 0.7)] {
        let mut single = OnlineMotion::new(0.0, limits()).unwrap();
        let mut partitioned = single;
        let end = single.tick(target, Duration::from_secs(2)).unwrap();
        assert_eq!(end.velocity, target);
        assert_eq!(end.acceleration, 0.0);
        assert!((end.position - target * (2.0 - transition_seconds / 2.0)).abs() < EPS);
        for _ in 0..2000 {
            step(&mut partitioned, target);
        }
        assert!((partitioned.state().position - end.position).abs() < EPS);
        assert_eq!(partitioned.state().velocity, end.velocity);
        assert_eq!(partitioned.state().acceleration, end.acceleration);
    }
}

/**
 * One long reversal can span release of the original acceleration, rise,
 * plateau, final release and cruise. Check all five phases against short ticks.
 */
#[test]
fn reversal_can_cross_all_phases_in_one_tick() {
    let mut motion = OnlineMotion::new(1.0, limits()).unwrap();
    for _ in 0..100 {
        step(&mut motion, VELOCITY);
    }
    let mut split = motion;
    let end = motion.tick(-VELOCITY, Duration::from_secs(2)).unwrap();
    for _ in 0..2000 {
        step(&mut split, -VELOCITY);
    }
    assert_eq!(end.velocity, -VELOCITY);
    assert_eq!(end.acceleration, 0.0);
    assert!((end.position - split.state().position).abs() < EPS);
}

/**
 * A rounded peak just above the cap must not generate a spurious hold
 * that would take the release velocity beyond the configured maximum.
 */
#[test]
fn triangular_boundary_at_the_velocity_limit() {
    let acceleration = 3.0_f64 / 7.0;
    let jerk = 18.6;
    let threshold = acceleration * acceleration / jerk;
    for speed in [threshold.next_down(), threshold, threshold.next_up()] {
        let limits =
            AxisKinematicLimit::new(Some(speed), Some(acceleration), None, Some(jerk)).unwrap();
        let mut motion = OnlineMotion::new(0.0, limits).unwrap();
        let end = motion.tick(speed, Duration::from_millis(100)).unwrap();
        assert_eq!(end.velocity, speed);
        assert_eq!(end.acceleration, 0.0);
    }
}

/**
 * Exercise consecutive retargeting at the nominal period and a sustained stop.
 */
#[test]
fn repeated_requests_settle_without_residual_drift() {
    let mut motion = OnlineMotion::new(-1.0, limits()).unwrap();
    for tick in 0..50_000 {
        let request = ((tick * 7919) % 1001 - 500) as f64 / 100.0;
        step(&mut motion, request);
    }
    settle(&mut motion, 0.0, 0.0);
    let stopped = motion.state();
    for _ in 0..1000 {
        assert_eq!(step(&mut motion, 0.0), stopped);
    }
}

/**
 * Apply the smaller deceleration limit symmetrically in both directions.
 */
#[test]
fn deceleration_restricts_acceleration() {
    let restricted = limits().with_deceleration(3.0).unwrap();
    let mut motion = OnlineMotion::new(0.0, restricted).unwrap();
    for target in [4.0, -4.0, 0.0] {
        for _ in 0..4000 {
            assert!(step(&mut motion, target).acceleration.abs() <= 3.0 + EPS);
        }
        assert_eq!(motion.state().velocity, target);
        assert_eq!(motion.state().acceleration, 0.0);
    }
}

/**
 * Reject incomplete limits and invalid positions and preserve state on bad ticks.
 */
#[test]
fn invalid_inputs_are_transactional() {
    for invalid in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(limits().with_velocity(invalid).is_err());
        assert!(limits().with_acceleration(invalid).is_err());
        assert!(limits().with_jerk(invalid).is_err());
    }
    for missing in 0..3 {
        let mut values = [Some(VELOCITY), Some(ACCELERATION), Some(JERK)];
        values[missing] = None;
        let incomplete = AxisKinematicLimit::new(values[0], values[1], None, values[2]).unwrap();
        assert_eq!(
            OnlineMotion::new(0.0, incomplete).unwrap_err(),
            OnlineMotionError::MissingLimits
        );
    }
    for position in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(OnlineMotion::new(position, limits()).is_err());
    }
    let mut motion = OnlineMotion::new(0.0, limits()).unwrap();
    step(&mut motion, 2.0);
    let before = motion.state();
    assert_eq!(
        motion.tick(1.0, Duration::ZERO),
        Err(OnlineMotionError::ZeroTimestep)
    );
    assert_eq!(motion.state(), before);
    for target in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            motion.tick(target, Duration::from_millis(1)),
            Err(OnlineMotionError::NonFiniteInput)
        );
        assert_eq!(motion.state(), before);
    }
    step(&mut motion, 2.0);

    let large = AxisKinematicLimit::new(Some(1e300), Some(1e300), None, Some(1e300)).unwrap();
    let mut motion = OnlineMotion::new(0.0, large).unwrap();
    let initial = motion.state();
    assert_eq!(
        motion.tick(1e300, Duration::MAX),
        Err(OnlineMotionError::NumericalFailure)
    );
    assert_eq!(motion.state(), initial);
}
