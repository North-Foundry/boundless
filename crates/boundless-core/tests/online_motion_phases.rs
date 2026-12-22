use std::time::Duration;

use boundless_core::{AxisKinematicLimit, OnlineMotion, OnlineMotionState};

const EPS: f64 = 2e-12;

/**
 * Integrate a constant jerk directly in position, velocity and acceleration.
 */
fn integrate(state: OnlineMotionState, jerk: f64, seconds: f64) -> OnlineMotionState {
    OnlineMotionState {
        position: state.position
            + state.velocity * seconds
            + state.acceleration * seconds.powi(2) / 2.0
            + jerk * seconds.powi(3) / 6.0,
        velocity: state.velocity + state.acceleration * seconds + jerk * seconds.powi(2) / 2.0,
        acceleration: state.acceleration + jerk * seconds,
    }
}

/**
 * Evaluate a manually specified sequence of jerk phases at elapsed milliseconds.
 */
fn reference(
    mut state: OnlineMotionState,
    phases: &[(u64, f64)],
    mut ms: u64,
) -> OnlineMotionState {
    for &(duration, jerk) in phases {
        let elapsed = ms.min(duration);
        state = integrate(state, jerk, elapsed as f64 / 1000.0);
        ms -= elapsed;
        if ms == 0 {
            return state;
        }
    }
    panic!("sample exceeds reference duration");
}

/**
 * Compare all three observables against the independent integral.
 */
fn compare(actual: OnlineMotionState, expected: OnlineMotionState) {
    for (a, b) in [
        (actual.position, expected.position),
        (actual.velocity, expected.velocity),
        (actual.acceleration, expected.acceleration),
    ] {
        assert!((a - b).abs() <= EPS, "{actual:?} != {expected:?}");
    }
}

/**
 * Check every phase boundary and interior using both single and partitioned ticks.
 */
fn check_phases(seed: OnlineMotion, target: f64, phases: &[(u64, f64)], samples: &[u64]) {
    let mut partitioned = seed;
    let mut previous = 0;
    for &ms in samples {
        let expected = reference(seed.state(), phases, ms);
        let mut single = seed;
        let actual = single.tick(target, Duration::from_millis(ms)).unwrap();
        compare(actual, expected);
        let split = partitioned
            .tick(target, Duration::from_millis(ms - previous))
            .unwrap();
        compare(split, expected);
        assert!(actual.velocity.abs() <= 4.0 + EPS);
        assert!(actual.acceleration.abs() <= 2.0 + EPS);
        assert!(
            (split.acceleration - reference(seed.state(), phases, previous).acceleration).abs()
                <= 4.0 * (ms - previous) as f64 / 1000.0 + EPS
        );
        previous = ms;
    }
}

/**
 * A reversal releases, ramps, holds, releases and coasts within one tick.
 * The smaller deceleration cap is 2 despite the acceleration limit of 3.
 */
#[test]
fn five_phase_reversal() {
    let limits = AxisKinematicLimit::new(Some(4.0), Some(3.0), Some(2.0), Some(4.0)).unwrap();
    for direction in [-1.0, 1.0] {
        let mut seed = OnlineMotion::new(0.0, limits).unwrap();
        let initial = seed
            .tick(direction * 4.0, Duration::from_millis(250))
            .unwrap();
        compare(
            initial,
            integrate(
                OnlineMotionState {
                    position: 0.0,
                    velocity: 0.0,
                    acceleration: 0.0,
                },
                direction * 4.0,
                0.25,
            ),
        );

        // Release ends at 250 ms with speed 0.25. The opposite ramp adds
        // speed 1 in the new direction; holding for 1.625 s reaches 4.
        let phases = [
            (250, -direction * 4.0),
            (500, -direction * 4.0),
            (1625, 0.0),
            (500, direction * 4.0),
            (1125, 0.0),
        ];
        check_phases(
            seed,
            -direction * 40.0,
            &phases,
            &[125, 250, 500, 750, 1500, 2375, 2600, 2875, 4000],
        );
        let end = seed
            .tick(-direction * 40.0, Duration::from_secs(4))
            .unwrap();
        compare(end, reference(initial, &phases, 4000));
        assert_eq!(end.velocity, -direction * 4.0);
        assert_eq!(end.acceleration, 0.0);
    }
}

/**
 * A triangular transition switches jerk below the acceleration cap.
 */
#[test]
fn triangular_transition() {
    let limits = AxisKinematicLimit::new(Some(4.0), Some(3.0), Some(2.0), Some(4.0)).unwrap();
    let seed = OnlineMotion::new(0.0, limits).unwrap();
    let phases = [(250, 4.0), (250, -4.0), (500, 0.0)];
    check_phases(seed, 0.25, &phases, &[125, 250, 375, 500, 1000]);
    let mut motion = seed;
    let end = motion.tick(0.25, Duration::from_secs(1)).unwrap();
    assert_eq!(end.velocity, 0.25);
    assert_eq!(end.acceleration, 0.0);
}

/**
 * Compress the five-phase transition into one nominal millisecond.
 * Check both sides of each switch to nanosecond resolution. Velocity is
 * unchanged by time scaling, position and acceleration scale inversely.
 */
#[test]
fn switches_inside_one_millisecond() {
    let scale = 4000.0;
    let limits = AxisKinematicLimit::new(
        Some(4.0),
        Some(2.0 * scale),
        Some(3.0 * scale),
        Some(4.0 * scale * scale),
    )
    .unwrap();
    let mut seed = OnlineMotion::new(0.0, limits).unwrap();
    seed.tick(4.0, Duration::from_nanos(62_500)).unwrap();
    let mut expected = seed.state();
    let mut start = 0;
    for (duration, jerk) in [
        (62_500, -4.0),
        (125_000, -4.0),
        (406_250, 0.0),
        (125_000, 4.0),
        (281_250, 0.0),
    ] {
        let jerk = jerk * scale * scale;
        for offset in [1, duration / 2, duration - 1, duration] {
            let time = Duration::from_nanos(offset).as_secs_f64();
            let reference = integrate(expected, jerk, time);
            let mut probe = seed;
            let state = probe
                .tick(-4.0, Duration::from_nanos(start + offset))
                .unwrap();
            assert!(state.velocity.abs() <= 4.0);
            assert!(state.acceleration.abs() <= 2.0 * scale);
            assert!(
                (state.acceleration - expected.acceleration).abs()
                    <= 4.0 * scale * scale * time + EPS * scale
            );
            assert!((state.velocity - reference.velocity).abs() <= EPS);
            assert!((state.position - reference.position).abs() <= EPS / scale);
            assert!((state.acceleration - reference.acceleration).abs() <= EPS * scale);
        }
        expected = integrate(expected, jerk, Duration::from_nanos(duration).as_secs_f64());
        start += duration;
    }
    assert_eq!(start, 1_000_000);
}
