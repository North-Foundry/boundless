use std::time::Duration;

use boundless_sdk::{MotionProfile, ProfileError, ProgressConstraints, Scalar};
use boundless_standard::SCurveProfile;

// Seven polynomial integrations, cumulative floating-point phase times and
// independent evaluation orders each contribute rounding. Derivative bounds
// are scaled by the derivative's own limit, with no unit-sized absolute floor.
const ROUNDING: Scalar = 128.0 * Scalar::EPSILON;
const TICK: Scalar = 1.0e-9;

#[derive(Clone, Copy)]
pub(super) struct State {
    pub(super) progress: Scalar,
    pub(super) velocity: Scalar,
    pub(super) acceleration: Scalar,
}

impl State {
    /**
     * Integrate a constant jerk polynomial from its initial state.
     */
    pub(super) fn advance(self, seconds: Scalar, jerk: Scalar) -> Self {
        let acceleration_change = jerk * seconds;
        Self {
            progress: self.progress
                + seconds
                    * (self.velocity
                        + seconds * (self.acceleration / 2.0 + acceleration_change / 6.0)),
            velocity: self.velocity + seconds * (self.acceleration + acceleration_change / 2.0),
            acceleration: self.acceleration + acceleration_change,
        }
    }
}

/**
 * Compare independent calculations with a dimensionally matched rounding scale.
 */
pub(super) fn assert_close(actual: Scalar, expected: Scalar, scale: Scalar, quantity: &str) {
    assert!(
        actual.is_finite() && (actual - expected).abs() <= ROUNDING * scale,
        "{quantity}: {actual:.17e} vs {expected:.17e}, scale {scale:.17e}"
    );
}

/**
 * Check the public logical endpoints and the exact boundary derivative contract.
 */
pub(super) fn check_endpoints(profile: &SCurveProfile, entry: Scalar, exit: Scalar) {
    let duration = profile.duration();
    assert!(!duration.is_zero());
    let initial = profile.sample(Duration::ZERO).unwrap();
    let terminal = profile.sample(duration).unwrap();
    assert_eq!(
        (
            initial.progress(),
            initial.velocity(),
            initial.acceleration()
        ),
        (0.0, Some(entry), Some(0.0))
    );
    assert_eq!(
        (
            terminal.progress(),
            terminal.velocity(),
            terminal.acceleration()
        ),
        (1.0, Some(exit), Some(0.0))
    );
    if let Some(after) = duration.checked_add(Duration::from_nanos(1)) {
        assert!(matches!(
            profile.sample(after),
            Err(ProfileError::ElapsedOutOfRange { .. })
        ));
    }
}

/**
 * Integrate each exposed phase and check analytical derivative extrema.
 * The phase's interior jerk sample supplies its coefficient. Standard even
 * slots contain the jerk ramps. A hold or cruise shorter than a logical tick
 * can be integrated with its known zero jerk even when it has no interior tick.
 * Windows shorter than a tick with nonzero jerk use separate closed-form tests.
 */
pub(super) fn check_profile(
    profile: &SCurveProfile,
    limits: &ProgressConstraints,
    entry: Scalar,
    exit: Scalar,
) -> ([Scalar; 7], [Scalar; 7]) {
    check_endpoints(profile, entry, exit);
    let velocity_cap = limits.max_velocity().unwrap();
    let acceleration_cap = limits.max_acceleration().unwrap();
    let braking_cap = limits.max_deceleration().unwrap();
    let jerk_cap = limits.max_jerk().unwrap();
    let duration = profile.duration();
    let all_seconds = duration.as_secs_f64();
    let times = profile.phase_durations();
    let mut time = 0.0;
    let mut state = State {
        progress: 0.0,
        velocity: entry,
        acceleration: 0.0,
    };
    let mut progress = [0.0; 7];
    let mut speed = [0.0; 7];
    for (index, seconds) in times.into_iter().enumerate() {
        assert!(
            seconds.is_finite() && seconds >= 0.0,
            "phase {index}: {times:?}"
        );
        let end = time + seconds;
        let jerk = if seconds == 0.0 {
            0.0
        } else if let Some(tick) = interior_tick(time, end, time.midpoint(end)) {
            profile.sample(tick).unwrap().jerk().expect("interior jerk")
        } else {
            assert!(index % 2 == 1, "unobservable jerk ramp {index}: {times:?}");
            0.0
        };
        assert!(jerk.is_finite() && jerk.abs() <= jerk_cap * (1.0 + ROUNDING));
        let next = state.advance(seconds, jerk);

        for acceleration in [state.acceleration, next.acceleration] {
            assert!(acceleration >= -braking_cap * (1.0 + ROUNDING));
            assert!(acceleration <= acceleration_cap * (1.0 + ROUNDING));
        }
        let mut velocities = [state.velocity, next.velocity, next.velocity];
        if jerk != 0.0 {
            let extremum = -state.acceleration / jerk;
            if extremum > 0.0 && extremum < seconds {
                velocities[2] = state.advance(extremum, jerk).velocity;
            }
        }
        for velocity in velocities {
            assert!(
                (-ROUNDING * velocity_cap..=velocity_cap * (1.0 + ROUNDING)).contains(&velocity)
            );
        }
        assert!(next.progress >= state.progress - ROUNDING && next.progress <= 1.0 + ROUNDING);
        for at in [time + TICK, time.midpoint(end), end - TICK] {
            if let Some(tick) = interior_tick(time, end, at).filter(|tick| *tick < duration) {
                let actual = profile.sample(tick).unwrap();
                let expected = state.advance(tick.as_secs_f64() - time, jerk);
                assert_close(
                    actual.progress(),
                    expected.progress,
                    1.0,
                    "phase sample progress",
                );
                assert_close(
                    actual.velocity().unwrap(),
                    expected.velocity,
                    velocity_cap,
                    "phase sample velocity",
                );
                assert_close(
                    actual.acceleration().unwrap(),
                    expected.acceleration,
                    acceleration_cap.max(braking_cap),
                    "phase sample acceleration",
                );
                assert_close(actual.jerk().unwrap(), jerk, jerk_cap, "phase sample jerk");
            }
        }
        if let Ok(join) = Duration::try_from_secs_f64(end)
            && join.as_secs_f64() == end
            && join <= duration
        {
            let actual = profile.sample(join).unwrap();
            assert_close(actual.progress(), next.progress, 1.0, "join progress");
            assert_close(
                actual.velocity().unwrap(),
                next.velocity,
                velocity_cap,
                "join velocity",
            );
            assert_close(
                actual.acceleration().unwrap(),
                next.acceleration,
                acceleration_cap.max(braking_cap),
                "join acceleration",
            );
        }
        time = end;
        state = next;
        progress[index] = state.progress;
        speed[index] = state.velocity;
    }
    assert_close(time, all_seconds, all_seconds, "phase time sum");
    assert_close(state.progress, 1.0, 1.0, "integrated terminal progress");
    assert_close(
        state.velocity,
        exit,
        velocity_cap,
        "integrated terminal velocity",
    );
    assert_close(
        state.acceleration,
        0.0,
        acceleration_cap.max(braking_cap),
        "integrated terminal acceleration",
    );
    (progress, speed)
}

/**
 * Keep rounded times strictly inside the analytical window.
 */
fn interior_tick(start: Scalar, end: Scalar, seconds: Scalar) -> Option<Duration> {
    Duration::try_from_secs_f64(seconds)
        .ok()
        .filter(|tick| start < tick.as_secs_f64() && tick.as_secs_f64() < end)
}
