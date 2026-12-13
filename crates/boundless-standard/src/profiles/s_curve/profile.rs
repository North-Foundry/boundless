use std::time::Duration;

use boundless_sdk::{MotionProfile, ProfileError, ProfileSample, Scalar};

use super::{Limits, Transition};

const PHASES: usize = 7;
// Allow for the two transition areas, grid reconciliation and the seven
// polynomial evaluations. Time and derivative checks use their own scales.
const ROUNDING: Scalar = 64.0 * Scalar::EPSILON;
const INVALID_FIT: ProfileError = ProfileError::InfeasibleProfile {
    reason: "S-curve phases cannot meet the represented time, area and derivative limits",
};

/// Unit progression with continuous acceleration and piecewise constant jerk.
/// At a join jerk belongs to the following nonempty phase. The terminal
/// sample uses the final phase's left limit.
pub struct SCurveProfile {
    duration: Duration,
    phases: [Phase; PHASES],
    last: usize,
}

#[derive(Clone, Copy, Default)]
struct Phase {
    duration: Scalar,
    end: Scalar,
    position: Scalar,
    velocity: Scalar,
    acceleration: Scalar,
    jerk: Scalar,
    reverse: bool,
}

struct State {
    position: Scalar,
    velocity: Scalar,
    acceleration: Scalar,
}

impl Phase {
    /**
     * Anchor a coast or ramp at a zero-acceleration boundary. A release
     * uses negative local time measured from its terminal state, avoiding
     * subtraction of nearly equal speeds and accelerations near a stop.
     */
    fn coast(duration: Scalar, position: Scalar, velocity: Scalar, reverse: bool) -> Self {
        Self {
            duration,
            position,
            velocity,
            reverse,
            ..Self::default()
        }
    }

    /**
     * Integrate the same cubic for position and both derivatives.
     */
    fn evaluate(self, t: Scalar) -> State {
        let da = self.jerk * t;
        let acceleration = self.acceleration + da;
        let velocity = self.velocity + t * (self.acceleration + da * 0.5);
        let position =
            self.position + t * (self.velocity + t * (self.acceleration * 0.5 + da / 6.0));
        State {
            position,
            velocity,
            acceleration,
        }
    }
}

impl Transition {
    /**
     * Symmetry gives delta-v = a (ramp + hold) and distance equal to
     * mean speed times duration. Velocity is monotone, so its extrema
     * are the pins. Signed acceleration peaks at the hold, even if empty.
     */
    fn phases(
        self,
        limits: Limits,
        from: Scalar,
        to: Scalar,
        start: Scalar,
        end: Scalar,
    ) -> Result<[Phase; 3], ProfileError> {
        if from == to && self.time() == 0.0 {
            return Ok([Phase::default(); 3]);
        }
        let acceleration = (to - from) / (self.ramp + self.hold);
        let jerk = acceleration / self.ramp;
        let cap = if to > from {
            limits.acceleration
        } else {
            limits.deceleration
        };
        if !jerk.is_finite()
            || jerk == 0.0
            || jerk.abs() > limits.jerk * (1.0 + ROUNDING)
            || acceleration.abs() > cap * (1.0 + ROUNDING)
            || ((end - start) - self.distance(from, to)).abs() > ROUNDING
        {
            return Err(INVALID_FIT);
        }
        let rise = Phase {
            jerk,
            ..Phase::coast(self.ramp, start, from, false)
        };
        let release = Phase {
            jerk: -jerk,
            ..Phase::coast(self.ramp, end, to, true)
        };
        // Evaluate the hold from its slower end to avoid cancellation.
        let reverse = acceleration < 0.0;
        let anchor = if reverse {
            release.evaluate(-self.ramp)
        } else {
            rise.evaluate(self.ramp)
        };
        let hold = Phase {
            acceleration,
            ..Phase::coast(self.hold, anchor.position, anchor.velocity, reverse)
        };
        Ok([rise, hold, release])
    }
}

impl SCurveProfile {
    /**
     * Join two signed transitions around a plateau. Integrate the first
     * from progress zero and the last backwards from progress one.
     */
    pub(super) fn build(
        limits: Limits,
        duration: Duration,
        entry: Scalar,
        middle: Scalar,
        exit: Scalar,
        first: Transition,
        last: Transition,
    ) -> Result<Self, ProfileError> {
        let cruise = (duration.as_secs_f64() - (first.time() + last.time())).max(0.0);
        let left = first.distance(entry, middle);
        let right = 1.0 - last.distance(middle, exit);
        if !(0.0..=limits.velocity).contains(&middle)
            || (middle.mul_add(cruise, left) - right).abs() > ROUNDING
        {
            return Err(INVALID_FIT);
        }
        let end = if cruise == 0.0 && last.time() == 0.0 {
            1.0
        } else {
            left
        };
        let start = if cruise == 0.0 && first.time() == 0.0 {
            0.0
        } else {
            right
        };
        let [a, b, c] = first.phases(limits, entry, middle, 0.0, end)?;
        let [e, f, g] = last.phases(limits, middle, exit, start, 1.0)?;
        let d = if last.time() == 0.0 {
            Phase::coast(cruise, 1.0, middle, true)
        } else {
            Phase::coast(cruise, left, middle, false)
        };
        Self::assemble(duration, [a, b, c, d, e, f, g])
    }

    /**
     * Split spare time between coasts at the two prescribed speeds.
     */
    pub(super) fn coasts(
        limits: Limits,
        duration: Duration,
        entry: Scalar,
        exit: Scalar,
        transition: Transition,
        initial: Scalar,
    ) -> Result<Self, ProfileError> {
        let remaining = (duration.as_secs_f64() - transition.time()) - initial;
        let left = entry * initial;
        let right = 1.0 - exit * remaining;
        let [a, b, c] = transition.phases(limits, entry, exit, left, right)?;
        Self::assemble(
            duration,
            [
                Phase::coast(initial, 0.0, entry, false),
                a,
                b,
                c,
                Phase::coast(remaining, 1.0, exit, true),
                Phase::default(),
                Phase::default(),
            ],
        )
    }

    /**
     * Precompute cumulative times and validate every join in the same
     * local coordinates used for sampling. Empty phases are never selected.
     */
    fn assemble(duration: Duration, mut phases: [Phase; PHASES]) -> Result<Self, ProfileError> {
        let seconds = duration.as_secs_f64();
        let mut time = 0.0;
        let mut position = 0.0;
        let mut last = 0;
        for (index, phase) in phases.iter_mut().enumerate() {
            if !phase.duration.is_finite() || phase.duration < 0.0 {
                return Err(INVALID_FIT);
            }
            time += phase.duration;
            phase.end = time.min(seconds);
            if phase.duration == 0.0 {
                continue;
            }
            let (start, end) = if phase.reverse {
                (-phase.duration, 0.0)
            } else {
                (0.0, phase.duration)
            };
            let initial = phase.evaluate(start);
            let terminal = phase.evaluate(end);
            if !(0.0..=ROUNDING).contains(&(initial.position - position).abs())
                || !(-ROUNDING..=1.0 + ROUNDING).contains(&terminal.position)
                || !initial.velocity.is_finite()
                || !terminal.velocity.is_finite()
                || !initial.acceleration.is_finite()
                || !terminal.acceleration.is_finite()
            {
                return Err(INVALID_FIT);
            }
            position = terminal.position;
            last = index;
        }
        if duration.is_zero()
            || (time - seconds).abs() > ROUNDING * seconds
            || (position - 1.0).abs() > ROUNDING
        {
            return Err(INVALID_FIT);
        }
        phases[last].end = seconds;
        Ok(Self {
            duration,
            phases,
            last,
        })
    }

    /**
     * Return ramp, hold, release, cruise, ramp, hold and release seconds.
     * Split coasts use slots 0 and 4 around a single transition in 1..=3.
     */
    pub fn phase_durations(&self) -> [Scalar; PHASES] {
        self.phases.map(|phase| phase.duration)
    }
}

impl MotionProfile for SCurveProfile {
    /**
     * Return the represented logical duration.
     */
    fn duration(&self) -> Duration {
        self.duration
    }

    /**
     * Evaluate at most one polynomial after a bounded phase lookup.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        if elapsed > self.duration {
            return Err(ProfileError::ElapsedOutOfRange {
                elapsed,
                duration: self.duration,
            });
        }
        let seconds = elapsed.as_secs_f64();
        let mut start = 0.0;
        for (index, phase) in self.phases.iter().enumerate() {
            if phase.duration > 0.0 && (seconds < phase.end || index == self.last) {
                let t = if phase.reverse {
                    (seconds - phase.end).max(-phase.duration)
                } else {
                    (seconds - start).min(phase.duration)
                };
                // For a single coast use the nearer of its two anchors.
                let state = if start == 0.0 && phase.reverse && seconds < phase.end * 0.5 {
                    Phase::coast(phase.duration, 0.0, phase.velocity, false).evaluate(seconds)
                } else {
                    phase.evaluate(t)
                };
                return Ok(ProfileSample::new(
                    state.position.clamp(0.0, 1.0),
                    Some(state.velocity),
                    Some(state.acceleration),
                    Some(phase.jerk),
                ));
            }
            start = phase.end;
        }
        Err(ProfileError::NumericalFailure {
            operation: "S-curve phase lookup",
        })
    }
}
