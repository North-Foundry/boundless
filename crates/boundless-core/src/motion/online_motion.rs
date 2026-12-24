//! Single-axis velocity tracking with continuous acceleration and bounded jerk.

mod bounded;
pub(super) use bounded::BoundedMotion;

use crate::AxisKinematicLimit;
use boundless_math::Scalar;
use std::time::Duration;
use thiserror::Error;

/// A reference at one instant, in axis units and seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OnlineMotionState {
    /// Signed position in axis units.
    pub position: Scalar,
    /// Signed velocity in units per second.
    pub velocity: Scalar,
    /// Signed acceleration in units per second squared.
    pub acceleration: Scalar,
}

/// A rejected configuration or tick. Failed ticks preserve the previous state.
#[derive(Clone, Copy, Debug, Error, PartialEq, Eq)]
pub enum OnlineMotionError {
    /// The generator needs all three positive, finite derivative bounds.
    #[error("velocity, acceleration and jerk limits are required")]
    MissingLimits,
    /// The initial position or requested velocity is infinite or NaN.
    #[error("position and target velocity must be finite")]
    NonFiniteInput,
    /// No time was supplied.
    #[error("the timestep must be positive")]
    ZeroTimestep,
    /// Intermediate arithmetic or the resulting state cannot be represented.
    #[error("online motion exceeds numerical range")]
    NumericalFailure,
}

/**
 * Track a signed velocity on one axis, starting at rest.
 *
 * The release velocity is the velocity reached by reducing acceleration
 * to zero at maximum opposing jerk. It stays fixed during that release.
 * Steering this value toward a bounded target leaves room to brake even if
 * the next request reverses. A new target can still be overshot while the
 * previous acceleration unwinds.
 */
#[derive(Clone, Copy, Debug)]
pub struct OnlineMotion {
    max_velocity: Scalar,
    max_acceleration: Scalar,
    max_jerk: Scalar,
    position: Scalar,
    release_velocity: Scalar,
    acceleration: Scalar,
    position_residual: Scalar,
    release_residual: Scalar,
    acceleration_residual: Scalar,
}

impl OnlineMotion {
    /**
     * Start at a finite position with zero velocity and acceleration.
     * Use the smaller of acceleration and optional deceleration as the
     * symmetric acceleration cap. Velocity, acceleration and jerk are required.
     */
    pub fn new(position: Scalar, limits: AxisKinematicLimit) -> Result<Self, OnlineMotionError> {
        if !position.is_finite() {
            return Err(OnlineMotionError::NonFiniteInput);
        }
        let (Some(max_velocity), Some(acceleration), Some(max_jerk)) = (
            limits.max_velocity(),
            limits.max_acceleration(),
            limits.max_jerk(),
        ) else {
            return Err(OnlineMotionError::MissingLimits);
        };
        Ok(Self {
            max_velocity,
            max_acceleration: limits
                .max_deceleration()
                .unwrap_or(acceleration)
                .min(acceleration),
            max_jerk,
            position,
            release_velocity: 0.0,
            acceleration: 0.0,
            position_residual: 0.0,
            release_residual: 0.0,
            acceleration_residual: 0.0,
        })
    }

    /**
     * Recover velocity by removing the signed area of the remaining
     * triangular acceleration ramp from the release velocity.
     */
    pub fn state(&self) -> OnlineMotionState {
        let release_time = self.acceleration.abs() / self.max_jerk;
        OnlineMotionState {
            position: self.position,
            velocity: (-0.5 * self.acceleration).mul_add(release_time, self.release_velocity),
            acceleration: self.acceleration,
        }
    }

    /**
     * Hold a finite velocity request for one positive timestep. Saturate the
     * request to the configured velocity range before computing the transition.
     *
     * Integrate at most five constant-jerk phases, including any fractional
     * phases inside the tick. A held request reaches zero acceleration and
     * the requested (or saturated) velocity in finite time in exact arithmetic.
     * Jerk can jump at phase boundaries. Floating-point rounding applies.
     */
    pub fn tick(
        &mut self,
        target_velocity: Scalar,
        timestep: Duration,
    ) -> Result<OnlineMotionState, OnlineMotionError> {
        if !target_velocity.is_finite() {
            return Err(OnlineMotionError::NonFiniteInput);
        }
        if timestep.is_zero() {
            return Err(OnlineMotionError::ZeroTimestep);
        }
        let target = target_velocity.clamp(-self.max_velocity, self.max_velocity);
        let mut next = *self;
        let mut remaining = timestep.as_secs_f64();
        next.transition(target, &mut remaining)?;
        if remaining > 0.0 {
            next.integrate(remaining, 0.0, target)?;
        }
        *self = next;
        Ok(self.state())
    }

    /**
     * Spend the supplied seconds approaching a bounded target. Return
     * unused time for coasting or a change of direction after a full stop.
     */
    fn transition(
        &mut self,
        target: Scalar,
        remaining: &mut Scalar,
    ) -> Result<(), OnlineMotionError> {
        let delta = target - self.release_velocity - self.release_residual;
        if delta == 0.0 || delta.signum() != self.acceleration.signum() {
            self.release(remaining)?;
        }
        if *remaining > 0.0 && delta != 0.0 {
            self.approach(target, delta, remaining)?;
            self.release(remaining)?;
        }
        Ok(())
    }

    /**
     * Increase acceleration magnitude until the release velocity reaches
     * the target or acceleration saturates. During this ramp the release
     * velocity changes by (start + end) * time in the chosen direction.
     */
    fn approach(
        &mut self,
        target: Scalar,
        delta: Scalar,
        time: &mut Scalar,
    ) -> Result<(), OnlineMotionError> {
        let direction = delta.signum();
        let start = self.acceleration.abs();
        // Halve both sides of the area equation if a finite pair of
        // velocities or accelerations would overflow when combined.
        let scale = if delta.is_finite() && (start + self.max_acceleration).is_finite() {
            1.0
        } else {
            0.5
        };
        let gap = |velocity: Scalar, residual: Scalar| {
            (target * scale - velocity * scale - residual * scale).abs()
        };
        if start < self.max_acceleration {
            let distance = gap(self.release_velocity, self.release_residual);
            // Compare areas directly. Rounding the square root first can
            // incorrectly select a plateau at the triangular boundary.
            let to_cap = (self.max_acceleration - start) / self.max_jerk;
            let capped = distance > (start * scale + self.max_acceleration * scale) * to_cap;
            let (peak, rise) = if capped {
                (self.max_acceleration, to_cap)
            } else {
                let peak = start
                    .hypot(self.max_jerk.sqrt() * (distance.sqrt() / scale.sqrt()))
                    .min(self.max_acceleration);
                // Rationalized (peak - start) / jerk avoids cancellation.
                (peak, distance / (peak * scale + start * scale))
            };
            if !rise.is_finite() || rise <= 0.0 {
                return Err(OnlineMotionError::NumericalFailure);
            }
            let elapsed = time.min(rise);
            let previous_residual = self.acceleration_residual;
            let end = if elapsed == rise {
                self.acceleration_residual = 0.0;
                peak
            } else {
                advance(
                    self.acceleration,
                    direction * self.max_jerk,
                    elapsed,
                    &mut self.acceleration_residual,
                )
                .abs()
            };
            if elapsed < rise && end == start && self.acceleration_residual == previous_residual {
                return Err(OnlineMotionError::NumericalFailure);
            }
            let release_velocity = if elapsed == rise && !capped {
                self.release_residual = 0.0;
                target
            } else {
                advance(
                    self.release_velocity,
                    direction * (start * scale + end * scale),
                    elapsed / scale,
                    &mut self.release_residual,
                )
            };
            self.integrate(elapsed, direction * end, release_velocity)?;
            *time -= elapsed;
        }

        if *time > 0.0 && (self.release_velocity != target || self.release_residual != 0.0) {
            let hold =
                gap(self.release_velocity, self.release_residual) / (self.max_acceleration * scale);
            let elapsed = time.min(hold);
            let release_velocity = if elapsed == hold {
                self.release_residual = 0.0;
                target
            } else {
                advance(
                    self.release_velocity,
                    self.acceleration,
                    elapsed,
                    &mut self.release_residual,
                )
            };
            self.integrate(elapsed, self.acceleration, release_velocity)?;
            *time -= elapsed;
        }
        Ok(())
    }

    /**
     * Reduce acceleration toward zero at maximum jerk, preserving the
     * release velocity. The remaining time may start a new ramp or coast.
     */
    fn release(&mut self, time: &mut Scalar) -> Result<(), OnlineMotionError> {
        if *time == 0.0 || self.acceleration == 0.0 {
            return Ok(());
        }
        let duration = self.acceleration.abs() / self.max_jerk;
        let elapsed = time.min(duration);
        let previous_residual = self.acceleration_residual;
        let end = if elapsed == duration {
            self.acceleration_residual = 0.0;
            0.0
        } else {
            advance(
                self.acceleration,
                -self.max_jerk.copysign(self.acceleration),
                elapsed,
                &mut self.acceleration_residual,
            )
        };
        if elapsed < duration
            && end == self.acceleration
            && self.acceleration_residual == previous_residual
        {
            return Err(OnlineMotionError::NumericalFailure);
        }
        self.integrate(elapsed, end, self.release_velocity)?;
        *time -= elapsed;
        Ok(())
    }

    /**
     * Exact cubic displacement for acceleration varying linearly from a0
     * to a1 over h seconds: h * (v0 + h * (2*a0 + a1) / 6).
     * Each phase has one acceleration sign, so velocity extrema are endpoints.
     */
    fn integrate(
        &mut self,
        h: Scalar,
        acceleration: Scalar,
        release_velocity: Scalar,
    ) -> Result<(), OnlineMotionError> {
        if h == 0.0
            && (self.acceleration != acceleration || self.release_velocity != release_velocity)
        {
            return Err(OnlineMotionError::NumericalFailure);
        }
        let velocity = self.state().velocity;
        let mean = (self.acceleration / 3.0 + acceleration / 6.0).mul_add(h, velocity);
        self.position = advance(self.position, mean, h, &mut self.position_residual);
        self.acceleration = acceleration;
        self.release_velocity = release_velocity;
        if self.position.is_finite()
            && acceleration.abs() <= self.max_acceleration
            && release_velocity.abs() <= self.max_velocity
            && self.state().velocity.abs() <= self.max_velocity
        {
            return Ok(());
        }
        Err(OnlineMotionError::NumericalFailure)
    }
}

/**
 * Carry the low part of a small increment into the following tick using
 * FastTwoSum. For a dominant increment use a fused update so cancellation
 * can keep the result finite even if the product alone would overflow.
 */
fn advance(value: Scalar, rate: Scalar, time: Scalar, residual: &mut Scalar) -> Scalar {
    let increment = rate.mul_add(time, *residual);
    if increment.abs() <= value.abs() {
        let sum = value + increment;
        *residual = (value - sum) + increment;
        sum
    } else {
        let sum = rate.mul_add(time, value) + *residual;
        *residual = 0.0;
        sum
    }
}
