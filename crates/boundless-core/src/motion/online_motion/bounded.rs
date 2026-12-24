//! Finite travel for the existing jerk-limited velocity tracker.

use super::{OnlineMotion, OnlineMotionError, Scalar};
use crate::ReactivePathError;
use std::time::Duration;

/**
 * Each leg is monotone. Even during a reversal the active leg first
 * finishes a zero-velocity transition with zero acceleration. Thus its
 * stopping position bounds all intermediate positions, including within
 * a tick. The opposite endpoint only becomes relevant after rest.
 */
#[derive(Clone, Copy, Debug)]
pub(crate) struct BoundedMotion {
    pub(crate) motion: OnlineMotion,
    lower: Scalar,
    end: Scalar,
    braking_to: Option<Scalar>,
}

impl OnlineMotion {
    /**
     * Integrate a zero request on a copy, with no coast. Starting the
     * integral at zero retains small braking distances near a large end.
     */
    fn braking_displacement(&self) -> Result<Scalar, OnlineMotionError> {
        let mut stop = *self;
        stop.position = 0.;
        stop.position_residual = 0.;
        let mut time = Scalar::INFINITY;
        stop.transition(0., &mut time)?;
        Ok(stop.position)
    }

    /**
     * Compare the remaining signed travel to the entire braking integral.
     * Preserve the low part of position when subtracting a nearby endpoint.
     */
    fn clearance(&self, end: Scalar, direction: Scalar) -> Result<Scalar, OnlineMotionError> {
        let available = (end - self.position) - self.position_residual;
        Ok(direction * (available - self.braking_displacement()?))
    }

    /**
     * Advance a trial prefix, including any constant-velocity portion.
     */
    fn prefix(mut self, target: Scalar, mut seconds: Scalar) -> Result<Self, OnlineMotionError> {
        self.transition(target, &mut seconds)?;
        if seconds > 0. {
            self.integrate(seconds, 0., target)?;
        }
        Ok(self)
    }
}

impl BoundedMotion {
    /**
     * Bind a tracker initialized at rest at distance zero to a positive length.
     */
    pub(crate) fn new(motion: OnlineMotion, end: Scalar) -> Self {
        Self {
            motion,
            lower: 0.,
            end,
            braking_to: None,
        }
    }

    /**
     * A leg cannot reverse before coming to rest. A committed brake has
     * an exact destination even when the remaining integral rounds off.
     * Otherwise certify a retreat with the same integral as advance.
     */
    pub(crate) fn try_set_lower_bound(&mut self, lower: Scalar) -> Result<(), ReactivePathError> {
        if !(0.0..=self.motion.position).contains(&lower) {
            return Err(ReactivePathError::InvalidLowerBound);
        }
        if lower > self.lower {
            let unsafe_stop = if let Some(destination) = self.braking_to {
                destination < lower
            } else if self.motion.state().velocity < 0. {
                self.motion.clearance(lower, -1.)? < 0.
            } else {
                false
            };
            if unsafe_stop {
                return Err(ReactivePathError::InfeasibleLowerBound);
            }
        }
        self.lower = lower;
        Ok(())
    }

    /**
     * Restore the original domain without interrupting an anchored brake.
     */
    pub(crate) fn clear_lower_bound(&mut self) {
        self.lower = 0.;
    }

    /**
     * Check the complete local domain before publishing a candidate step.
     */
    pub(crate) fn contains_position(&self) -> bool {
        (self.lower..=self.end).contains(&self.motion.position)
    }

    /** Report whether the current reference is exactly at rest on its upper bound. */
    pub(crate) fn at_end(&self) -> bool {
        self.motion.position == self.end
            && self.motion.release_velocity == 0.
            && self.motion.acceleration == 0.
    }

    /** Test the local stop directly, before publishing a rounded path distance. */
    pub(crate) fn at_lower_bound(&self) -> bool {
        self.motion.position == self.lower
            && self.motion.release_velocity == 0.
            && self.motion.acceleration == 0.
    }

    /** Report whether the current reference is at rest at the permanent start of the run. */
    pub(crate) fn at_start(&self) -> bool {
        self.motion.position == 0.
            && self.motion.release_velocity == 0.
            && self.motion.acceleration == 0.
    }

    /**
     * On the stopping boundary, express position relative to the known
     * endpoint using the remaining integral. This avoids accumulating
     * cancellation error on a return to zero. Neither derivative is reset.
     */
    fn brake(&mut self, time: &mut Scalar) -> Result<(), OnlineMotionError> {
        self.motion.transition(0., time)?;
        if let Some(end) = self.braking_to {
            let distance = self.motion.braking_displacement()?;
            self.motion.position = end - distance;
            self.motion.position_residual = (end - self.motion.position) - distance;
            if self.motion.acceleration == 0. && self.motion.release_velocity == 0. {
                self.braking_to = None;
            }
        }
        Ok(())
    }

    /**
     * A nonzero request has at most one reversal and one endpoint encounter
     * during a tick. An outward request at rest spends the tick at rest.
     */
    pub(crate) fn advance<const OBSERVE: bool>(
        &mut self,
        request: Scalar,
        dt: Duration,
    ) -> Result<Option<u16>, OnlineMotionError> {
        if !request.is_finite() {
            return Err(OnlineMotionError::NonFiniteInput);
        }
        if dt.is_zero() {
            return Err(OnlineMotionError::ZeroTimestep);
        }
        let mut time = dt.as_secs_f64();
        let target = request.clamp(-self.motion.max_velocity, self.motion.max_velocity);
        let velocity = self.motion.state().velocity;
        if self.braking_to.is_some()
            || target == 0.
            || (velocity != 0. && target.signum() != velocity.signum())
        {
            self.brake(&mut time)?;
            if time == 0. || target == 0. {
                return Ok(None);
            }
        }
        let direction = target.signum();
        let end = if target > 0. { self.end } else { self.lower };
        if self.motion.position == end
            && self.motion.acceleration == 0.
            && self.motion.release_velocity == 0.
        {
            return Ok(None);
        }
        let trial = self.motion.prefix(target, time)?;
        let clearance = trial.clearance(end, direction)?;
        if clearance > 0. {
            self.motion = trial;
            return Ok(None);
        }

        // Find the last safe prefix. Prefer ordinary time midpoints for
        // compensated updates; if the scales are too far apart, bisect
        // positive float encodings to bracket the root by exponent.
        let mut safe = 0.;
        let mut upper = time;
        let mut switch = self.motion;
        let mut gap = switch.clearance(end, direction)?;
        let scale = ((end - switch.position) - switch.position_residual).abs();
        let mut bisections = 0_u16;
        for probe in 1..=160 {
            if gap.abs() <= 4. * Scalar::EPSILON * scale {
                break;
            }
            let middle = if probe <= 96 {
                upper.midpoint(safe)
            } else {
                let low = safe.to_bits();
                Scalar::from_bits(low + (upper.to_bits() - low) / 2)
            };
            if middle == upper || middle == safe {
                break;
            }
            if OBSERVE {
                bisections = probe;
            }
            let candidate = self.motion.prefix(target, middle)?;
            let remaining = candidate.clearance(end, direction)?;
            if remaining >= 0. {
                safe = middle;
                switch = candidate;
                gap = remaining;
            } else {
                upper = middle;
            }
        }
        // Only anchor a root accurate to roundoff on this leg.
        if gap.abs() > 64. * Scalar::EPSILON * scale {
            return Err(OnlineMotionError::NumericalFailure);
        }
        self.motion = switch;
        self.braking_to = Some(end);
        time -= safe;
        self.brake(&mut time)?;
        Ok(OBSERVE.then_some(bisections))
    }
}
