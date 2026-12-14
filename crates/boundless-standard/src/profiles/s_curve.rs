//! Jerk-limited unit-distance motion with zero acceleration at every join.

mod fit;
mod profile;
mod reach;

use super::timing::{conservative_duration, validate_boundary};
use boundless_sdk::{
    MotionLaw, MotionProfile, MotionProfileGenerator, ProfileError, ProgressConstraints, Scalar,
};

pub use profile::SCurveProfile;

/// Shared normalized progress with finite velocity, directional acceleration
/// and jerk limits. Every transition starts and ends at zero acceleration.
#[derive(Clone, Copy, Debug, Default)]
pub struct SCurveMotionLaw;

impl MotionProfileGenerator for SCurveMotionLaw {
    /**
     * Construct a rest-to-rest movement.
     */
    fn generate(
        &self,
        constraints: &ProgressConstraints,
    ) -> Result<Box<dyn MotionProfile>, ProfileError> {
        self.generate_between(constraints, 0.0, 0.0)
    }
}

impl MotionLaw for SCurveMotionLaw {
    /**
     * The law is stateless; identical constraints and boundary speeds produce
     * identical fitted phases and integer-nanosecond durations.
     */
    fn deterministic(&self) -> bool {
        true
    }

    /**
     * The full propagation cap is a uniform backward floor only when a
     * bound covering every known speed proves the cap's reachability test
     * succeeds. Otherwise return zero, which is always a safe floor. The
     * transition-time bound uses `T(d) <= 2*max(A/J, MIN_POSITIVE)+d/A`;
     * distance is at most cap times that duration. `next_up` widens each
     * positive floating operation used for the upper estimate, while the
     * reserve term is evaluated by the exact production helper. This proof
     * does not depend on monotonicity of `reachable` or its binary search.
     */
    fn guaranteed_entry(&self, constraints: &ProgressConstraints) -> Result<Scalar, ProfileError> {
        Ok(Limits::new(constraints)?.guaranteed_entry())
    }

    /**
     * All generated transitions meet the zero acceleration boundary state.
     */
    fn guarantees_zero_boundary_acceleration(&self) -> bool {
        true
    }

    /**
     * Restrict junction speeds to the common nanosecond fitting domain.
     */
    fn propagation_limit(&self, constraints: &ProgressConstraints) -> Result<Scalar, ProfileError> {
        Ok(Limits::new(constraints)?.grid_limit())
    }

    /**
     * Bound acceleration over one normalized unit of travel.
     */
    fn reachable_exit(
        &self,
        constraints: &ProgressConstraints,
        entry: Scalar,
    ) -> Result<Scalar, ProfileError> {
        let limits = Limits::new(constraints)?;
        limits.reachable(entry, limits.acceleration)
    }

    /**
     * Bound braking over one normalized unit of travel.
     */
    fn reachable_entry(
        &self,
        constraints: &ProgressConstraints,
        exit: Scalar,
    ) -> Result<Scalar, ProfileError> {
        let limits = Limits::new(constraints)?;
        limits.reachable(exit, limits.deceleration)
    }

    /**
     * Fit the represented duration without changing either requested speed.
     */
    fn generate_between(
        &self,
        constraints: &ProgressConstraints,
        entry: Scalar,
        exit: Scalar,
    ) -> Result<Box<dyn MotionProfile>, ProfileError> {
        Ok(Box::new(SCurveProfile::with_boundaries(
            constraints,
            entry,
            exit,
        )?))
    }
}

impl SCurveProfile {
    /**
     * Construct an inspectable unit-distance profile. Speeds are in inverse
     * seconds. Explicit pairs may lie outside the conservative propagation domain.
     */
    pub fn with_boundaries(
        constraints: &ProgressConstraints,
        entry: Scalar,
        exit: Scalar,
    ) -> Result<Self, ProfileError> {
        let mut limits = Limits::new(constraints)?;
        validate_boundary("entry", entry, limits.velocity)?;
        validate_boundary("exit", exit, limits.velocity)?;
        limits.velocity = limits.velocity.max(entry).max(exit);
        fit::generate(limits, entry.abs(), exit.abs())
    }
}

#[derive(Clone, Copy, Debug)]
struct Limits {
    velocity: Scalar,
    acceleration: Scalar,
    deceleration: Scalar,
    jerk: Scalar,
}

impl Limits {
    /**
     * Require all four independently projected limits, with no implicit jerk.
     */
    fn new(constraints: &ProgressConstraints) -> Result<Self, ProfileError> {
        let required = |value: Option<Scalar>, parameter| {
            value.ok_or(ProfileError::InsufficientConstraint { parameter })
        };
        Ok(Self {
            velocity: required(constraints.max_velocity(), "max_velocity")?,
            acceleration: required(constraints.max_acceleration(), "max_acceleration")?,
            deceleration: required(constraints.max_deceleration(), "max_deceleration")?,
            jerk: required(constraints.max_jerk(), "max_jerk")?,
        })
    }

    /**
     * Select the physical limit by the sign of the speed change.
     */
    fn transition(self, from: Scalar, to: Scalar) -> Transition {
        let limit = if to >= from {
            self.acceleration
        } else {
            self.deceleration
        };
        Transition::new((to - from).abs(), limit, self.jerk)
    }

    /**
     * Prove `fits(cap)` for every known speed in [0, cap] with an explicit
     * upper bound on the actual binary64 transition calculation. A failed or
     * unrepresentable bound disables the optimization rather than changing a
     * reachable result or its tolerances.
     */
    fn guaranteed_entry(self) -> Scalar {
        let cap = self.grid_limit();
        if cap == 0.0 {
            return 0.0;
        }

        let ramp = (self.deceleration / self.jerk).max(Scalar::MIN_POSITIVE);
        let twice_ramp_upper = (2.0 * ramp).next_up();
        let cap_over_deceleration_upper = (cap / self.deceleration).next_up();
        let transition_time_upper = (twice_ramp_upper + cap_over_deceleration_upper).next_up();
        let distance_upper = (cap * transition_time_upper).next_up();
        let reserve_area = cap * self.reserve_time(cap);
        let total_upper = (distance_upper + reserve_area).next_up();

        if twice_ramp_upper.is_finite()
            && cap_over_deceleration_upper.is_finite()
            && transition_time_upper.is_finite()
            && distance_upper.is_finite()
            && reserve_area.is_finite()
            && total_upper.is_finite()
            && total_upper <= 1.0
        {
            cap
        } else {
            0.0
        }
    }
}

/// A symmetric change of velocity, including both finite-jerk ramps.
#[derive(Clone, Copy, Debug, Default)]
struct Transition {
    ramp: Scalar,
    hold: Scalar,
}

impl Transition {
    /**
     * The area under acceleration is change = J ramp (ramp + hold).
     * Compare times instead of squaring the acceleration limit. Divide
     * square roots separately when the squared time loses range.
     */
    fn new(change: Scalar, limit: Scalar, jerk: Scalar) -> Self {
        if change == 0.0 {
            return Self::default();
        }
        let squared = change / jerk;
        let triangular = if squared.is_normal() {
            squared.sqrt()
        } else {
            change.sqrt() / jerk.sqrt()
        };
        let ramp = limit / jerk;
        if triangular <= ramp {
            Self {
                ramp: triangular,
                hold: 0.0,
            }
        } else {
            // A subnormal A/J loses relative precision or vanishes. A
            // slightly longer ramp keeps jerk finite and below its cap.
            let ramp = ramp.max(Scalar::MIN_POSITIVE);
            Self {
                ramp,
                hold: (change / limit - ramp).max(0.0),
            }
        }
    }

    /**
     * Return total transition time in seconds.
     */
    fn time(self) -> Scalar {
        2.0 * self.ramp + self.hold
    }

    /**
     * Symmetry makes the time average equal to the endpoint mean.
     */
    fn distance(self, from: Scalar, to: Scalar) -> Scalar {
        from.midpoint(to) * self.time()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /**
     * The cap proof succeeds for a high-jerk, high-acceleration profile, and
     * the production backward calculation returns that cap for every sampled
     * known speed. A tight transition falls back to the universally safe zero.
     */
    #[test]
    fn guaranteed_entry_requires_a_uniform_binary64_fit_bound() {
        let law = SCurveMotionLaw;
        let generous =
            ProgressConstraints::new(Some(10.0), Some(1_000.0), Some(1_000.0), Some(1_000_000.0))
                .unwrap();
        assert!(law.deterministic());
        let cap = law.propagation_limit(&generous).unwrap();
        assert_eq!(law.guaranteed_entry(&generous).unwrap(), cap);
        for exit in [0.0, cap * 0.25, cap * 0.5, cap.next_down(), cap] {
            assert!(exit <= cap);
            assert_eq!(law.reachable_entry(&generous, exit).unwrap(), cap);
        }

        let tight = ProgressConstraints::new(Some(10.0), Some(1.0), Some(1.0), Some(1.0)).unwrap();
        assert_eq!(law.guaranteed_entry(&tight).unwrap(), 0.0);
    }
}
