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
