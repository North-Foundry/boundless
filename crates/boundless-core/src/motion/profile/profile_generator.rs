use super::{MotionProfile, ProfileError};
use crate::ProgressConstraints;

/**
 * Constructs a temporal progression from normalized progress constraints.
 *
 * A generator is responsible for respecting every supplied constraint:
 * maximum normalized velocity, acceleration, deceleration, and jerk when
 * present. If it cannot honor a configured constraint, it must return a
 * structured unsupported-constraint or infeasible-profile error. It must not
 * silently ignore an unsupported constraint.
 *
 * The generator remains responsible for the boundary behavior of its profile
 * and for the mathematical consistency of every reported derivative. The
 * standard trapezoidal generator produces rest-to-rest motion with zero
 * boundary velocity; the general `MotionProfile` contract does not require
 * that boundary condition.
 *
 * Generators are supplied by applications. The kernel never enumerates or
 * matches concrete profile kinds, and successful generation is not independent
 * verification that the generated motion satisfies the requested constraints.
 */
pub trait MotionProfileGenerator {
    /**
     * Build a profile for a unit normalized movement.
     */
    fn generate(
        &self,
        constraints: &ProgressConstraints,
    ) -> Result<Box<dyn MotionProfile>, ProfileError>;
}
