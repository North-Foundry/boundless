use boundless_sdk::*;

use super::TrapezoidalVelocityProfile;

/// Builds trapezoidal or triangular profiles from normalized constraints.
///
/// A finite jerk constraint is rejected because acceleration is discontinuous
/// at this generator's phase boundaries.
pub struct TrapezoidalProfileGenerator;

impl MotionProfileGenerator for TrapezoidalProfileGenerator {
    /**
     * Require velocity, acceleration, and deceleration and reject finite jerk.
     */
    fn generate(
        &self,
        constraints: &ProgressConstraints,
    ) -> Result<Box<dyn MotionProfile>, ProfileError> {
        if constraints.max_jerk().is_some() {
            return Err(ProfileError::UnsupportedConstraint {
                parameter: "max_jerk",
            });
        }
        let velocity = constraints
            .max_velocity()
            .ok_or(ProfileError::InsufficientConstraint {
                parameter: "max_velocity",
            })?;
        let acceleration =
            constraints
                .max_acceleration()
                .ok_or(ProfileError::InsufficientConstraint {
                    parameter: "max_acceleration",
                })?;
        let deceleration =
            constraints
                .max_deceleration()
                .ok_or(ProfileError::InsufficientConstraint {
                    parameter: "max_deceleration",
                })?;
        Ok(Box::new(TrapezoidalVelocityProfile::new(
            velocity,
            acceleration,
            deceleration,
        )?))
    }
}
