use boundless_math::Scalar;

use super::KinematicError;

/// Normalized progress derivative limits consumed by profile generators.
///
/// Units are reciprocal seconds for velocity and its powers. Missing values
/// remain absent and are never interpreted as zero.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ProgressConstraints {
    max_velocity: Option<Scalar>,
    max_acceleration: Option<Scalar>,
    max_deceleration: Option<Scalar>,
    max_jerk: Option<Scalar>,
}

impl ProgressConstraints {
    /**
     * Validate configured normalized limits as finite and strictly positive.
     */
    pub fn new(
        max_velocity: Option<Scalar>,
        max_acceleration: Option<Scalar>,
        max_deceleration: Option<Scalar>,
        max_jerk: Option<Scalar>,
    ) -> Result<Self, KinematicError> {
        let constraints = Self {
            max_velocity,
            max_acceleration,
            max_deceleration,
            max_jerk,
        };
        constraints.validate()?;
        Ok(constraints)
    }

    /**
     * Return the normalized velocity limit, if configured.
     */
    pub fn max_velocity(&self) -> Option<Scalar> {
        self.max_velocity
    }

    /**
     * Return the normalized acceleration limit, if configured.
     */
    pub fn max_acceleration(&self) -> Option<Scalar> {
        self.max_acceleration
    }

    /**
     * Return the normalized deceleration limit, if configured.
     */
    pub fn max_deceleration(&self) -> Option<Scalar> {
        self.max_deceleration
    }

    /**
     * Return the normalized jerk limit, if configured.
     */
    pub fn max_jerk(&self) -> Option<Scalar> {
        self.max_jerk
    }

    /**
     * Reject non-finite or non-positive configured entries.
     */
    fn validate(&self) -> Result<(), KinematicError> {
        for (parameter, value) in [
            ("velocity", self.max_velocity),
            ("acceleration", self.max_acceleration),
            ("deceleration", self.max_deceleration),
            ("jerk", self.max_jerk),
        ] {
            if let Some(value) = value
                && (!value.is_finite() || value <= 0.0)
            {
                return Err(KinematicError::InvalidLimit { parameter, value });
            }
        }
        Ok(())
    }
}
