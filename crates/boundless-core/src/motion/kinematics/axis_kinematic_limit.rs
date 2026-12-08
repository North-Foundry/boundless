use boundless_math::Scalar;

use super::KinematicError;

/// Optional per-axis velocity, acceleration, deceleration, and jerk limits.
///
/// Units follow the axis coordinate unit per second and its powers. An
/// absent limit means it has not been configured and never means zero.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AxisKinematicLimit {
    max_velocity: Option<Scalar>,
    max_acceleration: Option<Scalar>,
    max_deceleration: Option<Scalar>,
    max_jerk: Option<Scalar>,
}

impl AxisKinematicLimit {
    /**
     * Validate a complete limit set. Absent entries remain unconfigured.
     */
    pub fn new(
        max_velocity: Option<Scalar>,
        max_acceleration: Option<Scalar>,
        max_deceleration: Option<Scalar>,
        max_jerk: Option<Scalar>,
    ) -> Result<Self, KinematicError> {
        let limit = Self {
            max_velocity,
            max_acceleration,
            max_deceleration,
            max_jerk,
        };
        limit.validate()?;
        Ok(limit)
    }

    /**
     * Configure a positive finite velocity in axis units per second.
     */
    pub fn with_velocity(mut self, value: Scalar) -> Result<Self, KinematicError> {
        require_positive("velocity", value)?;
        self.max_velocity = Some(value);
        Ok(self)
    }

    /**
     * Configure a positive finite acceleration in axis units per second squared.
     */
    pub fn with_acceleration(mut self, value: Scalar) -> Result<Self, KinematicError> {
        require_positive("acceleration", value)?;
        self.max_acceleration = Some(value);
        Ok(self)
    }

    /**
     * Configure a positive finite deceleration in axis units per second squared.
     */
    pub fn with_deceleration(mut self, value: Scalar) -> Result<Self, KinematicError> {
        require_positive("deceleration", value)?;
        self.max_deceleration = Some(value);
        Ok(self)
    }

    /**
     * Configure a positive finite jerk in axis units per second cubed.
     */
    pub fn with_jerk(mut self, value: Scalar) -> Result<Self, KinematicError> {
        require_positive("jerk", value)?;
        self.max_jerk = Some(value);
        Ok(self)
    }

    /**
     * Return the configured velocity limit, if any.
     */
    pub fn max_velocity(&self) -> Option<Scalar> {
        self.max_velocity
    }

    /**
     * Return the configured acceleration limit, if any.
     */
    pub fn max_acceleration(&self) -> Option<Scalar> {
        self.max_acceleration
    }

    /**
     * Return the configured deceleration limit, if any.
     */
    pub fn max_deceleration(&self) -> Option<Scalar> {
        self.max_deceleration
    }

    /**
     * Return the configured jerk limit, if any.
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
            if let Some(value) = value {
                require_positive(parameter, value)?;
            }
        }
        Ok(())
    }
}

/**
 * Require a finite strictly positive configured limit.
 */
fn require_positive(parameter: &'static str, value: Scalar) -> Result<(), KinematicError> {
    if !value.is_finite() || value <= 0.0 {
        return Err(KinematicError::InvalidLimit { parameter, value });
    }
    Ok(())
}
