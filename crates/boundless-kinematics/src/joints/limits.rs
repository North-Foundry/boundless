use boundless_math::Scalar;

use crate::KinematicsError;

/// Optional finite lower and upper bounds for each joint position coordinate.
#[derive(Clone, Debug, PartialEq)]
pub struct JointLimits {
    bounds: Vec<(Option<Scalar>, Option<Scalar>)>,
}

impl JointLimits {
    /**
     * Return unbounded limits for the specified coordinate count.
     */
    pub fn unbounded(dimension: usize) -> Self {
        Self {
            bounds: vec![(None, None); dimension],
        }
    }

    /**
     * Construct limits from explicit optional bounds, validating finite values
     * and lower-before-upper ordering.
     */
    pub fn new(
        bounds: impl Into<Vec<(Option<Scalar>, Option<Scalar>)>>,
    ) -> Result<Self, KinematicsError> {
        let bounds = bounds.into();
        for (lower, upper) in &bounds {
            for value in [lower, upper].into_iter().flatten() {
                if !value.is_finite() {
                    return Err(KinematicsError::InvalidConfiguration {
                        reason: "joint limits must be finite".to_owned(),
                    });
                }
            }
            if let (Some(lower), Some(upper)) = (lower, upper)
                && lower > upper
            {
                return Err(KinematicsError::InvalidConfiguration {
                    reason: "joint lower limit exceeds upper limit".to_owned(),
                });
            }
        }
        Ok(Self { bounds })
    }

    /**
     * Return the coordinate count described by these limits.
     */
    pub fn dimension(&self) -> usize {
        self.bounds.len()
    }

    /**
     * Report whether every coordinate is free of finite bounds.
     */
    pub fn is_unbounded(&self) -> bool {
        self.bounds
            .iter()
            .all(|(lower, upper)| lower.is_none() && upper.is_none())
    }

    /**
     * Read the optional bounds for one coordinate.
     */
    pub fn bounds(&self, coordinate: usize) -> Option<(Option<Scalar>, Option<Scalar>)> {
        self.bounds.get(coordinate).copied()
    }

    /**
     * Validate every coordinate in a configuration against these limits.
     */
    pub fn validate(
        &self,
        joint: crate::identity::JointId,
        configuration: &[Scalar],
    ) -> Result<(), KinematicsError> {
        if configuration.len() != self.bounds.len() {
            return Err(KinematicsError::DimensionMismatch {
                expected: self.bounds.len(),
                actual: configuration.len(),
            });
        }
        for (coordinate, (&value, &(lower, upper))) in
            configuration.iter().zip(&self.bounds).enumerate()
        {
            let below = lower.is_some_and(|limit| value < limit);
            let above = upper.is_some_and(|limit| value > limit);
            if below || above {
                return Err(KinematicsError::JointLimitViolation {
                    joint,
                    coordinate,
                    value,
                    lower,
                    upper,
                });
            }
        }
        Ok(())
    }
}
