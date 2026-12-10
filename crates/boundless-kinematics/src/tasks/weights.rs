use boundless_math::Scalar;

use crate::KinematicsError;

/// Per-component residual scaling and absolute convergence tolerances.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct TaskWeights {
    scaling: Vec<Scalar>,
    tolerance: Vec<Scalar>,
}

impl TaskWeights {
    /**
     * Create unit scaling and a uniform default tolerance for one dimension.
     */
    pub(crate) fn uniform(dimension: usize, default_tolerance: Scalar) -> Self {
        Self {
            scaling: vec![1.0; dimension],
            tolerance: vec![default_tolerance; dimension],
        }
    }

    /**
     * Create unit scaling for a six-dimensional pose with separate linear and
     * angular absolute tolerances.
     */
    pub(crate) fn pose(linear_tolerance: Scalar, angular_tolerance: Scalar) -> Self {
        Self {
            scaling: vec![1.0; 6],
            tolerance: vec![
                linear_tolerance,
                linear_tolerance,
                linear_tolerance,
                angular_tolerance,
                angular_tolerance,
                angular_tolerance,
            ],
        }
    }

    /**
     * Replace residual scaling after validating the dimension and positivity.
     */
    pub(crate) fn with_scaling(mut self, scaling: Vec<Scalar>) -> Result<Self, KinematicsError> {
        if scaling.len() != self.scaling.len()
            || scaling
                .iter()
                .any(|value| !value.is_finite() || *value <= 0.0)
        {
            return Err(KinematicsError::InvalidTask {
                reason: "task scaling must be finite, positive, and match the dimension".to_owned(),
            });
        }
        self.scaling = scaling;
        Ok(self)
    }

    /**
     * Replace absolute tolerances after validating the dimension and sign.
     */
    pub(crate) fn with_tolerance(
        mut self,
        tolerance: Vec<Scalar>,
    ) -> Result<Self, KinematicsError> {
        if tolerance.len() != self.tolerance.len()
            || tolerance
                .iter()
                .any(|value| !value.is_finite() || *value < 0.0)
        {
            return Err(KinematicsError::InvalidTask {
                reason: "task tolerance must be finite, nonnegative, and match the dimension"
                    .to_owned(),
            });
        }
        self.tolerance = tolerance;
        Ok(self)
    }

    /**
     * Borrow per-component residual scaling.
     */
    pub(crate) fn scaling(&self) -> &[Scalar] {
        &self.scaling
    }

    /**
     * Borrow per-component absolute tolerances.
     */
    pub(crate) fn tolerance(&self) -> &[Scalar] {
        &self.tolerance
    }
}
