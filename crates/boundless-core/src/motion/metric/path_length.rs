use boundless_math::Scalar;

use super::MetricError;
use crate::AxisUnit;

/// A finite nonnegative geometric length in a declared coordinate unit.
#[derive(Clone, Debug, PartialEq)]
pub struct PathLength {
    value: Scalar,
    unit: AxisUnit,
}

impl PathLength {
    /**
     * Validate the metric result. A stationary segment may have zero length.
     */
    pub fn new(value: Scalar, unit: AxisUnit) -> Result<Self, MetricError> {
        if !value.is_finite() || value < 0.0 {
            return Err(MetricError::InvalidLength(value));
        }
        unit.validate()?;
        Ok(Self { value, unit })
    }

    /**
     * Return the finite nonnegative value.
     */
    pub fn value(&self) -> Scalar {
        self.value
    }

    /**
     * Borrow the coordinate unit of the measured length.
     */
    pub fn unit(&self) -> &AxisUnit {
        &self.unit
    }
}
