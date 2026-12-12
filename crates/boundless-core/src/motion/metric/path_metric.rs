use boundless_math::{MathError, Scalar};
use thiserror::Error;

use super::PathLength;
use crate::{AxisError, Position};

/// Measures straight-line geometry using an explicit coordinate-space policy.
pub trait PathMetric {
    /**
     * Measure an affine path, including a restricted line. Endpoint-based
     * metrics retain their policy by default. Override when the metric must
     * use the local displacement that drives interpolation.
     */
    fn affine_length(&self, line: &crate::LinearPath) -> Result<PathLength, MetricError> {
        let (start, target) = line.endpoints();
        self.linear_length(start, target)
    }

    /**
     * Opt into measurement of a curve whose progress remains proportional
     * to distance under this metric. Endpoint displacement is insufficient.
     */
    fn curve_length(&self, _path: &dyn crate::ArcLengthPath) -> Result<PathLength, MetricError> {
        Err(MetricError::UnsupportedAxisSpace)
    }

    /**
     * Measure the segment between compatible absolute positions. Identical
     * positions have zero length.
     */
    fn linear_length(&self, start: &Position, target: &Position)
    -> Result<PathLength, MetricError>;
}

/// Geometry that cannot be measured or an invalid metric result.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum MetricError {
    #[error("axis spaces are incompatible")]
    IncompatibleAxisSpace,
    #[error("the metric requires a space of linear millimeter axes or rotary degree axes")]
    UnsupportedAxisSpace,
    #[error("path length {0} must be finite and nonnegative")]
    InvalidLength(Scalar),
    #[error(transparent)]
    Axis(#[from] AxisError),
    #[error("cannot represent path length: {0}")]
    Math(#[from] MathError),
}
