use boundless_sdk::{MetricError, PathLength, PathMetric, Position, euclidean_linear_length};

/// Euclidean distance across homogeneous millimeter or degree axes.
#[derive(Clone, Copy, Debug, Default)]
pub struct EuclideanMetric;

impl PathMetric for EuclideanMetric {
    /**
     * Use the same local displacement as the default planner.
     */
    fn affine_length(&self, line: &boundless_sdk::LinearPath) -> Result<PathLength, MetricError> {
        line.euclidean_length()
    }

    /**
     * Accept constant-speed Cartesian curves in millimeter spaces.
     */
    fn curve_length(
        &self,
        path: &dyn boundless_sdk::ArcLengthPath,
    ) -> Result<PathLength, MetricError> {
        use boundless_sdk::{AxisKind, AxisUnit};
        let length = path.length();
        if length.unit() != &AxisUnit::Millimeters
            || path
                .axis_space()
                .axes()
                .iter()
                .any(|a| a.kind() != AxisKind::Linear || a.unit() != &AxisUnit::Millimeters)
        {
            return Err(MetricError::UnsupportedAxisSpace);
        }
        Ok(length)
    }

    /**
     * Measure the segment with the same Euclidean calculation used by core defaults.
     */
    fn linear_length(
        &self,
        start: &Position,
        target: &Position,
    ) -> Result<PathLength, MetricError> {
        euclidean_linear_length(start, target)
    }
}
