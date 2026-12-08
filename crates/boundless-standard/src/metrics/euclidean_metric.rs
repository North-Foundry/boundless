use boundless_core::{MetricError, PathLength, PathMetric, Position, euclidean_linear_length};

/// Euclidean distance across homogeneous millimeter or degree axes.
#[derive(Clone, Copy, Debug, Default)]
pub struct EuclideanMetric;

impl PathMetric for EuclideanMetric {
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
