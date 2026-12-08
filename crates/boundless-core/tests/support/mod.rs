use boundless_core::{MetricError, PathLength, PathMetric, Position, euclidean_linear_length};

/// A core-only test metric using the public shared Euclidean measurement.
pub struct EuclideanMetric;

impl PathMetric for EuclideanMetric {
    /**
     * Measure endpoints through core's public Euclidean calculation.
     */
    fn linear_length(
        &self,
        start: &Position,
        target: &Position,
    ) -> Result<PathLength, MetricError> {
        euclidean_linear_length(start, target)
    }
}
