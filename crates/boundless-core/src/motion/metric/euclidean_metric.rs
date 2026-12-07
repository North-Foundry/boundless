use super::{MetricError, PathLength, PathMetric};
use crate::{AxisKind, AxisUnit, Position};

/// Euclidean distance across homogeneous millimeter or degree axes.
#[derive(Clone, Copy, Debug, Default)]
pub struct EuclideanMetric;

impl PathMetric for EuclideanMetric {
    /**
     * Check every declared axis, then calculate a scaled Euclidean distance.
     * For rotary axes this is a distance in coordinate space.
     */
    fn linear_length(
        &self,
        start: &Position,
        target: &Position,
    ) -> Result<PathLength, MetricError> {
        let space = start.axis_space();
        if !space.is_compatible(target.axis_space()) {
            return Err(MetricError::IncompatibleAxisSpace);
        }
        let first = &space.axes()[0];
        let kind = first.kind();
        let unit = first.unit();
        if !matches!(
            (kind, unit),
            (AxisKind::Linear, AxisUnit::Millimeters) | (AxisKind::Rotary, AxisUnit::Degrees)
        ) || !space
            .axes()
            .iter()
            .all(|axis| axis.kind() == kind && axis.unit() == unit)
        {
            return Err(MetricError::UnsupportedAxisSpace);
        }
        PathLength::new(start.point().distance_to(target.point())?, unit.clone())
    }
}
