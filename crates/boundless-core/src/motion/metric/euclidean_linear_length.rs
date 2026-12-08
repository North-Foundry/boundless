use super::{MetricError, PathLength};
use crate::{AxisKind, AxisUnit, Position};

/**
 * Measure the Euclidean length between positions in compatible homogeneous
 * millimeter or degree axes. Rotary coordinates are continuous.
 */
pub fn euclidean_linear_length(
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
