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
    measure_affine(start, target, None)
}

/**
 * Measure the displacement used by interpolation, including a restricted
 * interval whose endpoint subtraction would lose direction information.
 */
pub(in crate::motion) fn measure_affine(
    start: &Position,
    target: &Position,
    local: Option<&[boundless_math::Scalar]>,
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
    let length = match local {
        None => start.point().distance_to(target.point())?,
        Some(delta) => boundless_math::stable_norm(delta),
    };
    PathLength::new(length, unit.clone())
}
