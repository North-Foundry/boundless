use boundless_sdk::{
    AxisKind, AxisUnit, BlendFallback, CircularPath, CornerAction, Geometry, MotionBlock, Path,
    PathStrategy, PathTolerance, PlanningError, Scalar, euclidean_linear_length,
};

/// Preserve every programmed path even if the program permits a deviation.
#[derive(Clone, Copy, Debug, Default)]
pub struct ExactPathStrategy;

impl PathStrategy for ExactPathStrategy {
    /**
     * Leave the shared point and temporal constraints intact.
     */
    fn transition(
        &self,
        _: &[MotionBlock],
        _: usize,
        _: PathTolerance,
    ) -> Result<CornerAction, PlanningError> {
        Ok(CornerAction::Preserve)
    }
}

/// Construct local circular fillets in Cartesian millimeter spaces.
#[derive(Clone, Copy, Debug, Default)]
pub struct CircularBlendingStrategy;

impl PathStrategy for CircularBlendingStrategy {
    /**
     * Allocate at most 45% of each arm to its shared corner. Even two
     * saturated neighbors retain at least 10% of the intermediate line.
     */
    fn transition(
        &self,
        blocks: &[MotionBlock],
        index: usize,
        tolerance: PathTolerance,
    ) -> Result<CornerAction, PlanningError> {
        let [left, right, ..] = blocks.get(index..).unwrap_or_default() else {
            return Err(PlanningError::InvalidTransition { index });
        };
        let incoming = left.geometry();
        let outgoing = right.geometry();
        let (start, corner) = incoming.endpoints();
        let (joint, end) = outgoing.endpoints();
        if corner != joint {
            return Err(PlanningError::Disconnected { index: index + 1 });
        }
        if incoming.linear().is_none()
            || outgoing.linear().is_none()
            || incoming.axis_space().axes().iter().any(|axis| {
                axis.kind() != AxisKind::Linear || axis.unit() != &AxisUnit::Millimeters
            })
        {
            return Ok(CornerAction::Fallback(BlendFallback::UnsupportedGeometry));
        }
        let first = euclidean_linear_length(start, corner)?.value();
        let second = euclidean_linear_length(corner, end)?.value();
        let max_trim = first.min(second) * 0.45;
        if max_trim <= 0.0 {
            return Ok(CornerAction::Fallback(BlendFallback::InsufficientLength));
        }
        // Both collinearity and reversal collapse the turning plane.
        let mut difference: Scalar = 0.0;
        let mut sum: Scalar = 0.0;
        for ((a, b), c) in start
            .as_slice()
            .iter()
            .zip(corner.as_slice())
            .zip(end.as_slice())
        {
            let u = (b - a) / first;
            let v = (c - b) / second;
            difference = difference.hypot(u - v);
            sum = sum.hypot(u + v);
        }
        if difference.min(sum) <= Scalar::EPSILON.sqrt() {
            return Ok(CornerAction::Fallback(BlendFallback::DegenerateCorner));
        }
        let arc = match CircularPath::fillet(start, corner, end, tolerance.value(), max_trim) {
            Ok(arc) => arc,
            Err(PlanningError::UnsupportedGeometry) => {
                return Ok(CornerAction::Fallback(BlendFallback::InsufficientPrecision));
            }
            Err(error) => return Err(error),
        };
        Ok(CornerAction::Replace {
            radius: Some(arc.radius()),
            deviation_bound: arc.deviation_bound(),
            geometry: Geometry::from_curve(arc)?,
        })
    }
}
