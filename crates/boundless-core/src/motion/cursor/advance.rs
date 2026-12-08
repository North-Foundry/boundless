use std::time::Duration;

use boundless_math::Scalar;

use super::{CursorBoundary, CursorError};
use crate::{AxisUnit, motion::planning::duration::distance_duration};

/// Staged distance and budget results shared by path and trajectory cursors.
pub(in crate::motion) struct DistanceAdvance {
    pub distance: Scalar,
    pub consumed_time: Duration,
    pub boundary: Option<CursorBoundary>,
    pub moved: bool,
}

/**
 * Apply signed, unit-checked distance advancement without mutating cursor
 * state. Exact boundary time uses the planner's binary64-ratio ceiling; float
 * distance multiplication is used only when the boundary is outside the tick.
 */
pub(in crate::motion) fn advance_distance(
    current: Scalar,
    total: Scalar,
    velocity: Scalar,
    unit: &AxisUnit,
    expected_unit: &AxisUnit,
    available_time: Duration,
) -> Result<DistanceAdvance, CursorError> {
    if !velocity.is_finite() {
        return Err(CursorError::InvalidVelocity(velocity));
    }
    if unit != expected_unit {
        return Err(CursorError::UnitMismatch {
            expected: expected_unit.clone(),
            actual: unit.clone(),
        });
    }
    if total == 0.0 {
        return Ok(DistanceAdvance {
            distance: 0.0,
            consumed_time: Duration::ZERO,
            boundary: Some(CursorBoundary::Coincident),
            moved: false,
        });
    }
    if velocity == 0.0 || available_time.is_zero() {
        return Ok(DistanceAdvance {
            distance: current,
            consumed_time: Duration::ZERO,
            boundary: None,
            moved: false,
        });
    }

    let (to_boundary, boundary) = if velocity > 0.0 {
        (total - current, CursorBoundary::End)
    } else {
        (current, CursorBoundary::Start)
    };
    if to_boundary == 0.0 {
        return Ok(DistanceAdvance {
            distance: current,
            consumed_time: Duration::ZERO,
            boundary: None,
            moved: false,
        });
    }
    if let Some(consumed_time) =
        distance_duration(to_boundary, velocity.abs()).filter(|&time| time <= available_time)
    {
        return Ok(DistanceAdvance {
            distance: if velocity > 0.0 { total } else { 0.0 },
            consumed_time,
            boundary: Some(boundary),
            moved: true,
        });
    }

    let delta = velocity * available_time.as_secs_f64();
    if !delta.is_finite() {
        return Err(CursorError::InvalidAdvancement);
    }
    let mut distance = current + delta;
    // The exact time comparison says this tick is interior. Keep rounded
    // multiplication from reporting the terminal boundary prematurely.
    if velocity > 0.0 && distance >= total {
        distance = Scalar::next_down(total);
    } else if velocity < 0.0 && distance <= 0.0 {
        distance = Scalar::next_up(0.0);
    }
    distance = distance.clamp(0.0, total);
    Ok(DistanceAdvance {
        distance,
        consumed_time: available_time,
        boundary: None,
        moved: distance != current,
    })
}
