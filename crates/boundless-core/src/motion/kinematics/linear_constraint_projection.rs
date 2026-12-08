use boundless_math::Scalar;

use super::{AxisKinematicLimits, KinematicError, ProgressConstraints};
use crate::Position;

/**
 * Project per-axis kinematic limits onto one normalized progress parameter
 * for an affine movement. Stationary axes do not participate, and each
 * derivative minimum is computed independently.
 */
pub fn project_linear_constraints(
    start: &Position,
    target: &Position,
    limits: &AxisKinematicLimits,
) -> Result<ProgressConstraints, KinematicError> {
    if !start.axis_space().is_compatible(target.axis_space())
        || !limits.axis_space().is_compatible(start.axis_space())
    {
        return Err(KinematicError::IncompatibleAxisSpace);
    }

    let mut velocity: Option<Scalar> = None;
    let mut acceleration: Option<Scalar> = None;
    let mut deceleration: Option<Scalar> = None;
    let mut jerk: Option<Scalar> = None;
    let mut moving = false;
    for (axis_index, ((&start_value, &target_value), limit)) in start
        .as_slice()
        .iter()
        .zip(target.as_slice())
        .zip(limits.as_slice())
        .enumerate()
    {
        let displacement = target_value - start_value;
        if !displacement.is_finite() {
            return Err(KinematicError::NumericalFailure {
                operation: "axis displacement",
            });
        }
        if displacement == 0.0 {
            continue;
        }
        moving = true;
        let magnitude = displacement.abs();
        for (parameter, configured, projected) in [
            ("velocity", limit.max_velocity(), &mut velocity),
            ("acceleration", limit.max_acceleration(), &mut acceleration),
            ("deceleration", limit.max_deceleration(), &mut deceleration),
            ("jerk", limit.max_jerk(), &mut jerk),
        ] {
            let Some(configured) = configured else {
                continue;
            };
            let value = configured / magnitude;
            if !value.is_finite() || value <= 0.0 {
                return Err(KinematicError::UnrepresentableConstraint {
                    axis_index,
                    parameter,
                });
            }
            let current = projected
                .as_ref()
                .map_or(value, |&current| current.min(value));
            *projected = Some(current);
        }
    }

    if !moving {
        return Err(KinematicError::ZeroLength);
    }
    ProgressConstraints::new(velocity, acceleration, deceleration, jerk)
}
