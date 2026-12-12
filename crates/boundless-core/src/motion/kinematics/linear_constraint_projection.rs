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

    project_displacements(
        start
            .as_slice()
            .iter()
            .zip(target.as_slice())
            .map(|(&start, &target)| target - start),
        limits,
    )
}

/**
 * Project limits using already measured affine coordinate displacements.
 * The slice must follow the axis order declared by the limits.
 */
pub(crate) fn project_linear_displacements(
    displacements: &[Scalar],
    limits: &AxisKinematicLimits,
) -> Result<ProgressConstraints, KinematicError> {
    if displacements.len() != limits.axis_space().dimension() {
        return Err(KinematicError::DimensionMismatch {
            expected: limits.axis_space().dimension(),
            actual: displacements.len(),
        });
    }

    project_displacements(displacements.iter().copied(), limits)
}

/**
 * Apply the shared per-axis minima to an ordered affine displacement stream.
 */
fn project_displacements(
    displacements: impl IntoIterator<Item = Scalar>,
    limits: &AxisKinematicLimits,
) -> Result<ProgressConstraints, KinematicError> {
    let mut velocity: Option<Scalar> = None;
    let mut acceleration: Option<Scalar> = None;
    let mut deceleration: Option<Scalar> = None;
    let mut jerk: Option<Scalar> = None;
    let mut moving = false;
    for (axis_index, (displacement, limit)) in
        displacements.into_iter().zip(limits.as_slice()).enumerate()
    {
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
            let value = physical_quotient(configured, magnitude).ok_or(
                KinematicError::UnrepresentableConstraint {
                    axis_index,
                    parameter,
                },
            )?;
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

/**
 * Divide positive finite values and step down only when the rounded quotient
 * produces a represented product above its numerator.
 */
pub(crate) fn conservative_quotient(numerator: Scalar, denominator: Scalar) -> Option<Scalar> {
    let quotient = numerator / denominator;
    if !quotient.is_finite() || quotient <= 0.0 {
        return None;
    }
    let conservative = if quotient * denominator > numerator {
        quotient.next_down()
    } else {
        quotient
    };
    (conservative.is_finite() && conservative > 0.0).then_some(conservative)
}

/**
 * Physical axis bounds also cover a positive exact residual that disappears
 * when the product rounds back to the configured value. A binary64 product
 * has at most 106 significant bits. For tiny budgets scale both terms by
 * 2^128 so even the low product bits survive the fused subtraction. Scaling
 * the smaller factor cannot overflow here because the product is tiny.
 */
fn physical_quotient(limit: Scalar, magnitude: Scalar) -> Option<Scalar> {
    let q = limit / magnitude;
    if !q.is_finite() || q <= 0.0 {
        return None;
    }
    let residual = if limit < Scalar::MIN_POSITIVE / (Scalar::EPSILON * Scalar::EPSILON) {
        const SCALE: Scalar = Scalar::from_bits((1023 + 128) << 52);
        (q.min(magnitude) * SCALE).mul_add(q.max(magnitude), -(limit * SCALE))
    } else {
        q.mul_add(magnitude, -limit)
    };
    let bound = if residual > 0.0 { q.next_down() } else { q };
    (bound > 0.0).then_some(bound)
}
