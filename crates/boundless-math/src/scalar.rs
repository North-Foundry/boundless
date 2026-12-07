use crate::MathError;

/// Native double-precision representation for coordinates and progress.
pub type Scalar = f64;

/**
 * Interpolate finite scalars at normalized progress in [0, 1], preserving
 * the stored endpoints. Reject invalid inputs or an unrepresentable result.
 */
pub fn interpolate_component(
    start: Scalar,
    target: Scalar,
    progress: Scalar,
) -> Result<Scalar, MathError> {
    if !start.is_finite() || !target.is_finite() {
        return Err(MathError::NonFiniteInput);
    }
    match progress {
        0.0 => Ok(start),
        1.0 => Ok(target),
        progress if (0.0..1.0).contains(&progress) => {
            if start == target {
                return Ok(start);
            }
            let value = if start.is_sign_negative() != target.is_sign_negative() {
                // Subtraction across zero can overflow or lose a small residual.
                if progress == 0.5 {
                    (start + target) * 0.5
                } else {
                    start * (1.0 - progress) + target * progress
                }
            } else {
                let difference = target - start;
                if progress <= 0.5 {
                    difference.mul_add(progress, start)
                } else {
                    (-difference).mul_add(1.0 - progress, target)
                }
            };
            finite_result(value).map(|value| value.clamp(start.min(target), start.max(target)))
        }
        _ => Err(MathError::InvalidProgress),
    }
}

/**
 * Require a positive dimension and finite components for stored coordinates.
 */
pub(crate) fn validate_components(components: &[Scalar]) -> Result<(), MathError> {
    if components.is_empty() {
        return Err(MathError::InvalidDimension);
    }
    if components.iter().any(|component| !component.is_finite()) {
        return Err(MathError::NonFiniteInput);
    }
    Ok(())
}

/**
 * Reject mismatched runtime dimensions before pairing components.
 */
pub(crate) fn require_dimension(expected: usize, actual: usize) -> Result<(), MathError> {
    if expected != actual {
        return Err(MathError::DimensionMismatch { expected, actual });
    }
    Ok(())
}

/**
 * Reject overflow or an invalid floating-point arithmetic result.
 */
pub(crate) fn finite_result(value: Scalar) -> Result<Scalar, MathError> {
    if !value.is_finite() {
        return Err(MathError::NonFiniteResult);
    }
    Ok(value)
}

/**
 * Allocate validated positive-dimensional storage initialized to zero.
 */
pub(crate) fn zero_components(dimension: usize) -> Result<Vec<Scalar>, MathError> {
    if dimension == 0 {
        return Err(MathError::InvalidDimension);
    }
    let mut components = Vec::new();
    components
        .try_reserve_exact(dimension)
        .map_err(|_| MathError::AllocationFailed { dimension })?;
    components.resize(dimension, 0.0);
    Ok(components)
}
