use crate::{DenseMatrix, MathError, Scalar};

/**
 * Reject zero dimensions and unrepresentable matrix sizes.
 */
pub(crate) fn validate_shape(rows: usize, columns: usize) -> Result<(), MathError> {
    if rows == 0 || columns == 0 {
        return Err(MathError::InvalidDimension);
    }
    rows.checked_mul(columns)
        .ok_or(MathError::DimensionOverflow)?;
    Ok(())
}

/**
 * Validate one solve request before implementation-specific work begins.
 */
pub(crate) fn validate_problem(
    matrix: &DenseMatrix,
    right_hand_side: &[Scalar],
    output: &[Scalar],
) -> Result<(), MathError> {
    let rows = matrix.rows();
    let columns = matrix.columns();
    validate_shape(rows, columns)?;
    if right_hand_side.len() != rows {
        return Err(MathError::DimensionMismatch {
            expected: rows,
            actual: right_hand_side.len(),
        });
    }
    if output.len() != columns {
        return Err(MathError::DimensionMismatch {
            expected: columns,
            actual: output.len(),
        });
    }
    if matrix.values().iter().any(|value| !value.is_finite())
        || right_hand_side.iter().any(|value| !value.is_finite())
    {
        return Err(MathError::NonFiniteInput);
    }
    Ok(())
}

/**
 * Sum storage requirements, rejecting integer overflow.
 */
pub(crate) fn workspace_scalars(parts: &[usize]) -> Result<usize, MathError> {
    parts.iter().try_fold(0usize, |sum, part| {
        sum.checked_add(*part).ok_or(MathError::DimensionOverflow)
    })
}

/**
 * Compute a Euclidean norm without intermediate overflow or underflow.
 */
pub(crate) fn stable_norm(values: &[Scalar]) -> Scalar {
    let maximum = values
        .iter()
        .map(|value| value.abs())
        .fold(0.0, Scalar::max);
    if maximum == 0.0 || !maximum.is_finite() {
        return maximum;
    }
    let mut sum = 0.0;
    for value in values {
        let scaled = value / maximum;
        sum = scaled.mul_add(scaled, sum);
    }
    maximum * sum.sqrt()
}

/**
 * Compute `||A*x - b||` into caller-provided residual scratch storage.
 */
pub(crate) fn residual_norm(
    matrix: &DenseMatrix,
    output: &[Scalar],
    right_hand_side: &[Scalar],
    residual: &mut [Scalar],
) -> Result<Scalar, MathError> {
    let rows = matrix.rows();
    if residual.len() < rows {
        return Err(MathError::InsufficientWorkspace {
            required_scalars: rows,
            required_indices: 0,
            available_scalars: residual.len(),
            available_indices: 0,
        });
    }
    for (row, residual_value) in residual.iter_mut().enumerate().take(rows) {
        let mut sum = 0.0;
        for (column, &output_value) in output.iter().enumerate() {
            let value = matrix
                .value(row, column)
                .ok_or(MathError::InvalidMatrixShape)?;
            sum = value.mul_add(output_value, sum);
        }
        *residual_value = sum - right_hand_side[row];
        if !residual_value.is_finite() {
            return Err(MathError::NonFiniteResult);
        }
    }
    let norm = stable_norm(&residual[..rows]);
    if !norm.is_finite() {
        return Err(MathError::NonFiniteResult);
    }
    Ok(norm)
}
