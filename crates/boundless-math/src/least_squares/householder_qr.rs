use crate::{DenseMatrix, MathError, Scalar};

use super::contract::{
    LeastSquaresDiagnostics, LeastSquaresSolver, LeastSquaresWorkspace, WorkspaceRequirements,
};
use super::validation::{stable_norm, validate_problem, validate_shape, workspace_scalars};

/// Default relative pivot tolerance for rank detection.
const DEFAULT_RANK_TOLERANCE: Scalar = 1e-12;

/// Householder QR least squares with deterministic column pivoting.
///
/// The factorization operates directly on the rectangular matrix and never
/// forms `Aᵀ A`. Each reflector is applied in compact form to the remaining
/// columns and to the transformed right-hand side. The orthogonal matrix `Q`
/// is never constructed.
///
/// Supported shapes: full-column-rank square and overdetermined systems. Wide
/// systems report [`MathError::UnsupportedSystemShape`]. Numerical rank is
/// estimated from the magnitude of the triangular diagonal relative to the
/// largest original column norm. Rank-deficient systems report
/// [`MathError::RankDeficientSystem`]; this implementation does not compute a
/// minimum-norm solution.
///
/// Allocation: [`LeastSquaresSolver::solve`] performs no allocation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HouseholderQR {
    rank_tolerance: Scalar,
}

impl HouseholderQR {
    /**
     * Create a solver with the default relative rank tolerance.
     */
    pub const fn new() -> Self {
        Self {
            rank_tolerance: DEFAULT_RANK_TOLERANCE,
        }
    }

    /**
     * Replace the dimensionless relative rank tolerance.
     *
     * The tolerance must be finite and within `[0, 1)`. A zero tolerance
     * detects only exactly zero pivots.
     */
    pub fn with_rank_tolerance(mut self, tolerance: Scalar) -> Result<Self, MathError> {
        if !tolerance.is_finite() || !(0.0..1.0).contains(&tolerance) {
            return Err(MathError::InvalidTolerance);
        }
        self.rank_tolerance = tolerance;
        Ok(self)
    }

    /**
     * Return the configured relative rank tolerance.
     */
    pub const fn rank_tolerance(self) -> Scalar {
        self.rank_tolerance
    }
}

impl Default for HouseholderQR {
    /**
     * Return the default rank tolerance.
     */
    fn default() -> Self {
        Self::new()
    }
}

impl LeastSquaresSolver for HouseholderQR {
    /**
     * Report storage for the compact factorization, transformed right-hand
     * side, reflector coefficients, solution and column permutation.
     */
    fn workspace_requirements(
        &self,
        rows: usize,
        columns: usize,
    ) -> Result<WorkspaceRequirements, MathError> {
        validate_shape(rows, columns)?;
        if rows < columns {
            return Err(MathError::UnsupportedSystemShape { rows, columns });
        }
        let matrix = rows
            .checked_mul(columns)
            .ok_or(MathError::DimensionOverflow)?;
        let scalars = workspace_scalars(&[matrix, rows, columns, columns])?;
        Ok(WorkspaceRequirements::new(scalars, columns))
    }

    /**
     * Factor, solve and restore the original column order.
     */
    fn solve(
        &self,
        matrix: &DenseMatrix,
        right_hand_side: &[Scalar],
        output: &mut [Scalar],
        workspace: &mut LeastSquaresWorkspace,
    ) -> Result<LeastSquaresDiagnostics, MathError> {
        validate_problem(matrix, right_hand_side, output)?;
        let rows = matrix.rows();
        let columns = matrix.columns();
        let requirements = self.workspace_requirements(rows, columns)?;
        let (scalars, indices) =
            workspace.split_mut(requirements.scalars(), requirements.indices())?;
        let matrix_length = rows
            .checked_mul(columns)
            .ok_or(MathError::DimensionOverflow)?;
        let (factor, rest) = scalars.split_at_mut(matrix_length);
        let (transformed, rest) = rest.split_at_mut(rows);
        let (reflectors, solution) = rest.split_at_mut(columns);
        let permutation = &mut indices[..columns];

        for (slot, value) in factor.iter_mut().zip(matrix.values().iter()) {
            *slot = *value;
        }
        transformed.copy_from_slice(right_hand_side);
        for (index, slot) in permutation.iter_mut().enumerate() {
            *slot = index;
        }
        let scale = (0..columns)
            .map(|column| column_norm(factor, rows, columns, 0, column))
            .fold(0.0 as Scalar, Scalar::max);
        if !scale.is_finite() {
            return Err(MathError::NumericalFailure);
        }
        if scale == 0.0 {
            return Err(MathError::RankDeficientSystem { rank: 0, columns });
        }

        let mut rank = columns;
        for (pivot_column, coefficient) in reflectors.iter_mut().enumerate() {
            let mut selected = pivot_column;
            let mut selected_norm = column_norm(factor, rows, columns, pivot_column, pivot_column);
            for candidate in (pivot_column + 1)..columns {
                let norm = column_norm(factor, rows, columns, pivot_column, candidate);
                if norm > selected_norm {
                    selected = candidate;
                    selected_norm = norm;
                }
            }
            if selected != pivot_column {
                swap_columns(factor, rows, columns, pivot_column, selected);
                permutation.swap(pivot_column, selected);
            }
            if selected_norm <= self.rank_tolerance * scale {
                rank = pivot_column;
                break;
            }
            let diagonal = reflector(
                factor,
                rows,
                columns,
                pivot_column,
                selected_norm,
                coefficient,
            )?;
            apply_to_vector(
                factor,
                rows,
                columns,
                pivot_column,
                *coefficient,
                transformed,
            )?;
            if diagonal == 0.0 {
                rank = pivot_column;
                break;
            }
        }
        if rank < columns {
            return Err(MathError::RankDeficientSystem { rank, columns });
        }
        if factor.iter().any(|value| !value.is_finite())
            || transformed.iter().any(|value| !value.is_finite())
        {
            return Err(MathError::NumericalFailure);
        }

        for row in (0..columns).rev() {
            let mut sum = transformed[row];
            for column in (row + 1)..columns {
                sum -= factor[row * columns + column] * solution[column];
            }
            let diagonal = factor[row * columns + row];
            if diagonal == 0.0 || !diagonal.is_finite() {
                return Err(MathError::NumericalFailure);
            }
            solution[row] = sum / diagonal;
            if !solution[row].is_finite() {
                return Err(MathError::NonFiniteResult);
            }
        }
        if solution.iter().any(|value| !value.is_finite()) {
            return Err(MathError::NonFiniteResult);
        }
        let residual = stable_norm(&transformed[columns..rows]);
        if !residual.is_finite() {
            return Err(MathError::NonFiniteResult);
        }
        // Commit only after every fallible mathematical operation has
        // succeeded. A failure above leaves the caller's output untouched.
        for (column, &original) in permutation.iter().enumerate() {
            output[original] = solution[column];
        }
        Ok(LeastSquaresDiagnostics {
            residual_norm: residual,
            estimated_rank: Some(rank),
            ..LeastSquaresDiagnostics::new(residual)
        })
    }
}

/**
 * Compute the norm of one active column segment using scaling.
 */
fn column_norm(
    factor: &[Scalar],
    rows: usize,
    columns: usize,
    start_row: usize,
    column: usize,
) -> Scalar {
    let mut maximum = 0.0;
    for row in start_row..rows {
        let value = factor[row * columns + column].abs();
        if value > maximum {
            maximum = value;
        }
    }
    if maximum == 0.0 || !maximum.is_finite() {
        return maximum;
    }
    let mut sum = 0.0;
    for row in start_row..rows {
        let scaled = factor[row * columns + column] / maximum;
        sum = scaled.mul_add(scaled, sum);
    }
    maximum * sum.sqrt()
}

/**
 * Swap two complete columns of the compact factorization.
 */
fn swap_columns(factor: &mut [Scalar], rows: usize, columns: usize, left: usize, right: usize) {
    for row in 0..rows {
        factor.swap(row * columns + left, row * columns + right);
    }
}

/**
 * Build one compact Householder reflector and apply it to later columns.
 *
 * Returns the resulting triangular diagonal. A column already in triangular
 * form produces a zero reflector coefficient and preserves its diagonal.
 */
fn reflector(
    factor: &mut [Scalar],
    rows: usize,
    columns: usize,
    column: usize,
    norm: Scalar,
    coefficient: &mut Scalar,
) -> Result<Scalar, MathError> {
    let diagonal = factor[column * columns + column];
    let alpha = -norm.copysign(diagonal);
    let first = diagonal - alpha;
    if first == 0.0 {
        *coefficient = 0.0;
        return Ok(diagonal);
    }
    if !first.is_finite() {
        return Err(MathError::NumericalFailure);
    }
    for row in (column + 1)..rows {
        factor[row * columns + column] /= first;
    }
    let mut norm_squared = 1.0;
    for row in (column + 1)..rows {
        let value = factor[row * columns + column];
        norm_squared = value.mul_add(value, norm_squared);
    }
    if !norm_squared.is_finite() || norm_squared == 0.0 {
        return Err(MathError::NumericalFailure);
    }
    *coefficient = 2.0 / norm_squared;
    factor[column * columns + column] = alpha;
    for target in (column + 1)..columns {
        let mut dot = factor[column * columns + target];
        for row in (column + 1)..rows {
            dot = factor[row * columns + column].mul_add(factor[row * columns + target], dot);
        }
        let adjustment = *coefficient * dot;
        factor[column * columns + target] -= adjustment;
        for row in (column + 1)..rows {
            factor[row * columns + target] =
                factor[row * columns + column].mul_add(-adjustment, factor[row * columns + target]);
        }
    }
    Ok(alpha)
}

/**
 * Apply one stored reflector to a dense vector segment.
 */
fn apply_to_vector(
    factor: &[Scalar],
    rows: usize,
    columns: usize,
    column: usize,
    coefficient: Scalar,
    vector: &mut [Scalar],
) -> Result<(), MathError> {
    if coefficient == 0.0 {
        return Ok(());
    }
    let mut dot = vector[column];
    for row in (column + 1)..rows {
        dot = factor[row * columns + column].mul_add(vector[row], dot);
    }
    let adjustment = coefficient * dot;
    vector[column] -= adjustment;
    for row in (column + 1)..rows {
        vector[row] = factor[row * columns + column].mul_add(-adjustment, vector[row]);
    }
    if vector[column..rows].iter().any(|value| !value.is_finite()) {
        return Err(MathError::NonFiniteResult);
    }
    Ok(())
}
