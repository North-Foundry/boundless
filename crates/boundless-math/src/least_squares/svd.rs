use crate::{DenseMatrix, MathError, Scalar};

use super::contract::{
    LeastSquaresDiagnostics, LeastSquaresSolver, LeastSquaresWorkspace, WorkspaceRequirements,
};
use super::validation::{
    residual_norm, stable_norm, validate_problem, validate_shape, workspace_scalars,
};

/// Default dimensionless singular-value rank tolerance.
const DEFAULT_RELATIVE_RANK_TOLERANCE: Scalar = 1e-12;
/// Default absolute singular-value rank tolerance.
const DEFAULT_ABSOLUTE_RANK_TOLERANCE: Scalar = 0.0;
/// Default maximum number of cyclic Jacobi sweeps.
const DEFAULT_MAX_SWEEPS: usize = 100;
/// Relative off-diagonal convergence tolerance for Jacobi rotations.
const JACOBI_TOLERANCE: Scalar = 1e-15;

/// One-sided Jacobi singular-value least squares.
///
/// Columns of `A` (or of `Aᵀ` for wide systems) are orthogonalized by cyclic
/// Jacobi rotations while accumulating right singular vectors. Singular values
/// are the resulting column norms. The pseudoinverse truncates singular values
/// below `max(absolute, relative * largest)`, which yields a minimum-norm
/// least-squares solution for square, overdetermined, underdetermined and
/// rank-deficient systems.
///
/// The decomposition is bounded by a configurable sweep limit. Exhausting the
/// limit reports [`MathError::SolverDidNotConverge`] with the actual sweep count
/// and never publishes an incomplete solution.
///
/// Allocation: [`LeastSquaresSolver::solve`] performs no allocation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SvdLeastSquares {
    relative_rank_tolerance: Scalar,
    absolute_rank_tolerance: Scalar,
    max_sweeps: usize,
}

impl SvdLeastSquares {
    /**
     * Create a solver with the documented default tolerances and sweep limit.
     */
    pub const fn new() -> Self {
        Self {
            relative_rank_tolerance: DEFAULT_RELATIVE_RANK_TOLERANCE,
            absolute_rank_tolerance: DEFAULT_ABSOLUTE_RANK_TOLERANCE,
            max_sweeps: DEFAULT_MAX_SWEEPS,
        }
    }

    /**
     * Replace the absolute and relative singular-value rank tolerances.
     */
    pub fn with_rank_tolerances(
        mut self,
        absolute: Scalar,
        relative: Scalar,
    ) -> Result<Self, MathError> {
        if !absolute.is_finite() || !relative.is_finite() || absolute < 0.0 || relative < 0.0 {
            return Err(MathError::InvalidTolerance);
        }
        self.absolute_rank_tolerance = absolute;
        self.relative_rank_tolerance = relative;
        Ok(self)
    }

    /**
     * Replace the positive maximum number of Jacobi sweeps.
     */
    pub fn with_max_sweeps(mut self, sweeps: usize) -> Result<Self, MathError> {
        if sweeps == 0 {
            return Err(MathError::InvalidConfiguration {
                reason: "maximum sweeps must be positive".to_owned(),
            });
        }
        self.max_sweeps = sweeps;
        Ok(self)
    }

    /**
     * Return the absolute rank tolerance.
     */
    pub const fn absolute_rank_tolerance(self) -> Scalar {
        self.absolute_rank_tolerance
    }

    /**
     * Return the relative rank tolerance.
     */
    pub const fn relative_rank_tolerance(self) -> Scalar {
        self.relative_rank_tolerance
    }

    /**
     * Return the maximum sweep count.
     */
    pub const fn max_sweeps(self) -> usize {
        self.max_sweeps
    }
}

impl Default for SvdLeastSquares {
    /**
     * Return the default SVD configuration.
     */
    fn default() -> Self {
        Self::new()
    }
}

impl LeastSquaresSolver for SvdLeastSquares {
    /**
     * Report storage for the working matrix, right singular vectors, singular
     * values, transformed coefficients, solution and residual scratch.
     */
    fn workspace_requirements(
        &self,
        rows: usize,
        columns: usize,
    ) -> Result<WorkspaceRequirements, MathError> {
        validate_shape(rows, columns)?;
        let matrix = rows
            .checked_mul(columns)
            .ok_or(MathError::DimensionOverflow)?;
        let vectors = rows
            .min(columns)
            .checked_mul(rows.min(columns))
            .ok_or(MathError::DimensionOverflow)?;
        let singular = rows.min(columns);
        let scalars = workspace_scalars(&[matrix, vectors, singular, singular, columns, rows])?;
        Ok(WorkspaceRequirements::new(scalars, 0))
    }

    /**
     * Decompose, truncate insignificant singular values and solve.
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
        let singular_count = rows.min(columns);
        let requirements = self.workspace_requirements(rows, columns)?;
        let (scalars, _) = workspace.split_mut(requirements.scalars(), 0)?;
        let matrix_length = rows
            .checked_mul(columns)
            .ok_or(MathError::DimensionOverflow)?;
        let (working, rest) = scalars.split_at_mut(matrix_length);
        let (right_vectors, rest) = rest.split_at_mut(singular_count * singular_count);
        let (singular_values, rest) = rest.split_at_mut(singular_count);
        let (transformed, rest) = rest.split_at_mut(singular_count);
        let (solution, residual) = rest.split_at_mut(columns);
        copy_working_matrix(matrix, working, rows, columns)?;
        let scale = working
            .iter()
            .map(|value| value.abs())
            .fold(0.0 as Scalar, Scalar::max);
        if scale == 0.0 {
            solution.fill(0.0);
            output.copy_from_slice(solution);
            let residual_norm = stable_norm(right_hand_side);
            return Ok(LeastSquaresDiagnostics {
                residual_norm,
                estimated_rank: Some(0),
                largest_singular_value: Some(0.0),
                smallest_retained_singular_value: None,
                rank_threshold: Some(self.absolute_rank_tolerance),
                condition_number: None,
                iterations: Some(0),
                converged: true,
            });
        }
        for value in working.iter_mut() {
            *value /= scale;
        }
        right_vectors.fill(0.0);
        for index in 0..singular_count {
            right_vectors[index * singular_count + index] = 1.0;
        }
        let sweeps = decompose(
            working,
            right_vectors,
            singular_count,
            max(rows, columns),
            self.max_sweeps,
        )?;
        if sweeps == self.max_sweeps
            && !converged_within(working, singular_count, max(rows, columns))
        {
            return Err(MathError::SolverDidNotConverge { iterations: sweeps });
        }

        for column in 0..singular_count {
            let mut maximum = 0.0;
            for row in 0..max(rows, columns) {
                let value = working[row * singular_count + column].abs();
                if value > maximum {
                    maximum = value;
                }
            }
            singular_values[column] = if maximum > 0.0 {
                let mut sum = 0.0;
                for row in 0..max(rows, columns) {
                    let scaled = working[row * singular_count + column] / maximum;
                    sum = scaled.mul_add(scaled, sum);
                }
                maximum * sum.sqrt()
            } else {
                0.0
            };
        }
        sort_descending(
            singular_values,
            working,
            right_vectors,
            singular_count,
            max(rows, columns),
        );
        let largest = singular_values[0] * scale;
        let threshold = self
            .absolute_rank_tolerance
            .max(self.relative_rank_tolerance * largest);
        let mut rank = 0;
        for value in singular_values.iter() {
            if *value * scale > threshold {
                rank += 1;
            }
        }
        if rows >= columns {
            for index in 0..singular_count {
                if index < rank {
                    let mut dot = 0.0;
                    for row in 0..rows {
                        dot = working[row * singular_count + index]
                            .mul_add(right_hand_side[row], dot);
                    }
                    transformed[index] =
                        dot / (scale * singular_values[index] * singular_values[index]);
                } else {
                    transformed[index] = 0.0;
                }
            }
            for column in 0..columns {
                let mut sum = 0.0;
                for index in 0..singular_count {
                    sum = right_vectors[column * singular_count + index]
                        .mul_add(transformed[index], sum);
                }
                solution[column] = sum;
            }
        } else {
            for index in 0..singular_count {
                let mut sum = 0.0;
                for row in 0..singular_count {
                    sum = right_vectors[row * singular_count + index]
                        .mul_add(right_hand_side[row], sum);
                }
                transformed[index] = sum;
            }
            solution.fill(0.0);
            for index in 0..rank {
                let coefficient =
                    transformed[index] / (scale * singular_values[index] * singular_values[index]);
                for row in 0..columns {
                    solution[row] =
                        working[row * singular_count + index].mul_add(coefficient, solution[row]);
                }
            }
        }
        if solution.iter().any(|value| !value.is_finite()) {
            return Err(MathError::NonFiniteResult);
        }
        let residual_norm = residual_norm(matrix, solution, right_hand_side, residual)?;
        output.copy_from_slice(solution);
        let smallest = (rank > 0).then(|| singular_values[rank - 1] * scale);
        Ok(LeastSquaresDiagnostics {
            residual_norm,
            estimated_rank: Some(rank),
            largest_singular_value: Some(largest),
            smallest_retained_singular_value: smallest,
            rank_threshold: Some(threshold),
            condition_number: smallest.map(|smallest| largest / smallest),
            iterations: Some(sweeps),
            converged: true,
        })
    }
}

/**
 * Copy `A` into the tall working matrix, transposing wide inputs.
 */
fn copy_working_matrix(
    matrix: &DenseMatrix,
    working: &mut [Scalar],
    rows: usize,
    columns: usize,
) -> Result<(), MathError> {
    if rows >= columns {
        for (slot, value) in working.iter_mut().zip(matrix.values().iter()) {
            *slot = *value;
        }
    } else {
        for row in 0..rows {
            for column in 0..columns {
                working[column * rows + row] = matrix
                    .value(row, column)
                    .ok_or(MathError::InvalidMatrixShape)?;
            }
        }
    }
    Ok(())
}

/**
 * Run bounded cyclic one-sided Jacobi sweeps.
 */
fn decompose(
    working: &mut [Scalar],
    right_vectors: &mut [Scalar],
    singular_count: usize,
    working_rows: usize,
    max_sweeps: usize,
) -> Result<usize, MathError> {
    for sweep in 0..max_sweeps {
        let mut rotated = false;
        for left in 0..singular_count {
            for right in (left + 1)..singular_count {
                let mut left_norm = 0.0;
                let mut right_norm = 0.0;
                let mut cross = 0.0;
                for row in 0..working_rows {
                    let left_value = working[row * singular_count + left];
                    let right_value = working[row * singular_count + right];
                    left_norm = left_value.mul_add(left_value, left_norm);
                    right_norm = right_value.mul_add(right_value, right_norm);
                    cross = left_value.mul_add(right_value, cross);
                }
                if !left_norm.is_finite() || !right_norm.is_finite() || !cross.is_finite() {
                    return Err(MathError::NumericalFailure);
                }
                if left_norm == 0.0 || right_norm == 0.0 {
                    continue;
                }
                let product = left_norm * right_norm;
                if !product.is_finite() {
                    return Err(MathError::NumericalFailure);
                }
                if cross.abs() <= JACOBI_TOLERANCE * product.sqrt() {
                    continue;
                }
                let zeta = (right_norm - left_norm) / (2.0 * cross);
                let tangent = if zeta.is_infinite() {
                    0.0
                } else if zeta.is_nan() {
                    return Err(MathError::NumericalFailure);
                } else {
                    zeta.signum() / (zeta.abs() + (1.0 + zeta * zeta).sqrt())
                };
                let cosine = 1.0 / (1.0 + tangent * tangent).sqrt();
                let sine = tangent * cosine;
                if !cosine.is_finite() || !sine.is_finite() {
                    return Err(MathError::NumericalFailure);
                }
                for row in 0..working_rows {
                    let left_value = working[row * singular_count + left];
                    let right_value = working[row * singular_count + right];
                    working[row * singular_count + left] = cosine * left_value - sine * right_value;
                    working[row * singular_count + right] =
                        sine * left_value + cosine * right_value;
                }
                for row in 0..singular_count {
                    let left_value = right_vectors[row * singular_count + left];
                    let right_value = right_vectors[row * singular_count + right];
                    right_vectors[row * singular_count + left] =
                        cosine * left_value - sine * right_value;
                    right_vectors[row * singular_count + right] =
                        sine * left_value + cosine * right_value;
                }
                rotated = true;
            }
        }
        if working.iter().any(|value| !value.is_finite())
            || right_vectors.iter().any(|value| !value.is_finite())
        {
            return Err(MathError::NumericalFailure);
        }
        if !rotated {
            return Ok(sweep + 1);
        }
    }
    Ok(max_sweeps)
}

/**
 * Report whether one final sweep would make no further rotation.
 */
fn converged_within(working: &[Scalar], singular_count: usize, working_rows: usize) -> bool {
    if working.iter().any(|value| !value.is_finite()) {
        return false;
    }
    for left in 0..singular_count {
        for right in (left + 1)..singular_count {
            let mut left_norm = 0.0;
            let mut right_norm = 0.0;
            let mut cross = 0.0;
            for row in 0..working_rows {
                let left_value = working[row * singular_count + left];
                let right_value = working[row * singular_count + right];
                left_norm = left_value.mul_add(left_value, left_norm);
                right_norm = right_value.mul_add(right_value, right_norm);
                cross = left_value.mul_add(right_value, cross);
            }
            if left_norm == 0.0 || right_norm == 0.0 {
                continue;
            }
            if cross.abs() > JACOBI_TOLERANCE * (left_norm * right_norm).sqrt() {
                return false;
            }
        }
    }
    true
}

/**
 * Sort singular values descending and apply the same column permutation.
 */
fn sort_descending(
    singular_values: &mut [Scalar],
    working: &mut [Scalar],
    right_vectors: &mut [Scalar],
    singular_count: usize,
    working_rows: usize,
) {
    for target in 0..singular_count {
        let mut best = target;
        for candidate in (target + 1)..singular_count {
            if singular_values[candidate] > singular_values[best] {
                best = candidate;
            }
        }
        if best != target {
            singular_values.swap(target, best);
            for row in 0..working_rows {
                working.swap(row * singular_count + target, row * singular_count + best);
            }
            for row in 0..singular_count {
                right_vectors.swap(row * singular_count + target, row * singular_count + best);
            }
        }
    }
}

/**
 * Return the larger of two dimensions without an external dependency.
 */
fn max(left: usize, right: usize) -> usize {
    if left > right { left } else { right }
}
