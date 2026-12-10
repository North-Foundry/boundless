use crate::{DenseMatrix, MathError, Scalar};

use super::contract::{
    LeastSquaresDiagnostics, LeastSquaresSolver, LeastSquaresWorkspace, WorkspaceRequirements,
};
use super::scaling::{stable_product, stable_ratio};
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
            let residual_norm = stable_norm(right_hand_side);
            if !residual_norm.is_finite() {
                return Err(MathError::NonFiniteResult);
            }
            solution.fill(0.0);
            output.copy_from_slice(solution);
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
        let mut lost_column = false;
        for value in working.iter_mut() {
            let original = *value;
            *value /= scale;
            if original != 0.0 && *value == 0.0 {
                lost_column = true;
            }
        }
        if lost_column
            && self.relative_rank_tolerance == 0.0
            && self.absolute_rank_tolerance / scale == 0.0
        {
            // The normalized working matrix cannot represent a nonzero
            // direction that the requested rank policy would retain. Returning
            // a silently truncated solution would misrepresent the problem.
            return Err(MathError::NumericalFailure);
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
        // Rank decisions are made in the normalized matrix space. Multiplying
        // every singular value back to the original scale before comparing can
        // overflow or underflow even when the decision is representable.
        let largest_normalized = singular_values[0];
        let absolute_normalized = self.absolute_rank_tolerance / scale;
        let threshold_normalized =
            (self.relative_rank_tolerance * largest_normalized).max(absolute_normalized);
        let rank = singular_values
            .iter()
            .filter(|value| **value > threshold_normalized)
            .count();
        let rhs_scale = right_hand_side
            .iter()
            .fold(0.0 as Scalar, |maximum, value| maximum.max(value.abs()));
        if rows >= columns {
            for index in 0..singular_count {
                if index < rank {
                    let singular_value = singular_values[index];
                    let mut scaled_dot = 0.0;
                    if rhs_scale > 0.0 {
                        for row in 0..rows {
                            let left_vector =
                                working[row * singular_count + index] / singular_value;
                            let scaled_rhs = right_hand_side[row] / rhs_scale;
                            scaled_dot = left_vector.mul_add(scaled_rhs, scaled_dot);
                        }
                    }
                    let coefficient =
                        stable_ratio(&[scaled_dot, rhs_scale], &[scale, singular_value]);
                    if !coefficient.is_finite() {
                        return Err(MathError::NonFiniteResult);
                    }
                    transformed[index] = coefficient;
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
            if rhs_scale == 0.0 {
                transformed.fill(0.0);
            } else {
                for index in 0..singular_count {
                    let mut sum = 0.0;
                    for row in 0..singular_count {
                        let scaled_rhs = right_hand_side[row] / rhs_scale;
                        sum = right_vectors[row * singular_count + index].mul_add(scaled_rhs, sum);
                    }
                    transformed[index] = sum;
                }
            }
            solution.fill(0.0);
            for index in 0..rank {
                let singular_value = singular_values[index];
                let coefficient =
                    stable_ratio(&[transformed[index], rhs_scale], &[scale, singular_value]);
                if !coefficient.is_finite() {
                    return Err(MathError::NonFiniteResult);
                }
                for row in 0..columns {
                    let left_vector = working[row * singular_count + index] / singular_value;
                    solution[row] = left_vector.mul_add(coefficient, solution[row]);
                }
            }
        }
        if solution.iter().any(|value| !value.is_finite()) {
            return Err(MathError::NonFiniteResult);
        }
        let residual_norm = residual_norm(matrix, solution, right_hand_side, residual)?;
        output.copy_from_slice(solution);
        let largest = stable_product(&[largest_normalized, scale]);
        let smallest = (rank > 0)
            .then(|| stable_product(&[singular_values[rank - 1], scale]))
            .filter(|value| value.is_finite());
        let relative_largest =
            stable_product(&[self.relative_rank_tolerance, largest_normalized, scale]);
        let threshold = if relative_largest.is_finite() {
            relative_largest.max(self.absolute_rank_tolerance)
        } else {
            Scalar::INFINITY
        };
        let condition_number = (rank > 0).then(|| largest_normalized / singular_values[rank - 1]);
        Ok(LeastSquaresDiagnostics {
            residual_norm,
            estimated_rank: Some(rank),
            largest_singular_value: largest.is_finite().then_some(largest),
            smallest_retained_singular_value: smallest,
            rank_threshold: threshold.is_finite().then_some(threshold),
            condition_number: condition_number.filter(|value| value.is_finite()),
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
                let statistics =
                    pair_statistics(working, singular_count, working_rows, left, right)?;
                let Some(tangent) = rotation_tangent(&statistics) else {
                    continue;
                };
                let cosine = 1.0 / tangent.hypot(1.0);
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
            let Ok(statistics) =
                pair_statistics(working, singular_count, working_rows, left, right)
            else {
                return false;
            };
            if rotation_tangent(&statistics).is_some() {
                return false;
            }
        }
    }
    true
}

/// Scale-aware statistics for one pair of working columns.
///
/// Each column is normalized by its own largest magnitude before energies and
/// inner products are accumulated. The normalization cancels from the Jacobi
/// rotation angle, so tiny or huge columns do not overflow the squared norms.
struct PairStatistics {
    left_scale: Scalar,
    right_scale: Scalar,
    left_energy: Scalar,
    right_energy: Scalar,
    cross_energy: Scalar,
}

/**
 * Accumulate normalized column energies and the normalized cross product.
 */
fn pair_statistics(
    working: &[Scalar],
    singular_count: usize,
    working_rows: usize,
    left: usize,
    right: usize,
) -> Result<PairStatistics, MathError> {
    let mut left_scale = 0.0 as Scalar;
    let mut right_scale = 0.0 as Scalar;
    for row in 0..working_rows {
        left_scale = left_scale.max(working[row * singular_count + left].abs());
        right_scale = right_scale.max(working[row * singular_count + right].abs());
    }
    if !left_scale.is_finite() || !right_scale.is_finite() {
        return Err(MathError::NumericalFailure);
    }
    if left_scale == 0.0 || right_scale == 0.0 {
        return Ok(PairStatistics {
            left_scale,
            right_scale,
            left_energy: 0.0,
            right_energy: 0.0,
            cross_energy: 0.0,
        });
    }
    let mut left_energy = 0.0;
    let mut right_energy = 0.0;
    let mut cross_energy = 0.0;
    for row in 0..working_rows {
        let left_value = working[row * singular_count + left] / left_scale;
        let right_value = working[row * singular_count + right] / right_scale;
        left_energy = left_value.mul_add(left_value, left_energy);
        right_energy = right_value.mul_add(right_value, right_energy);
        cross_energy = left_value.mul_add(right_value, cross_energy);
    }
    if !left_energy.is_finite() || !right_energy.is_finite() || !cross_energy.is_finite() {
        return Err(MathError::NumericalFailure);
    }
    Ok(PairStatistics {
        left_scale,
        right_scale,
        left_energy,
        right_energy,
        cross_energy,
    })
}

/**
 * Return the stable Jacobi tangent for one column pair, or `None` when the pair
 * is already orthogonal or the rotation is below representable resolution.
 *
 * The angle is computed from the normalized statistics. `hypot` avoids
 * overflow in `1 + zeta * zeta`, and the normalized energies keep the scale
 * factors out of the comparison and the tangent.
 */
fn rotation_tangent(statistics: &PairStatistics) -> Option<Scalar> {
    if statistics.left_scale == 0.0 || statistics.right_scale == 0.0 {
        return None;
    }
    let left_energy = statistics.left_energy;
    let right_energy = statistics.right_energy;
    if statistics.cross_energy.abs()
        <= JACOBI_TOLERANCE * (left_energy.sqrt() * right_energy.sqrt())
    {
        return None;
    }
    let (ratio, numerator) = if statistics.left_scale >= statistics.right_scale {
        let ratio = statistics.right_scale / statistics.left_scale;
        (ratio, ratio * ratio * right_energy - left_energy)
    } else {
        let ratio = statistics.left_scale / statistics.right_scale;
        (ratio, right_energy - ratio * ratio * left_energy)
    };
    let denominator = 2.0 * ratio * statistics.cross_energy;
    if !numerator.is_finite() || !denominator.is_finite() {
        return None;
    }
    if denominator == 0.0 {
        // A subnormal column ratio can underflow the denominator. Its rotation
        // effect is smaller than one binary64 ulp, so leaving the pair
        // unrotated is the representable answer.
        return None;
    }
    let zeta = numerator / denominator;
    if zeta.is_nan() {
        return None;
    }
    let tangent = if zeta.is_infinite() {
        0.0
    } else {
        zeta.signum() / (zeta.abs() + zeta.hypot(1.0))
    };
    (tangent != 0.0 && tangent.is_finite()).then_some(tangent)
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
