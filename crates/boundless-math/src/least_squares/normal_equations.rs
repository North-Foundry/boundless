use crate::dense::cholesky_solve_slices;
use crate::{DenseMatrix, MathError, Scalar};

use super::contract::{
    LeastSquaresDiagnostics, LeastSquaresSolver, LeastSquaresWorkspace, WorkspaceRequirements,
};
use super::validation::{residual_norm, validate_problem, validate_shape, workspace_scalars};

/// Least squares through normal equations and a Cholesky factorization.
///
/// The implementation forms `H = Aᵀ A` and `g = Aᵀ b`, factors `H = L Lᵀ`,
/// and solves the two triangular systems. It never forms the explicit inverse.
/// This is the algorithm historically used by the bounded damped
/// least-squares inverse solver.
///
/// Numerical limitation: `condition(Aᵀ A) ≈ condition(A)²`. The squaring of
/// the condition number makes this implementation unsuitable for severely
/// ill-conditioned systems. It also cannot solve underdetermined or
/// rank-deficient minimum-norm problems because `H` is then singular or
/// indefinite; those cases report [`MathError::NotPositiveDefinite`].
///
/// Supported shapes: square, overdetermined and underdetermined systems whose
/// normal matrix is numerically positive definite.
///
/// Allocation: [`LeastSquaresSolver::solve`] performs no allocation. Workspace
/// construction and explicit growth allocate.
#[derive(Clone, Copy, Debug, Default)]
pub struct NormalEquationsCholesky;

impl NormalEquationsCholesky {
    /**
     * Create a stateless normal-equations Cholesky solver.
     */
    pub const fn new() -> Self {
        Self
    }
}

impl LeastSquaresSolver for NormalEquationsCholesky {
    /**
     * Report storage for the normal matrix, gradient, factor, solution and
     * residual scratch buffer.
     */
    fn workspace_requirements(
        &self,
        rows: usize,
        columns: usize,
    ) -> Result<WorkspaceRequirements, MathError> {
        validate_shape(rows, columns)?;
        let square = columns
            .checked_mul(columns)
            .ok_or(MathError::DimensionOverflow)?;
        let scalars = workspace_scalars(&[square, columns, square, columns, columns, rows])?;
        Ok(WorkspaceRequirements::new(scalars, 0))
    }

    /**
     * Form and solve the normal equations without allocating.
     *
     * The output is written only after a successful finite triangular solve.
     * A non-positive pivot leaves the output untouched.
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
        let (scalars, _) = workspace.split_mut(requirements.scalars(), 0)?;
        let square = columns
            .checked_mul(columns)
            .ok_or(MathError::DimensionOverflow)?;
        let (normal, rest) = scalars.split_at_mut(square);
        let (gradient, rest) = rest.split_at_mut(columns);
        let (factor, rest) = rest.split_at_mut(square);
        let (cholesky_rhs, rest) = rest.split_at_mut(columns);
        let (solution, residual) = rest.split_at_mut(columns);

        normal.fill(0.0);
        gradient.fill(0.0);
        for (row, &rhs_value) in right_hand_side.iter().enumerate() {
            for left in 0..columns {
                let left_value = matrix
                    .value(row, left)
                    .ok_or(MathError::InvalidMatrixShape)?;
                gradient[left] = left_value.mul_add(rhs_value, gradient[left]);
                for right in 0..=left {
                    let right_value = matrix
                        .value(row, right)
                        .ok_or(MathError::InvalidMatrixShape)?;
                    normal[left * columns + right] =
                        left_value.mul_add(right_value, normal[left * columns + right]);
                }
            }
        }
        cholesky_rhs.copy_from_slice(gradient);
        cholesky_solve_slices(columns, normal, cholesky_rhs, factor, solution)?;
        if solution.iter().any(|value| !value.is_finite()) {
            return Err(MathError::NonFiniteResult);
        }
        let residual_norm = residual_norm(matrix, solution, right_hand_side, residual)?;
        output.copy_from_slice(solution);
        Ok(LeastSquaresDiagnostics::new(residual_norm))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /**
     * Verify the documented workspace capacity and dimension rejection.
     */
    #[test]
    fn reports_workspace_and_rejects_zero_dimensions() {
        let solver = NormalEquationsCholesky::new();
        let requirements = solver.workspace_requirements(3, 2).expect("requirements");
        assert_eq!(requirements.scalars(), 2 * 4 + 3 * 2 + 3);
        assert_eq!(requirements.indices(), 0);
        assert_eq!(
            solver.workspace_requirements(0, 2),
            Err(MathError::InvalidDimension)
        );
    }

    /**
     * Verify that a rank-deficient normal matrix is rejected explicitly.
     */
    #[test]
    fn rejects_rank_deficient_system() {
        let solver = NormalEquationsCholesky::new();
        let matrix = DenseMatrix::new(2, 2, vec![1.0, 2.0, 2.0, 4.0]).expect("matrix");
        let rhs = [1.0, 2.0];
        let mut output = [9.0, 9.0];
        let mut workspace =
            LeastSquaresWorkspace::new(solver.workspace_requirements(2, 2).expect("requirements"))
                .expect("workspace");
        assert_eq!(
            solver.solve(&matrix, &rhs, &mut output, &mut workspace),
            Err(MathError::NotPositiveDefinite)
        );
        assert_eq!(output, [9.0, 9.0]);
    }
}
