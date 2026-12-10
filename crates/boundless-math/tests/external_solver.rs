use boundless_math::{
    DenseMatrix, LeastSquaresDiagnostics, LeastSquaresSolver, LeastSquaresWorkspace, MathError,
    Scalar, WorkspaceRequirements,
};

/// An external solver for diagonal square systems and single-column systems.
///
/// The implementation lives entirely outside `boundless-math`. It performs a
/// real numerical operation using the public checked mutable workspace and
/// reuses the same storage across calls.
struct ExternalDiagonalSolver;

impl ExternalDiagonalSolver {
    /**
     * Report the scalar and index capacity used by this implementation.
     */
    fn requirements(rows: usize, columns: usize) -> Result<WorkspaceRequirements, MathError> {
        if rows == 0 || columns == 0 {
            return Err(MathError::InvalidDimension);
        }
        if columns != 1 && rows != columns {
            return Err(MathError::UnsupportedSystemShape { rows, columns });
        }
        Ok(WorkspaceRequirements::new(
            columns.checked_mul(3).ok_or(MathError::DimensionOverflow)?,
            columns,
        ))
    }
}

impl LeastSquaresSolver for ExternalDiagonalSolver {
    /**
     * Report the implementation-specific workspace requirements.
     */
    fn workspace_requirements(
        &self,
        rows: usize,
        columns: usize,
    ) -> Result<WorkspaceRequirements, MathError> {
        Self::requirements(rows, columns)
    }

    /**
     * Solve a diagonal square system or one general single-column system.
     */
    fn solve(
        &self,
        matrix: &DenseMatrix,
        right_hand_side: &[Scalar],
        output: &mut [Scalar],
        workspace: &mut LeastSquaresWorkspace,
    ) -> Result<LeastSquaresDiagnostics, MathError> {
        let rows = matrix.rows();
        let columns = matrix.columns();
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
        let requirements = Self::requirements(rows, columns)?;
        let (scalars, indices) =
            workspace.split_mut(requirements.scalars(), requirements.indices())?;
        let (diagonal, rest) = scalars.split_at_mut(columns);
        let (coefficients, scratch) = rest.split_at_mut(columns);
        for (index, slot) in indices.iter_mut().enumerate() {
            *slot = index;
        }
        // Order columns by descending magnitude using the index workspace.
        for position in 1..indices.len() {
            let mut current = position;
            while current > 0 {
                let left = matrix.value(indices[current - 1], indices[current - 1]);
                let right = matrix.value(indices[current], indices[current]);
                let left = left.unwrap_or(0.0).abs();
                let right = right.unwrap_or(0.0).abs();
                if left >= right {
                    break;
                }
                indices.swap(current - 1, current);
                current -= 1;
            }
        }
        if columns == 1 {
            let mut maximum = 0.0 as Scalar;
            for row in 0..rows {
                maximum = maximum.max(
                    matrix
                        .value(row, 0)
                        .ok_or(MathError::InvalidMatrixShape)?
                        .abs(),
                );
            }
            if maximum == 0.0 {
                return Err(MathError::RankDeficientSystem { rank: 0, columns });
            }
            let mut normalized_sum = 0.0;
            let mut normalized_dot = 0.0;
            let rhs_scale = right_hand_side
                .iter()
                .fold(0.0 as Scalar, |maximum, value| maximum.max(value.abs()));
            for (row, rhs_value) in right_hand_side.iter().enumerate() {
                let value = matrix.value(row, 0).ok_or(MathError::InvalidMatrixShape)? / maximum;
                normalized_sum = value.mul_add(value, normalized_sum);
                if rhs_scale > 0.0 {
                    normalized_dot = value.mul_add(*rhs_value / rhs_scale, normalized_dot);
                }
            }
            if normalized_sum == 0.0 {
                return Err(MathError::RankDeficientSystem { rank: 0, columns });
            }
            let solution = (normalized_dot / normalized_sum) * (rhs_scale / maximum);
            if !solution.is_finite() {
                return Err(MathError::NonFiniteResult);
            }
            output[0] = solution;
            diagonal[0] = maximum;
            coefficients[0] = normalized_sum;
            scratch[0] = normalized_dot;
            let mut residual = 0.0 as Scalar;
            for (row, rhs_value) in right_hand_side.iter().enumerate() {
                let predicted =
                    matrix.value(row, 0).ok_or(MathError::InvalidMatrixShape)? * solution;
                residual = residual.max((predicted - rhs_value).abs());
            }
            return Ok(LeastSquaresDiagnostics::new(residual));
        }
        for index in 0..columns {
            let value = matrix
                .value(indices[index], indices[index])
                .ok_or(MathError::InvalidMatrixShape)?;
            if value == 0.0 || !value.is_finite() {
                return Err(MathError::SingularMatrix);
            }
            diagonal[index] = value;
            coefficients[index] = 1.0 / value;
            scratch[index] = right_hand_side[indices[index]] * coefficients[index];
        }
        for index in 0..columns {
            output[indices[index]] = scratch[index];
        }
        let mut residual = 0.0 as Scalar;
        for index in 0..columns {
            let predicted = diagonal[index] * scratch[index];
            residual = residual.max((predicted - right_hand_side[indices[index]]).abs());
        }
        Ok(LeastSquaresDiagnostics {
            estimated_rank: Some(columns),
            ..LeastSquaresDiagnostics::new(residual)
        })
    }
}

/** Build a workspace from one solver and shape. */
fn workspace(
    solver: &ExternalDiagonalSolver,
    rows: usize,
    columns: usize,
) -> LeastSquaresWorkspace {
    LeastSquaresWorkspace::new(
        solver
            .workspace_requirements(rows, columns)
            .expect("requirements"),
    )
    .expect("workspace")
}

/** Verify that external code can use checked mutable buffers repeatedly. */
#[test]
fn external_solver_reuses_public_workspace_buffers() {
    let solver = ExternalDiagonalSolver;
    let mut workspace = workspace(&solver, 2, 2);
    assert_eq!(workspace.requirements().scalars(), 6);
    assert_eq!(workspace.requirements().indices(), 2);
    let mut output = [0.0; 2];
    let first = DenseMatrix::new(2, 2, vec![2.0, 0.0, 0.0, 4.0]).expect("first");
    let diagnostics = solver
        .solve(&first, &[6.0, 8.0], &mut output, &mut workspace)
        .expect("first solve");
    assert_eq!(output, [3.0, 2.0]);
    assert_eq!(diagnostics.estimated_rank, Some(2));
    let second = DenseMatrix::new(2, 2, vec![-5.0, 0.0, 0.0, 2.0]).expect("second");
    let diagnostics = solver
        .solve(&second, &[10.0, 3.0], &mut output, &mut workspace)
        .expect("second solve");
    assert_eq!(output, [-2.0, 1.5]);
    assert!(diagnostics.converged);
    assert_eq!(workspace.requirements().scalars(), 6);
}

/** Verify the public split API validates capacity without resizing. */
#[test]
fn public_split_rejects_insufficient_capacity() {
    let mut workspace =
        LeastSquaresWorkspace::new(WorkspaceRequirements::new(4, 2)).expect("workspace");
    let (scalars, indices) = workspace.split_mut(3, 1).expect("prefixes");
    assert_eq!(scalars.len(), 3);
    assert_eq!(indices.len(), 1);
    assert!(matches!(
        workspace.split_mut(5, 0),
        Err(MathError::InsufficientWorkspace { .. })
    ));
    assert_eq!(workspace.requirements().scalars(), 4);
    assert_eq!(workspace.requirements().indices(), 2);
}

/** Verify insufficient workspace and singular systems preserve the output. */
#[test]
fn external_solver_reports_typed_failures_without_writing() {
    let solver = ExternalDiagonalSolver;
    let matrix = DenseMatrix::new(2, 2, vec![0.0, 0.0, 0.0, 1.0]).expect("matrix");
    let mut output = [9.0, 10.0];
    let mut empty = LeastSquaresWorkspace::default();
    assert!(matches!(
        solver.solve(&matrix, &[1.0, 2.0], &mut output, &mut empty),
        Err(MathError::InsufficientWorkspace { .. })
    ));
    assert_eq!(output, [9.0, 10.0]);
    let mut workspace = workspace(&solver, 2, 2);
    assert_eq!(
        solver.solve(&matrix, &[1.0, 2.0], &mut output, &mut workspace),
        Err(MathError::SingularMatrix)
    );
    assert_eq!(output, [9.0, 10.0]);
}
