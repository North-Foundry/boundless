use boundless_math::{
    DenseMatrix, HouseholderQR, LeastSquaresDiagnostics, LeastSquaresSolver, LeastSquaresWorkspace,
    MathError, NormalEquationsCholesky, Scalar, SvdLeastSquares,
};

/** Solve one problem with a fresh workspace and caller-provided output. */
fn solve(
    solver: &dyn LeastSquaresSolver,
    matrix: &DenseMatrix,
    rhs: &[Scalar],
    output: &mut [Scalar],
) -> Result<LeastSquaresDiagnostics, MathError> {
    let requirements = solver.workspace_requirements(matrix.rows(), matrix.columns())?;
    let mut workspace = LeastSquaresWorkspace::new(requirements)?;
    solver.solve(matrix, rhs, output, &mut workspace)
}

/** Assert one relative comparison without accepting an incorrect zero. */
fn assert_relative(actual: Scalar, expected: Scalar, tolerance: Scalar) {
    assert!(
        (actual / expected - 1.0).abs() <= tolerance,
        "actual {actual:e} expected {expected:e}"
    );
}

/** Verify the extreme-scale single-column regression from the milestone. */
#[test]
fn svd_preserves_representable_extreme_scale_solution() {
    let solver = SvdLeastSquares::new();
    let matrix = DenseMatrix::new(2, 1, vec![1e308, 1e308]).expect("matrix");
    let mut output = [0.0];
    let diagnostics = solve(&solver, &matrix, &[1.0, 1.0], &mut output).expect("solve");
    assert_relative(output[0], 1e-308, 1e-6);
    assert!(diagnostics.residual_norm < 1e-12);
    assert_eq!(diagnostics.estimated_rank, Some(1));
    assert_relative(
        diagnostics
            .largest_singular_value
            .expect("representable singular value"),
        2.0_f64.sqrt() * 1e308,
        1e-12,
    );
}

/** Verify the wide reconstruction path at the same extreme scale. */
#[test]
fn svd_wide_preserves_representable_extreme_scale_solution() {
    let solver = SvdLeastSquares::new();
    let matrix = DenseMatrix::new(1, 2, vec![1e308, 1e308]).expect("matrix");
    let mut output = [0.0; 2];
    let diagnostics = solve(&solver, &matrix, &[1.0], &mut output).expect("solve");
    assert_relative(output[0], 5e-309, 1e-6);
    assert_relative(output[1], 5e-309, 1e-6);
    assert!(diagnostics.residual_norm < 1e-12);
}

/** Verify the zero matrix rejects an unrepresentable residual before writing. */
#[test]
fn svd_zero_matrix_preserves_output_when_residual_overflows() {
    let solver = SvdLeastSquares::new();
    let matrix = DenseMatrix::zeros(2, 2).expect("matrix");
    let mut output = [7.0, 8.0];
    assert_eq!(
        solve(&solver, &matrix, &[1.4e308, 1.4e308], &mut output),
        Err(MathError::NonFiniteResult)
    );
    assert_eq!(output, [7.0, 8.0]);
    let diagnostics = solve(&solver, &matrix, &[3.0, 4.0], &mut output).expect("zero solve");
    assert_eq!(output, [0.0, 0.0]);
    assert!((diagnostics.residual_norm - 5.0).abs() < 1e-12);
}

/** Verify rank decisions do not depend on a uniform matrix scale. */
#[test]
fn svd_rank_decisions_are_scale_invariant() {
    let solver = SvdLeastSquares::new()
        .with_rank_tolerances(0.0, 1e-9)
        .expect("tolerance");
    for scale in [1e-200, 1.0, 1e200] {
        let matrix = DenseMatrix::new(2, 2, vec![scale, 0.0, 0.0, scale * 1e-12]).expect("matrix");
        let mut output = [0.0; 2];
        let diagnostics =
            solve(&solver, &matrix, &[scale, scale * 1e-12], &mut output).expect("scaled solve");
        assert_eq!(diagnostics.estimated_rank, Some(1), "scale {scale:e}");
        assert_relative(output[0], 1.0, 1e-10);
        assert_eq!(output[1], 0.0);
    }
}

/** Verify a mixed-magnitude diagonal system with an exact rank policy. */
#[test]
fn svd_handles_mixed_column_magnitudes() {
    let solver = SvdLeastSquares::new()
        .with_rank_tolerances(0.0, 0.0)
        .expect("tolerance");
    let matrix = DenseMatrix::new(2, 2, vec![1e100, 0.0, 0.0, 1e-100]).expect("matrix");
    let mut output = [0.0; 2];
    let diagnostics = solve(&solver, &matrix, &[1e100, 1e-100], &mut output).expect("solve");
    assert_relative(output[0], 1.0, 1e-12);
    assert_relative(output[1], 1.0, 1e-12);
    assert_eq!(diagnostics.estimated_rank, Some(2));
}

/** Verify extremely small and large uniform matrices. */
#[test]
fn svd_handles_extreme_uniform_scales() {
    for scale in [1e-300, 1e300] {
        let solver = SvdLeastSquares::new();
        let matrix = DenseMatrix::new(2, 2, vec![scale, 0.0, 0.0, 2.0 * scale]).expect("matrix");
        let mut output = [0.0; 2];
        let diagnostics =
            solve(&solver, &matrix, &[scale, 4.0 * scale], &mut output).expect("scaled solve");
        assert_relative(output[0], 1.0, 1e-12);
        assert_relative(output[1], 2.0, 1e-12);
        assert!(diagnostics.residual_norm.is_finite());
    }
}

/** Verify repeated and nearly dependent singular values remain bounded. */
#[test]
fn svd_repeated_and_nearly_dependent_directions() {
    let solver = SvdLeastSquares::new();
    let matrix = DenseMatrix::new(3, 2, vec![1.0, 0.0, 0.0, 1.0, 0.0, 0.0]).expect("matrix");
    let mut output = [0.0; 2];
    let diagnostics = solve(&solver, &matrix, &[2.0, -3.0, 0.0], &mut output).expect("solve");
    assert_relative(output[0], 2.0, 1e-12);
    assert_relative(output[1], -3.0, 1e-12);
    assert_eq!(diagnostics.estimated_rank, Some(2));

    let nearly =
        DenseMatrix::new(3, 2, vec![1.0, 1.0, 1.0, 1.0 + 1e-13, 1.0, 1.0 - 1e-13]).expect("matrix");
    let diagnostics = solve(&solver, &nearly, &[2.0, 2.0, 2.0], &mut output).expect("solve");
    assert_eq!(diagnostics.estimated_rank, Some(1));
    assert!(output.iter().all(|value| value.is_finite()));
}

/** Verify an unsupportable dynamic range fails instead of truncating silently. */
#[test]
fn svd_reports_explicit_failure_when_normalization_loses_a_required_column() {
    let solver = SvdLeastSquares::new()
        .with_rank_tolerances(0.0, 0.0)
        .expect("tolerance");
    let matrix = DenseMatrix::new(2, 2, vec![1e308, 0.0, 0.0, 1e-308]).expect("matrix");
    let mut output = [11.0, 12.0];
    assert_eq!(
        solve(&solver, &matrix, &[1e308, 1e-308], &mut output),
        Err(MathError::NumericalFailure)
    );
    assert_eq!(output, [11.0, 12.0]);
}

/** Verify zero right-hand sides produce a zero solution with zero residual. */
#[test]
fn svd_zero_rhs_with_scaled_matrix() {
    for scale in [1e-300, 1.0, 1e300] {
        let solver = SvdLeastSquares::new();
        let matrix = DenseMatrix::new(2, 2, vec![scale, 0.0, 0.0, scale]).expect("matrix");
        let mut output = [5.0; 2];
        let diagnostics = solve(&solver, &matrix, &[0.0, 0.0], &mut output).expect("solve");
        assert_eq!(output, [0.0, 0.0]);
        assert_eq!(diagnostics.residual_norm, 0.0);
    }
}

/** Verify large finite right-hand sides remain solvable with zero residual. */
#[test]
fn large_right_hand_sides_are_solved_without_overflow() {
    let matrix = DenseMatrix::new(2, 2, vec![1.0, 0.0, 0.0, 1.0]).expect("matrix");
    let rhs = [1e308, -1e308];
    for solver in [
        &NormalEquationsCholesky::new() as &dyn LeastSquaresSolver,
        &SvdLeastSquares::new(),
    ] {
        let mut output = [0.0; 2];
        let diagnostics = solve(solver, &matrix, &rhs, &mut output).expect("large rhs");
        assert_eq!(output, rhs);
        assert_eq!(diagnostics.residual_norm, 0.0);
    }
    // The compact Householder transformation can overflow while eliminating
    // an already representable extreme right-hand side. It must fail explicitly
    // and preserve the caller's output instead of publishing a wrong solution.
    let mut output = [7.0, 8.0];
    let result = solve(&HouseholderQR::new(), &matrix, &rhs, &mut output);
    match result {
        Ok(diagnostics) => {
            assert_eq!(output, rhs);
            assert_eq!(diagnostics.residual_norm, 0.0);
        }
        Err(error) => {
            assert_eq!(error, MathError::NonFiniteResult);
            assert_eq!(output, [7.0, 8.0]);
        }
    }
}
