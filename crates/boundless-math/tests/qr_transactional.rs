use boundless_math::{
    DenseMatrix, HouseholderQR, LeastSquaresDiagnostics, LeastSquaresSolver, LeastSquaresWorkspace,
    MathError, NormalEquationsCholesky, Scalar,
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

/** Verify that a late QR residual failure preserves the previous output. */
#[test]
fn qr_preserves_output_when_residual_norm_overflows() {
    let solver = HouseholderQR::new();
    let matrix = DenseMatrix::new(3, 1, vec![1.0, 0.0, 0.0]).expect("matrix");
    let rhs = [1.0, 1.4e308, 1.4e308];
    let mut output = [123.0];
    assert_eq!(
        solve(&solver, &matrix, &rhs, &mut output),
        Err(MathError::NonFiniteResult)
    );
    assert_eq!(output, [123.0]);
}

/** Verify that a late Cholesky residual failure preserves the output too. */
#[test]
fn cholesky_preserves_output_when_residual_norm_overflows() {
    let solver = NormalEquationsCholesky::new();
    let matrix = DenseMatrix::new(3, 1, vec![1.0, 0.0, 0.0]).expect("matrix");
    let rhs = [1.0, 1.4e308, 1.4e308];
    let mut output = [77.0];
    assert_eq!(
        solve(&solver, &matrix, &rhs, &mut output),
        Err(MathError::NonFiniteResult)
    );
    assert_eq!(output, [77.0]);
}
