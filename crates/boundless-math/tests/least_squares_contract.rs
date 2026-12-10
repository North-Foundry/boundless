use std::sync::atomic::{AtomicUsize, Ordering};

use boundless_math::{
    DenseMatrix, HouseholderQR, LeastSquaresDiagnostics, LeastSquaresSolver, LeastSquaresWorkspace,
    MathError, NormalEquationsCholesky, Scalar, SvdLeastSquares,
};

/** Solve into supplied storage without constructing a new workspace. */
fn solve_with(
    solver: &dyn LeastSquaresSolver,
    matrix: &DenseMatrix,
    rhs: &[Scalar],
    output: &mut [Scalar],
    workspace: &mut LeastSquaresWorkspace,
) -> Result<LeastSquaresDiagnostics, MathError> {
    solver.solve(matrix, rhs, output, workspace)
}

/** Build a workspace for one solver and shape. */
fn workspace_for(
    solver: &dyn LeastSquaresSolver,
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

/** Verify dimension validation and output preservation on failure. */
#[test]
fn rejects_invalid_dimensions_and_preserves_output() {
    let solver = NormalEquationsCholesky::new();
    let matrix = DenseMatrix::new(2, 2, vec![1.0, 0.0, 0.0, 1.0]).expect("matrix");
    let mut workspace = workspace_for(&solver, 2, 2);
    let mut output = [7.0, 8.0];
    assert_eq!(
        solve_with(&solver, &matrix, &[1.0], &mut output, &mut workspace),
        Err(MathError::DimensionMismatch {
            expected: 2,
            actual: 1
        })
    );
    assert_eq!(output, [7.0, 8.0]);
    assert_eq!(
        solve_with(&solver, &matrix, &[1.0, 2.0], &mut [0.0; 3], &mut workspace),
        Err(MathError::DimensionMismatch {
            expected: 2,
            actual: 3
        })
    );
    assert!(matches!(
        solver.workspace_requirements(0, 2),
        Err(MathError::InvalidDimension)
    ));
    assert!(matches!(
        solver.workspace_requirements(usize::MAX, 2),
        Err(MathError::DimensionOverflow)
    ));
}

/** Verify non-finite matrix and right-hand-side rejection. */
#[test]
fn rejects_non_finite_inputs() {
    let solver = HouseholderQR::new();
    let mut matrix = DenseMatrix::zeros(2, 2).expect("matrix");
    matrix.values_mut()[0] = Scalar::NAN;
    let mut workspace = workspace_for(&solver, 2, 2);
    let mut output = [4.0, 5.0];
    assert_eq!(
        solve_with(&solver, &matrix, &[1.0, 2.0], &mut output, &mut workspace),
        Err(MathError::NonFiniteInput)
    );
    assert_eq!(output, [4.0, 5.0]);
    let matrix = DenseMatrix::identity(2).expect("matrix");
    assert_eq!(
        solve_with(
            &solver,
            &matrix,
            &[1.0, Scalar::INFINITY],
            &mut output,
            &mut workspace
        ),
        Err(MathError::NonFiniteInput)
    );
}

/** Verify explicit insufficient-workspace errors without hidden resizing. */
#[test]
fn rejects_insufficient_workspace() {
    let solver = SvdLeastSquares::new();
    let matrix = DenseMatrix::new(2, 2, vec![1.0, 0.0, 0.0, 1.0]).expect("matrix");
    let mut workspace = LeastSquaresWorkspace::default();
    let mut output = [3.0, 4.0];
    assert!(matches!(
        solve_with(&solver, &matrix, &[1.0, 2.0], &mut output, &mut workspace),
        Err(MathError::InsufficientWorkspace { .. })
    ));
    assert_eq!(output, [3.0, 4.0]);
    assert_eq!(workspace.requirements().scalars(), 0);
}

/** Verify repeated solves with a reused workspace and independent solvers. */
#[test]
fn reuses_workspace_across_problems() {
    for (name, solver) in [
        (
            "cholesky",
            &NormalEquationsCholesky::new() as &dyn LeastSquaresSolver,
        ),
        ("qr", &HouseholderQR::new()),
        ("svd", &SvdLeastSquares::new()),
    ] {
        let mut workspace = workspace_for(solver, 2, 2);
        let first = DenseMatrix::new(2, 2, vec![3.0, 1.0, 1.0, 2.0]).expect("first");
        let second = DenseMatrix::new(2, 2, vec![2.0, 0.0, 0.0, 4.0]).expect("second");
        let mut output = [0.0; 2];
        solve_with(solver, &first, &[9.0, 8.0], &mut output, &mut workspace).expect(name);
        assert!(
            (output[0] - 2.0).abs() < 1e-12 && (output[1] - 3.0).abs() < 1e-12,
            "{name} first {output:?}"
        );
        solve_with(solver, &second, &[4.0, 8.0], &mut output, &mut workspace).expect(name);
        assert!(
            (output[0] - 2.0).abs() < 1e-12 && (output[1] - 2.0).abs() < 1e-12,
            "{name} second {output:?}"
        );
    }
}

/** Verify unsupported wide QR systems and rank-deficient errors. */
#[test]
fn reports_unsupported_and_rank_errors() {
    let qr = HouseholderQR::new();
    assert!(matches!(
        qr.workspace_requirements(1, 2),
        Err(MathError::UnsupportedSystemShape {
            rows: 1,
            columns: 2
        })
    ));
    let rank_deficient =
        DenseMatrix::new(3, 2, vec![1.0, 2.0, 2.0, 4.0, 3.0, 6.0]).expect("matrix");
    let mut workspace = workspace_for(&qr, 3, 2);
    let mut output = [9.0, 9.0];
    assert!(matches!(
        solve_with(
            &qr,
            &rank_deficient,
            &[3.0, 6.0, 9.0],
            &mut output,
            &mut workspace
        ),
        Err(MathError::RankDeficientSystem {
            rank: 1,
            columns: 2
        })
    ));
    assert_eq!(output, [9.0, 9.0]);
}

/** Verify tolerance configuration validation. */
#[test]
fn rejects_invalid_tolerance_configuration() {
    assert_eq!(
        HouseholderQR::new().with_rank_tolerance(-1.0),
        Err(MathError::InvalidTolerance)
    );
    assert_eq!(
        HouseholderQR::new().with_rank_tolerance(1.0),
        Err(MathError::InvalidTolerance)
    );
    assert_eq!(
        SvdLeastSquares::new().with_rank_tolerances(Scalar::NAN, 0.0),
        Err(MathError::InvalidTolerance)
    );
    assert!(SvdLeastSquares::new().with_max_sweeps(0).is_err());
}

/** Verify bounded SVD convergence and the reported sweep count. */
#[test]
fn svd_reports_bounded_non_convergence() {
    let solver = SvdLeastSquares::new().with_max_sweeps(1).expect("sweeps");
    let mut values = Vec::new();
    for row in 0..6 {
        for column in 0..6 {
            values.push(1.0 / (row + column + 1) as Scalar);
        }
    }
    let matrix = DenseMatrix::new(6, 6, values).expect("matrix");
    let mut workspace = workspace_for(&solver, 6, 6);
    let mut output = [5.0; 6];
    let error =
        solve_with(&solver, &matrix, &[1.0; 6], &mut output, &mut workspace).expect_err("bounded");
    assert_eq!(error, MathError::SolverDidNotConverge { iterations: 1 });
    assert_eq!(output, [5.0; 6]);
}

/** Verify that the configured SVD rank threshold truncates small values. */
#[test]
fn svd_rank_threshold_truncates_small_singular_values() {
    let solver = SvdLeastSquares::new()
        .with_rank_tolerances(0.0, 0.5)
        .expect("tolerance");
    let matrix = DenseMatrix::new(2, 2, vec![1.0, 0.0, 0.0, 0.2]).expect("matrix");
    let mut workspace = workspace_for(&solver, 2, 2);
    let mut output = [0.0; 2];
    let diagnostics =
        solve_with(&solver, &matrix, &[1.0, 1.0], &mut output, &mut workspace).expect("solve");
    assert_eq!(diagnostics.estimated_rank, Some(1));
    assert!((output[0] - 1.0).abs() < 1e-12);
    assert!(output[1].abs() < 1e-12);
    assert!((diagnostics.residual_norm - 1.0).abs() < 1e-12);
}

/** A custom solver implemented by an external integration test. */
struct RecordingSolver {
    calls: AtomicUsize,
    inner: NormalEquationsCholesky,
}

impl RecordingSolver {
    /**
     * Create a recording solver that delegates to the normal-equations
     * implementation.
     */
    fn new() -> Self {
        Self {
            calls: AtomicUsize::new(0),
            inner: NormalEquationsCholesky::new(),
        }
    }
}

impl LeastSquaresSolver for RecordingSolver {
    /**
     * Delegate workspace requirements.
     */
    fn workspace_requirements(
        &self,
        rows: usize,
        columns: usize,
    ) -> Result<boundless_math::WorkspaceRequirements, MathError> {
        self.inner.workspace_requirements(rows, columns)
    }

    /**
     * Count and delegate one solve.
     */
    fn solve(
        &self,
        matrix: &DenseMatrix,
        right_hand_side: &[Scalar],
        output: &mut [Scalar],
        workspace: &mut LeastSquaresWorkspace,
    ) -> Result<LeastSquaresDiagnostics, MathError> {
        self.calls.fetch_add(1, Ordering::SeqCst);
        self.inner.solve(matrix, right_hand_side, output, workspace)
    }
}

/** Verify that an external implementation participates through the trait. */
#[test]
fn external_solver_implements_the_contract() {
    let solver = RecordingSolver::new();
    let matrix = DenseMatrix::new(2, 2, vec![3.0, 1.0, 1.0, 2.0]).expect("matrix");
    let mut workspace = workspace_for(&solver, 2, 2);
    let mut output = [0.0; 2];
    let diagnostics =
        solve_with(&solver, &matrix, &[9.0, 8.0], &mut output, &mut workspace).expect("solve");
    assert_eq!(solver.calls.load(Ordering::SeqCst), 1);
    assert!((output[0] - 2.0).abs() < 1e-12 && (output[1] - 3.0).abs() < 1e-12);
    assert!(diagnostics.converged);
    let boxed: Box<dyn LeastSquaresSolver> = Box::new(RecordingSolver::new());
    let mut workspace = workspace_for(boxed.as_ref(), 2, 2);
    solve_with(
        boxed.as_ref(),
        &matrix,
        &[9.0, 8.0],
        &mut output,
        &mut workspace,
    )
    .expect("boxed solve");
}

/** Verify independent workspaces can share one immutable solver instance. */
#[test]
fn independent_workspaces_share_one_solver() {
    let solver = SvdLeastSquares::new();
    let first = DenseMatrix::new(2, 2, vec![3.0, 1.0, 1.0, 2.0]).expect("first");
    let second = DenseMatrix::new(2, 2, vec![2.0, 0.0, 0.0, 4.0]).expect("second");
    let requirements = solver.workspace_requirements(2, 2).expect("requirements");
    let mut left = LeastSquaresWorkspace::new(requirements).expect("left");
    let mut right = LeastSquaresWorkspace::new(requirements).expect("right");
    let mut left_output = [0.0; 2];
    let mut right_output = [0.0; 2];
    solve_with(&solver, &first, &[9.0, 8.0], &mut left_output, &mut left).expect("left");
    solve_with(&solver, &second, &[4.0, 8.0], &mut right_output, &mut right).expect("right");
    assert!((left_output[0] - 2.0).abs() < 1e-12 && (left_output[1] - 3.0).abs() < 1e-12);
    assert!((right_output[0] - 2.0).abs() < 1e-12 && (right_output[1] - 2.0).abs() < 1e-12);
}
