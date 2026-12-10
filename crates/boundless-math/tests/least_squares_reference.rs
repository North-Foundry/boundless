use boundless_math::{
    DenseMatrix, HouseholderQR, LeastSquaresDiagnostics, LeastSquaresSolver, LeastSquaresWorkspace,
    NormalEquationsCholesky, Scalar, SvdLeastSquares,
};

/** Solve one problem with fresh output and workspace storage. */
fn solve(
    solver: &dyn LeastSquaresSolver,
    rows: usize,
    columns: usize,
    values: &[Scalar],
    rhs: &[Scalar],
) -> Result<(Vec<Scalar>, LeastSquaresDiagnostics), boundless_math::MathError> {
    let matrix = DenseMatrix::new(rows, columns, values.to_vec())?;
    let requirements = solver.workspace_requirements(rows, columns)?;
    let mut workspace = LeastSquaresWorkspace::new(requirements)?;
    let mut output = vec![0.0; columns];
    let diagnostics = solver.solve(&matrix, rhs, &mut output, &mut workspace)?;
    Ok((output, diagnostics))
}

/** Assert every component against an expected value. */
fn assert_solution(actual: &[Scalar], expected: &[Scalar], tolerance: Scalar) {
    assert_eq!(actual.len(), expected.len());
    for (actual, expected) in actual.iter().zip(expected) {
        assert!(
            (actual - expected).abs() <= tolerance,
            "actual {actual:?} expected {expected:?}"
        );
    }
}

/** Assert the least-squares normal-equation optimality condition. */
fn assert_optimal(
    rows: usize,
    columns: usize,
    values: &[Scalar],
    rhs: &[Scalar],
    output: &[Scalar],
) {
    let matrix = DenseMatrix::new(rows, columns, values.to_vec()).expect("matrix");
    for column in 0..columns {
        let mut gradient = 0.0;
        for (row, &rhs_value) in rhs.iter().enumerate().take(rows) {
            let mut residual = -rhs_value;
            for (inner, &output_value) in output.iter().enumerate().take(columns) {
                residual = matrix
                    .value(row, inner)
                    .expect("entry")
                    .mul_add(output_value, residual);
            }
            gradient = matrix
                .value(row, column)
                .expect("entry")
                .mul_add(residual, gradient);
        }
        assert!(gradient.abs() < 1e-8, "gradient {gradient}");
    }
}

/** Return every solver under test with a stable label. */
fn solvers() -> Vec<(&'static str, Box<dyn LeastSquaresSolver>)> {
    vec![
        ("cholesky", Box::new(NormalEquationsCholesky::new())),
        ("qr", Box::new(HouseholderQR::new())),
        ("svd", Box::new(SvdLeastSquares::new())),
    ]
}

/** Verify the identity system for every solver. */
#[test]
fn identity_system() {
    let values = [1.0, 0.0, 0.0, 1.0];
    let rhs = [3.0, -2.0];
    for (name, solver) in solvers() {
        let (output, diagnostics) = solve(solver.as_ref(), 2, 2, &values, &rhs).expect(name);
        assert_solution(&output, &[3.0, -2.0], 1e-12);
        assert!(diagnostics.residual_norm < 1e-12);
    }
}

/** Verify a square 2x2 system for every solver. */
#[test]
fn square_system() {
    let values = [3.0, 1.0, 1.0, 2.0];
    let rhs = [9.0, 8.0];
    for (name, solver) in solvers() {
        let (output, diagnostics) = solve(solver.as_ref(), 2, 2, &values, &rhs).expect(name);
        assert_solution(&output, &[2.0, 3.0], 1e-12);
        assert!(diagnostics.residual_norm < 1e-12);
    }
}

/** Verify a consistent overdetermined system for every solver. */
#[test]
fn overdetermined_consistent_system() {
    let values = [1.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    let rhs = [2.0, 3.0, 5.0];
    for (name, solver) in solvers() {
        let (output, diagnostics) = solve(solver.as_ref(), 3, 2, &values, &rhs).expect(name);
        assert_solution(&output, &[2.0, 3.0], 1e-10);
        assert!(diagnostics.residual_norm < 1e-10);
    }
}

/** Verify the least-squares optimum of an inconsistent system. */
#[test]
fn overdetermined_inconsistent_system() {
    let values = [1.0, 0.0, 0.0, 1.0, 1.0, 1.0];
    let rhs = [1.0, 2.0, 4.0];
    for (name, solver) in solvers() {
        let (output, diagnostics) = solve(solver.as_ref(), 3, 2, &values, &rhs).expect(name);
        assert_solution(&output, &[4.0 / 3.0, 7.0 / 3.0], 1e-10);
        assert!(diagnostics.residual_norm > 0.0);
        assert_optimal(3, 2, &values, &rhs, &output);
    }
}

/** Verify the underdetermined minimum-norm solution with SVD. */
#[test]
fn underdetermined_minimum_norm_system() {
    let values = [1.0, 1.0];
    let rhs = [2.0];
    let (output, diagnostics) = solve(&SvdLeastSquares::new(), 1, 2, &values, &rhs).expect("svd");
    assert_solution(&output, &[1.0, 1.0], 1e-12);
    assert_eq!(diagnostics.estimated_rank, Some(1));
    assert!((output[0] - 1.0).abs() < 1e-12 && (output[1] - 1.0).abs() < 1e-12);
    for (name, solver) in solvers() {
        if name == "svd" {
            continue;
        }
        assert!(solve(solver.as_ref(), 1, 2, &values, &rhs).is_err());
    }
}

/** Verify numerical rank detection and the minimum-norm solution with SVD. */
#[test]
fn rank_deficient_minimum_norm_system() {
    let values = [1.0, 2.0, 2.0, 4.0, 3.0, 6.0];
    let rhs = [3.0, 6.0, 9.0];
    let (output, diagnostics) = solve(&SvdLeastSquares::new(), 3, 2, &values, &rhs).expect("svd");
    assert_solution(&output, &[0.6, 1.2], 1e-10);
    assert_eq!(diagnostics.estimated_rank, Some(1));
    assert!(diagnostics.residual_norm < 1e-10);
    assert!(diagnostics.condition_number.is_some());
    assert!(solve(&NormalEquationsCholesky::new(), 3, 2, &values, &rhs).is_err());
    assert!(solve(&HouseholderQR::new(), 3, 2, &values, &rhs).is_err());
}

/** Verify the documented damped augmented system. */
#[test]
fn damped_identity_system() {
    let jacobian = [1.0, 0.0, 0.0, 1.0];
    let residual = [-2.0, 4.0];
    let damping = 1.0;
    let mut values = Vec::new();
    values.extend_from_slice(&jacobian);
    values.extend_from_slice(&[damping, 0.0, 0.0, damping]);
    let rhs = [-residual[0], -residual[1], 0.0, 0.0];
    for (name, solver) in solvers() {
        let (output, _) = solve(solver.as_ref(), 4, 2, &values, &rhs).expect(name);
        assert_solution(&output, &[1.0, -2.0], 1e-12);
    }
}

/** Verify zero right-hand sides and zero matrices. */
#[test]
fn zero_inputs() {
    let values = [1.0, 2.0, 3.0, 4.0];
    for (name, solver) in solvers() {
        let (output, diagnostics) = solve(solver.as_ref(), 2, 2, &values, &[0.0, 0.0]).expect(name);
        assert_solution(&output, &[0.0, 0.0], 1e-15);
        assert_eq!(diagnostics.residual_norm, 0.0);
    }
    let zero = [0.0, 0.0, 0.0, 0.0];
    let (output, diagnostics) =
        solve(&SvdLeastSquares::new(), 2, 2, &zero, &[1.0, 2.0]).expect("zero matrix");
    assert_eq!(output, [0.0, 0.0]);
    assert_eq!(diagnostics.estimated_rank, Some(0));
    assert!((diagnostics.residual_norm - 5.0_f64.sqrt()).abs() < 1e-12);
    assert!(solve(&NormalEquationsCholesky::new(), 2, 2, &zero, &[1.0, 2.0]).is_err());
    assert!(solve(&HouseholderQR::new(), 2, 2, &zero, &[1.0, 2.0]).is_err());
}

/** Verify single-row and single-column systems. */
#[test]
fn single_row_and_column_systems() {
    let row_values = [1.0, 2.0, 3.0];
    let row_rhs = [6.0];
    let (output, _) = solve(&SvdLeastSquares::new(), 1, 3, &row_values, &row_rhs).expect("row");
    assert_solution(&output, &[3.0 / 7.0, 6.0 / 7.0, 9.0 / 7.0], 1e-12);

    let column_values = [1.0, 2.0, 3.0];
    let column_rhs = [1.0, 1.0, 1.0];
    for (name, solver) in solvers() {
        let (output, _) = solve(solver.as_ref(), 3, 1, &column_values, &column_rhs).expect(name);
        assert_solution(&output, &[3.0 / 7.0], 1e-12);
    }
}

/** Verify a wider deterministic rectangular system with SVD. */
#[test]
fn rectangular_minimum_norm_system() {
    let rows = 3;
    let columns = 5;
    let mut values = Vec::with_capacity(rows * columns);
    for row in 0..rows {
        for column in 0..columns {
            values.push(((row + 1) * (column + 2)) as Scalar);
        }
    }
    let rhs = [1.0, -2.0, 3.0];
    let (output, diagnostics) =
        solve(&SvdLeastSquares::new(), rows, columns, &values, &rhs).expect("svd");
    assert!(output.iter().all(|value| value.is_finite()));
    assert_optimal(rows, columns, &values, &rhs, &output);
    assert_eq!(diagnostics.estimated_rank, Some(1));
}

/** Verify negative and fractional inputs. */
#[test]
fn negative_and_fractional_inputs() {
    let values = [-2.5, 0.5, 0.5, 1.25];
    let rhs = [1.5, -0.25];
    for (name, solver) in solvers() {
        let (output, _) = solve(solver.as_ref(), 2, 2, &values, &rhs).expect(name);
        let matrix = DenseMatrix::new(2, 2, values.to_vec()).expect("matrix");
        for (row, &rhs_value) in rhs.iter().enumerate() {
            let mut predicted = 0.0;
            for (column, &output_value) in output.iter().enumerate() {
                predicted = matrix
                    .value(row, column)
                    .expect("entry")
                    .mul_add(output_value, predicted);
            }
            assert!((predicted - rhs_value).abs() < 1e-12);
        }
    }
}

/** Verify QR column pivoting with a badly ordered full-rank matrix. */
#[test]
fn qr_column_pivoting_system() {
    let values = [0.0, 1.0, 1.0, 0.0, 0.0, 1.0];
    let rhs = [3.0, 2.0, 3.0];
    let (output, diagnostics) = solve(&HouseholderQR::new(), 3, 2, &values, &rhs).expect("qr");
    assert_solution(&output, &[2.0, 3.0], 1e-12);
    assert!(diagnostics.residual_norm < 1e-12);
}

/** Verify a deterministic full-rank rectangular system with a known solution. */
#[test]
fn full_rank_rectangular_known_solution() {
    let rows = 12;
    let columns = 6;
    let reference = [1.0, -2.0, 0.5, 3.0, -0.25, 2.0];
    let mut values = Vec::with_capacity(rows * columns);
    for row in 0..rows {
        for column in 0..columns {
            let diagonal = if row == column { 2.0 } else { 0.0 };
            values.push(((row + 1) * (column + 2)) as Scalar / 10.0 + diagonal);
        }
    }
    let matrix = DenseMatrix::new(rows, columns, values.clone()).expect("matrix");
    let mut rhs = vec![0.0; rows];
    for (row, rhs_value) in rhs.iter_mut().enumerate() {
        for (column, &reference_value) in reference.iter().enumerate().take(columns) {
            *rhs_value = matrix
                .value(row, column)
                .expect("entry")
                .mul_add(reference_value, *rhs_value);
        }
    }
    for (name, solver) in solvers() {
        let (output, diagnostics) =
            solve(solver.as_ref(), rows, columns, &values, &rhs).expect(name);
        assert_solution(&output, &reference, 1e-8);
        assert!(diagnostics.residual_norm < 1e-8, "{name} residual");
    }
}

/** Verify a larger full-rank rectangular system with every solver. */
#[test]
fn large_rectangular_known_solution() {
    let rows = 64;
    let columns = 32;
    let mut reference = vec![0.0; columns];
    for (index, value) in reference.iter_mut().enumerate() {
        *value = ((index % 5) as Scalar - 2.0) * 0.75;
    }
    let mut values = Vec::with_capacity(rows * columns);
    let mut state = 98_765_u64;
    for _ in 0..(rows * columns) {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        values.push(((state >> 11) as Scalar / (1u64 << 53) as Scalar) - 0.5);
    }
    for row in 0..columns {
        values[row * columns + row] += 2.0;
    }
    let matrix = DenseMatrix::new(rows, columns, values.clone()).expect("matrix");
    let mut rhs = vec![0.0; rows];
    for (row, rhs_value) in rhs.iter_mut().enumerate() {
        for (column, &reference_value) in reference.iter().enumerate() {
            *rhs_value = matrix
                .value(row, column)
                .expect("entry")
                .mul_add(reference_value, *rhs_value);
        }
    }
    for (name, solver) in solvers() {
        let (output, diagnostics) =
            solve(solver.as_ref(), rows, columns, &values, &rhs).expect(name);
        assert_solution(&output, &reference, 1e-7);
        assert!(diagnostics.residual_norm < 1e-7, "{name} residual");
    }
}

/** Verify a wide full-rank system with the minimum-norm SVD solution. */
#[test]
fn svd_wide_full_rank_system() {
    let rows = 4;
    let columns = 7;
    let reference = [1.0, -2.0, 0.5, 3.0, -0.25, 2.0, -1.5];
    let mut values = Vec::with_capacity(rows * columns);
    let mut state = 12_345_u64;
    for _ in 0..(rows * columns) {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1_442_695_040_888_963_407);
        values.push(((state >> 11) as Scalar / (1u64 << 53) as Scalar) - 0.5);
    }
    for row in 0..rows {
        values[row * columns + row] += 2.0;
    }
    let matrix = DenseMatrix::new(rows, columns, values.clone()).expect("matrix");
    let mut rhs = vec![0.0; rows];
    for (row, rhs_value) in rhs.iter_mut().enumerate() {
        for (column, &reference_value) in reference.iter().enumerate().take(columns) {
            *rhs_value = matrix
                .value(row, column)
                .expect("entry")
                .mul_add(reference_value, *rhs_value);
        }
    }
    let (output, diagnostics) =
        solve(&SvdLeastSquares::new(), rows, columns, &values, &rhs).expect("svd");
    assert!(diagnostics.residual_norm < 1e-10);
    assert_eq!(diagnostics.estimated_rank, Some(4));
    assert_optimal(rows, columns, &values, &rhs, &output);
}

/** Characterize the ill-conditioned family from the numerical contract. */
#[test]
fn ill_conditioned_family() {
    let reference = [2.0, -1.0];
    let solver = SvdLeastSquares::new()
        .with_rank_tolerances(0.0, 1e-15)
        .expect("tolerance");
    for exponent in 2..=12 {
        let epsilon = 10.0_f64.powi(-exponent);
        let values = [1.0, 1.0, 1.0, 1.0 + epsilon, 1.0, 1.0 - epsilon];
        let rhs = [
            reference[0] + reference[1],
            reference[0] + (1.0 + epsilon) * reference[1],
            reference[0] + (1.0 - epsilon) * reference[1],
        ];
        let (output, _) = solve(&solver, 3, 2, &values, &rhs).expect("svd");
        assert_solution(&output, &reference, 1e-4);
        let _ = solve(&HouseholderQR::new(), 3, 2, &values, &rhs);
        let _ = solve(&NormalEquationsCholesky::new(), 3, 2, &values, &rhs);
    }
}

/** Verify very small and very large finite scales for stable solvers. */
#[test]
fn extreme_finite_scales() {
    for scale in [1e-200, 1e200] {
        let values = [scale, 0.0, 0.0, 2.0 * scale];
        let rhs = [scale, 4.0 * scale];
        for solver in [
            &HouseholderQR::new() as &dyn LeastSquaresSolver,
            &SvdLeastSquares::new(),
        ] {
            let (output, diagnostics) = solve(solver, 2, 2, &values, &rhs).expect("scaled");
            assert_solution(&output, &[1.0, 2.0], 1e-12);
            assert!(diagnostics.residual_norm.is_finite());
        }
        assert!(solve(&NormalEquationsCholesky::new(), 2, 2, &values, &rhs).is_err());
    }
}
