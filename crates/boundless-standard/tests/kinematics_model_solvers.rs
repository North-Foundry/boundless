use boundless_kinematics::solvers::{
    DampedLeastSquares, HouseholderQR, KinematicProblem, KinematicSolution, KinematicSolver,
    LeastSquaresSolver, NormalEquationsCholesky, SolutionStatus, SolverWorkspace, SvdLeastSquares,
};
use boundless_kinematics::{KinematicsError, Transform3, Vector3};
use boundless_standard::kinematics::{BedSlinger, CartesianXYZCHead, CartesianXYZCTable};

/** Solve a model problem with the selected mathematical implementation. */
fn solve_with<S: LeastSquaresSolver>(
    solver: S,
    problem: &KinematicProblem,
    workspace: &mut SolverWorkspace,
) -> Result<KinematicSolution, KinematicsError> {
    let mut solution = KinematicSolution::invalid();
    DampedLeastSquares::from_linear_solver(solver).solve(problem, workspace, &mut solution)?;
    Ok(solution)
}

/** Build a workspace from a problem's compiled model. */
fn workspace(problem: &KinematicProblem) -> SolverWorkspace {
    SolverWorkspace::new(problem.kinematics().clone()).expect("workspace")
}

/** Assert that one solver converged with a small residual. */
fn assert_converged(name: &str, solution: &KinematicSolution) {
    assert_eq!(solution.status(), SolutionStatus::Converged, "{name}");
    assert!(solution.configuration().is_some(), "{name} configuration");
    assert!(
        solution.final_residual_norm() < 1e-5,
        "{name} residual {}",
        solution.final_residual_norm()
    );
}

/** Verify every mathematical implementation on the bed-slinger reference model. */
#[test]
fn bed_slinger_converges_with_every_solver() {
    let model = BedSlinger::builder()
        .with_nozzle_placement(Transform3::from_translation(3.0, 0.0, 0.0).expect("nozzle"))
        .with_build_plate_placement(Transform3::from_translation(0.0, 2.0, 0.0).expect("plate"))
        .build()
        .expect("model");
    let compiled = model.compile().expect("compile");
    let seed = compiled.neutral_configuration().expect("seed");
    let task = model.position_task(Vector3::new(50.0, 80.0, 10.0).expect("target"));
    let problem = KinematicProblem::new(compiled, task, seed).expect("problem");
    let mut workspace = workspace(&problem);
    assert_converged(
        "cholesky",
        &solve_with(NormalEquationsCholesky::new(), &problem, &mut workspace).expect("cholesky"),
    );
    assert_converged(
        "qr",
        &solve_with(HouseholderQR::new(), &problem, &mut workspace).expect("qr"),
    );
    assert_converged(
        "svd",
        &solve_with(SvdLeastSquares::new(), &problem, &mut workspace).expect("svd"),
    );
}

/** Verify every solver on both XYZC reference topologies. */
#[test]
fn xyzc_reference_models_converge_with_every_solver() {
    let head = CartesianXYZCHead::builder()
        .with_tool_placement(Transform3::from_translation(10.0, 0.0, 0.0).expect("tool"))
        .build()
        .expect("head");
    let head_compiled = head.compile().expect("head compile");
    let head_seed = head_compiled.neutral_configuration().expect("head seed");
    let head_task = head
        .task(
            Vector3::new(100.0, 200.0, 50.0).expect("target"),
            std::f64::consts::FRAC_PI_2,
        )
        .expect("head task");
    let head_problem = KinematicProblem::new(head_compiled, head_task, head_seed).expect("head");
    let mut head_workspace = workspace(&head_problem);
    assert_converged(
        "head cholesky",
        &solve_with(
            NormalEquationsCholesky::new(),
            &head_problem,
            &mut head_workspace,
        )
        .expect("head cholesky"),
    );
    assert_converged(
        "head qr",
        &solve_with(HouseholderQR::new(), &head_problem, &mut head_workspace).expect("head qr"),
    );
    assert_converged(
        "head svd",
        &solve_with(SvdLeastSquares::new(), &head_problem, &mut head_workspace).expect("head svd"),
    );

    let table = CartesianXYZCTable::builder()
        .with_workpiece_placement(Transform3::from_translation(0.0, 5.0, 0.0).expect("workpiece"))
        .build()
        .expect("table");
    let table_compiled = table.compile().expect("table compile");
    let table_seed = table_compiled.neutral_configuration().expect("table seed");
    let table_task = table
        .task(
            Vector3::new(100.0, 200.0, 50.0).expect("target"),
            std::f64::consts::FRAC_PI_2,
        )
        .expect("table task");
    let table_problem =
        KinematicProblem::new(table_compiled, table_task, table_seed).expect("table");
    let mut table_workspace = workspace(&table_problem);
    assert_converged(
        "table cholesky",
        &solve_with(
            NormalEquationsCholesky::new(),
            &table_problem,
            &mut table_workspace,
        )
        .expect("table cholesky"),
    );
    assert_converged(
        "table qr",
        &solve_with(HouseholderQR::new(), &table_problem, &mut table_workspace).expect("table qr"),
    );
    assert_converged(
        "table svd",
        &solve_with(SvdLeastSquares::new(), &table_problem, &mut table_workspace)
            .expect("table svd"),
    );
}
