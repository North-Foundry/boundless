use std::sync::atomic::{AtomicUsize, Ordering};

use boundless_kinematics::graph::KinematicGraphBuilder;
use boundless_kinematics::joints::{PrismaticJoint, RevoluteJoint};
use boundless_kinematics::solvers::{
    DampedLeastSquares, KinematicSolver, LeastSquaresDiagnostics, LeastSquaresSolver,
    LeastSquaresWorkspace, NormalEquationsCholesky, SolutionStatus, SolverSettings,
    SolverWorkspace, SvdLeastSquares, WorkspaceRequirements,
};
use boundless_kinematics::tasks::PositionTask;
use boundless_kinematics::{KinematicsError, MathError, Scalar, Transform3, Vector3};

/** A delegating solver that replaces the reported numerical diagnostics. */
struct ReportingSolver {
    diagnostics: LeastSquaresDiagnostics,
}

impl LeastSquaresSolver for ReportingSolver {
    /**
     * Delegate workspace requirements.
     */
    fn workspace_requirements(
        &self,
        rows: usize,
        columns: usize,
    ) -> Result<WorkspaceRequirements, MathError> {
        NormalEquationsCholesky::new().workspace_requirements(rows, columns)
    }

    /**
     * Solve the real problem and publish the configured diagnostics.
     */
    fn solve(
        &self,
        matrix: &boundless_kinematics::DenseMatrix,
        right_hand_side: &[Scalar],
        output: &mut [Scalar],
        workspace: &mut LeastSquaresWorkspace,
    ) -> Result<LeastSquaresDiagnostics, MathError> {
        NormalEquationsCholesky::new().solve(matrix, right_hand_side, output, workspace)?;
        Ok(self.diagnostics)
    }
}

/** A solver that returns a non-finite physical step. */
struct NonFiniteStepSolver;

impl LeastSquaresSolver for NonFiniteStepSolver {
    /**
     * Delegate workspace requirements.
     */
    fn workspace_requirements(
        &self,
        rows: usize,
        columns: usize,
    ) -> Result<WorkspaceRequirements, MathError> {
        NormalEquationsCholesky::new().workspace_requirements(rows, columns)
    }

    /**
     * Delegate the solve but corrupt the output step.
     */
    fn solve(
        &self,
        matrix: &boundless_kinematics::DenseMatrix,
        right_hand_side: &[Scalar],
        output: &mut [Scalar],
        workspace: &mut LeastSquaresWorkspace,
    ) -> Result<LeastSquaresDiagnostics, MathError> {
        let diagnostics =
            NormalEquationsCholesky::new().solve(matrix, right_hand_side, output, workspace)?;
        for value in output.iter_mut() {
            *value = Scalar::NAN;
        }
        Ok(diagnostics)
    }
}

/** A solver that succeeds once and then reports a mathematical failure. */
struct FailAfterFirstSolver {
    calls: AtomicUsize,
}

impl FailAfterFirstSolver {
    /**
     * Create a solver whose first call delegates successfully.
     */
    const fn new() -> Self {
        Self {
            calls: AtomicUsize::new(0),
        }
    }
}

impl LeastSquaresSolver for FailAfterFirstSolver {
    /**
     * Delegate workspace requirements.
     */
    fn workspace_requirements(
        &self,
        rows: usize,
        columns: usize,
    ) -> Result<WorkspaceRequirements, MathError> {
        NormalEquationsCholesky::new().workspace_requirements(rows, columns)
    }

    /**
     * Delegate the first solve and fail every later call.
     */
    fn solve(
        &self,
        matrix: &boundless_kinematics::DenseMatrix,
        right_hand_side: &[Scalar],
        output: &mut [Scalar],
        workspace: &mut LeastSquaresWorkspace,
    ) -> Result<LeastSquaresDiagnostics, MathError> {
        if self.calls.fetch_add(1, Ordering::SeqCst) > 0 {
            return Err(MathError::NonFiniteResult);
        }
        NormalEquationsCholesky::new().solve(matrix, right_hand_side, output, workspace)
    }
}

/** Build one reachable single-slide problem. */
fn prismatic_problem() -> boundless_kinematics::solvers::KinematicProblem {
    prismatic_problem_with_settings(SolverSettings::default())
}

/** Build one single-slide problem with explicit solver settings. */
fn prismatic_problem_with_settings(
    settings: SolverSettings,
) -> boundless_kinematics::solvers::KinematicProblem {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("diagnostic-base").expect("base");
    let slide = builder.add_link("diagnostic-slide").expect("slide");
    builder
        .add_joint(
            base,
            slide,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("joint");
    let frame = builder
        .add_frame(slide, "diagnostic-frame", Transform3::identity())
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let seed = compiled.neutral_configuration().expect("seed");
    let task = PositionTask::new(frame, Vector3::new(5.0, 0.0, 0.0).expect("target"));
    boundless_kinematics::solvers::KinematicProblem::new(compiled, task, seed)
        .expect("problem")
        .with_settings(settings)
        .expect("settings")
}

/** Solve one problem with a custom mathematical solver. */
fn solve_with(
    solver: impl LeastSquaresSolver,
    problem: &boundless_kinematics::solvers::KinematicProblem,
) -> Result<boundless_kinematics::solvers::KinematicSolution, KinematicsError> {
    let mut workspace = SolverWorkspace::new(problem.kinematics().clone()).expect("workspace");
    let mut output = boundless_kinematics::solvers::KinematicSolution::invalid();
    DampedLeastSquares::from_linear_solver(solver).solve(problem, &mut workspace, &mut output)?;
    Ok(output)
}

/** Verify non-converged external results never become valid inverse steps. */
#[test]
fn non_converged_math_results_are_rejected() {
    let problem = prismatic_problem();
    let solver = ReportingSolver {
        diagnostics: LeastSquaresDiagnostics {
            iterations: Some(3),
            converged: false,
            ..LeastSquaresDiagnostics::new(0.0)
        },
    };
    let mut workspace = SolverWorkspace::new(problem.kinematics().clone()).expect("workspace");
    let mut output = boundless_kinematics::solvers::KinematicSolution::invalid();
    let error = DampedLeastSquares::from_linear_solver(solver)
        .solve(&problem, &mut workspace, &mut output)
        .expect_err("non-converged");
    assert_eq!(
        error,
        KinematicsError::Math(MathError::SolverDidNotConverge { iterations: 3 })
    );
    assert_eq!(output.status(), SolutionStatus::NumericalFailure);
    assert!(output.configuration().is_none());
}

/** Verify invalid optional diagnostics are rejected. */
#[test]
fn invalid_math_diagnostics_are_rejected() {
    for diagnostics in [
        LeastSquaresDiagnostics {
            residual_norm: Scalar::NAN,
            ..LeastSquaresDiagnostics::new(0.0)
        },
        LeastSquaresDiagnostics {
            condition_number: Some(Scalar::INFINITY),
            ..LeastSquaresDiagnostics::new(0.0)
        },
        LeastSquaresDiagnostics {
            largest_singular_value: Some(Scalar::NAN),
            ..LeastSquaresDiagnostics::new(0.0)
        },
    ] {
        let problem = prismatic_problem();
        let error =
            solve_with(ReportingSolver { diagnostics }, &problem).expect_err("invalid diagnostics");
        assert_eq!(error, KinematicsError::Math(MathError::NonFiniteResult));
    }
}

/** Verify a non-finite physical step is not clamped into an apparently valid step. */
#[test]
fn non_finite_math_steps_are_rejected() {
    let problem = prismatic_problem();
    let error = solve_with(NonFiniteStepSolver, &problem).expect_err("non-finite step");
    assert!(matches!(error, KinematicsError::NumericalFailure { .. }));
}

/** Verify augmented-system diagnostics are not confused with Jacobian rank. */
#[test]
fn augmented_diagnostics_describe_the_damped_system() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("rank-base").expect("base");
    let first = builder.add_link("rank-first").expect("first");
    let second = builder.add_link("rank-second").expect("second");
    let first_joint = builder
        .add_joint(
            base,
            first,
            Transform3::identity(),
            RevoluteJoint::new(Vector3::unit_z()).expect("joint"),
        )
        .expect("first joint");
    let second_joint = builder
        .add_joint(
            first,
            second,
            Transform3::identity(),
            RevoluteJoint::new(Vector3::unit_z()).expect("joint"),
        )
        .expect("second joint");
    let tcp = builder
        .add_frame(
            second,
            "rank-tcp",
            Transform3::from_translation(10.0, 0.0, 0.0).expect("offset"),
        )
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let mut reference = compiled.neutral_configuration().expect("neutral");
    reference
        .set_joint(first_joint, &[0.3])
        .expect("first angle");
    reference
        .set_joint(second_joint, &[0.3])
        .expect("second angle");
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&reference).expect("evaluate");
    let target = runtime.frame_transform(tcp).expect("tcp").translation();
    let seed = compiled.neutral_configuration().expect("seed");
    let task = PositionTask::new(tcp, target);
    let problem = boundless_kinematics::solvers::KinematicProblem::new(compiled, task, seed)
        .expect("problem");
    let solution = solve_with(SvdLeastSquares::new(), &problem).expect("solve");
    assert_eq!(solution.status(), SolutionStatus::Converged);
    let diagnostics = solution.diagnostics();
    let augmented = diagnostics.augmented_system.expect("augmented diagnostics");
    assert_eq!(augmented.estimated_rank, Some(2));
    assert!(diagnostics.jacobian.is_none());
    assert!(diagnostics.mathematical_solves > 0);
    assert!(diagnostics.mathematical_converged);
    assert!(diagnostics.maximum_mathematical_iterations > 0);
    assert!(
        diagnostics.total_mathematical_iterations >= diagnostics.maximum_mathematical_iterations
    );
}

/** Verify failure after successful iterations preserves mathematical observations. */
#[test]
fn mathematical_diagnostics_survive_later_failures() {
    let problem = prismatic_problem_with_settings(SolverSettings {
        max_linear_step: 1.0,
        ..SolverSettings::default()
    });
    let mut workspace = SolverWorkspace::new(problem.kinematics().clone()).expect("workspace");
    let mut output = boundless_kinematics::solvers::KinematicSolution::invalid();
    let error = DampedLeastSquares::from_linear_solver(FailAfterFirstSolver::new())
        .solve(&problem, &mut workspace, &mut output)
        .expect_err("later failure");
    assert_eq!(error, KinematicsError::Math(MathError::NonFiniteResult));
    assert_eq!(output.status(), SolutionStatus::NumericalFailure);
    assert!(output.configuration().is_none());
    let diagnostics = output.diagnostics();
    assert_eq!(diagnostics.mathematical_solves, 1);
    assert!(diagnostics.augmented_system.is_some());
    assert!(diagnostics.mathematical_converged);
}
