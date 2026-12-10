use std::sync::atomic::{AtomicUsize, Ordering};

use boundless_kinematics::graph::KinematicGraphBuilder;
use boundless_kinematics::joints::{JointLimits, PrismaticJoint, RevoluteJoint};
use boundless_kinematics::models::{BedSlinger, CartesianXYZCHead, CartesianXYZCTable};
use boundless_kinematics::solvers::{
    DampedLeastSquares, HouseholderQR, KinematicProblem, KinematicSolution, KinematicSolver,
    LeastSquaresDiagnostics, LeastSquaresSolver, LeastSquaresWorkspace, NormalEquationsCholesky,
    SolutionStatus, SolverSettings, SolverWorkspace, SvdLeastSquares, WorkspaceRequirements,
};
use boundless_kinematics::tasks::PositionTask;
use boundless_kinematics::{KinematicsError, MathError, Scalar, Transform3, Vector3};

/** An external single-column least-squares solver using public workspace storage. */
struct ExternalWorkspaceSolver;

impl LeastSquaresSolver for ExternalWorkspaceSolver {
    /**
     * Require one scalar triple and one index for a single-column system.
     */
    fn workspace_requirements(
        &self,
        rows: usize,
        columns: usize,
    ) -> Result<WorkspaceRequirements, MathError> {
        if rows == 0 {
            return Err(MathError::InvalidDimension);
        }
        if columns != 1 {
            return Err(MathError::UnsupportedSystemShape { rows, columns });
        }
        Ok(WorkspaceRequirements::new(3, 1))
    }

    /**
     * Solve a general single-column least-squares problem with scaled sums.
     */
    fn solve(
        &self,
        matrix: &boundless_kinematics::DenseMatrix,
        right_hand_side: &[Scalar],
        output: &mut [Scalar],
        workspace: &mut LeastSquaresWorkspace,
    ) -> Result<LeastSquaresDiagnostics, MathError> {
        let rows = matrix.rows();
        if matrix.columns() != 1 {
            return Err(MathError::UnsupportedSystemShape {
                rows,
                columns: matrix.columns(),
            });
        }
        if right_hand_side.len() != rows || output.len() != 1 {
            return Err(MathError::DimensionMismatch {
                expected: rows,
                actual: right_hand_side.len(),
            });
        }
        let (scalars, indices) = workspace.split_mut(3, 1)?;
        let maximum = (0..rows)
            .map(|row| matrix.value(row, 0).expect("entry").abs())
            .fold(0.0 as Scalar, Scalar::max);
        if maximum == 0.0 {
            return Err(MathError::RankDeficientSystem {
                rank: 0,
                columns: 1,
            });
        }
        let rhs_scale = right_hand_side
            .iter()
            .fold(0.0 as Scalar, |maximum, value| maximum.max(value.abs()));
        let mut sum = 0.0;
        let mut dot = 0.0;
        for (row, rhs_value) in right_hand_side.iter().enumerate() {
            let value = matrix.value(row, 0).expect("entry") / maximum;
            sum = value.mul_add(value, sum);
            if rhs_scale > 0.0 {
                dot = value.mul_add(*rhs_value / rhs_scale, dot);
            }
        }
        if sum == 0.0 {
            return Err(MathError::RankDeficientSystem {
                rank: 0,
                columns: 1,
            });
        }
        let solution = (dot / sum) * (rhs_scale / maximum);
        if !solution.is_finite() {
            return Err(MathError::NonFiniteResult);
        }
        scalars[0] = maximum;
        scalars[1] = sum;
        scalars[2] = dot;
        indices[0] = 0;
        output[0] = solution;
        Ok(LeastSquaresDiagnostics::new(0.0))
    }
}

/** Solve one problem with an explicit mathematical implementation. */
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

/** Build a six-revolute synthetic chain and return its compiled model and TCP. */
fn serial_chain() -> (
    boundless_kinematics::compiler::CompiledKinematics,
    boundless_kinematics::identity::FrameId,
    Vec<boundless_kinematics::identity::JointId>,
) {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let mut parent = base;
    let mut joints = Vec::new();
    let axes = [Vector3::unit_z(), Vector3::unit_y(), Vector3::unit_x()];
    for index in 0..6 {
        let link = builder.add_link(format!("link-{index}")).expect("link");
        let joint = builder
            .add_joint(
                parent,
                link,
                Transform3::from_translation(10.0, 0.0, 0.0).expect("placement"),
                RevoluteJoint::new(axes[index % axes.len()]).expect("joint"),
            )
            .expect("add joint");
        joints.push(joint);
        parent = link;
    }
    let tcp = builder
        .add_frame(parent, "tcp", Transform3::identity())
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    (compiled, tcp, joints)
}

/** Verify a redundant six-joint position task with every solver. */
#[test]
fn synthetic_six_joint_chain_converges_with_every_solver() {
    let (compiled, tcp, joints) = serial_chain();
    let mut reference = compiled.neutral_configuration().expect("neutral");
    for (index, joint) in joints.iter().enumerate() {
        reference
            .set_joint(*joint, &[0.15 * (index as Scalar + 1.0)])
            .expect("angle");
    }
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&reference).expect("evaluate");
    let target = runtime.frame_transform(tcp).expect("frame").translation();
    let mut seed = compiled.neutral_configuration().expect("seed");
    seed.set_joint(joints[0], &[0.05]).expect("seed");
    let task = PositionTask::new(tcp, target);
    let problem = KinematicProblem::new(compiled, task, seed).expect("problem");
    let mut workspace = workspace(&problem);
    assert_converged(
        "chain cholesky",
        &solve_with(NormalEquationsCholesky::new(), &problem, &mut workspace)
            .expect("chain cholesky"),
    );
    assert_converged(
        "chain qr",
        &solve_with(HouseholderQR::new(), &problem, &mut workspace).expect("chain qr"),
    );
    assert_converged(
        "chain svd",
        &solve_with(SvdLeastSquares::new(), &problem, &mut workspace).expect("chain svd"),
    );
}

/** Verify a nearly dependent Jacobian and underdetermined task with SVD. */
#[test]
fn nearly_dependent_jacobian_is_solved_by_svd() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let first = builder.add_link("first").expect("first");
    let second = builder.add_link("second").expect("second");
    let first_joint = builder
        .add_joint(
            base,
            first,
            Transform3::identity(),
            RevoluteJoint::new(Vector3::unit_z()).expect("joint"),
        )
        .expect("first");
    let second_joint = builder
        .add_joint(
            first,
            second,
            Transform3::identity(),
            RevoluteJoint::new(Vector3::unit_z()).expect("joint"),
        )
        .expect("second");
    let tcp = builder
        .add_frame(
            second,
            "tcp",
            Transform3::from_translation(10.0, 0.0, 0.0).expect("offset"),
        )
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let mut reference = compiled.neutral_configuration().expect("neutral");
    reference.set_joint(first_joint, &[0.3]).expect("first");
    reference.set_joint(second_joint, &[0.3]).expect("second");
    let mut runtime = compiled.create_runtime().expect("runtime");
    runtime.evaluate(&reference).expect("evaluate");
    let target = runtime.frame_transform(tcp).expect("frame").translation();
    let seed = compiled.neutral_configuration().expect("seed");
    let task = PositionTask::new(tcp, target);
    let problem = KinematicProblem::new(compiled, task, seed).expect("problem");
    let mut workspace = workspace(&problem);
    let solution = solve_with(SvdLeastSquares::new(), &problem, &mut workspace).expect("svd");
    assert_converged("dependent svd", &solution);
    assert!(solution.iterations() > 0);
}

/** Verify joint limits are reported identically for every mathematical solver. */
#[test]
fn joint_limit_failure_is_solver_independent() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let slide = builder.add_link("slide").expect("slide");
    builder
        .add_joint_with_limits(
            base,
            slide,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
            JointLimits::new(vec![(Some(0.0), Some(1.0))]).expect("limits"),
            boundless_kinematics::graph::JointControl::Active,
        )
        .expect("joint");
    let frame = builder
        .add_frame(slide, "frame", Transform3::identity())
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let seed = compiled.neutral_configuration().expect("seed");
    let task = PositionTask::new(frame, Vector3::new(2.0, 0.0, 0.0).expect("target"));
    let settings = SolverSettings {
        max_backtracking_steps: 1,
        max_linear_step: 1.0,
        ..SolverSettings::default()
    };
    let problem = KinematicProblem::new(compiled, task, seed)
        .expect("problem")
        .with_settings(settings)
        .expect("settings");
    let mut workspace = workspace(&problem);
    for error in [
        solve_with(NormalEquationsCholesky::new(), &problem, &mut workspace).expect_err("cholesky"),
        solve_with(HouseholderQR::new(), &problem, &mut workspace).expect_err("qr"),
        solve_with(SvdLeastSquares::new(), &problem, &mut workspace).expect_err("svd"),
    ] {
        assert!(matches!(error, KinematicsError::JointLimitViolation { .. }));
    }
}

/** An external mathematical solver that records calls and can fail on demand. */
struct ExternalSolver {
    calls: AtomicUsize,
    fail: bool,
}

impl ExternalSolver {
    /**
     * Create a delegating solver with the normal-equations implementation.
     */
    fn new() -> Self {
        Self {
            calls: AtomicUsize::new(0),
            fail: false,
        }
    }

    /**
     * Create a delegating solver that always reports a numerical failure.
     */
    fn failing() -> Self {
        Self {
            calls: AtomicUsize::new(0),
            fail: true,
        }
    }
}

impl LeastSquaresSolver for ExternalSolver {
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
     * Record one call and delegate or fail.
     */
    fn solve(
        &self,
        matrix: &boundless_kinematics::DenseMatrix,
        right_hand_side: &[Scalar],
        output: &mut [Scalar],
        workspace: &mut LeastSquaresWorkspace,
    ) -> Result<LeastSquaresDiagnostics, MathError> {
        self.calls.fetch_add(1, Ordering::SeqCst);
        if self.fail {
            return Err(MathError::NumericalFailure);
        }
        NormalEquationsCholesky::new().solve(matrix, right_hand_side, output, workspace)
    }
}

/** Build one single-prismatic-axis fixture. */
fn prismatic_fixture() -> (
    boundless_kinematics::compiler::CompiledKinematics,
    boundless_kinematics::identity::FrameId,
) {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("base").expect("base");
    let slide = builder.add_link("slide").expect("slide");
    builder
        .add_joint(
            base,
            slide,
            Transform3::identity(),
            PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("joint");
    let frame = builder
        .add_frame(slide, "frame", Transform3::identity())
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    (compiled, frame)
}

/** Build one single-prismatic-axis problem. */
fn prismatic_problem(target_x: Scalar) -> KinematicProblem {
    let (compiled, frame) = prismatic_fixture();
    let seed = compiled.neutral_configuration().expect("seed");
    let task = PositionTask::new(frame, Vector3::new(target_x, 0.0, 0.0).expect("target"));
    KinematicProblem::new(compiled, task, seed).expect("problem")
}

/** Verify external solver participation and error propagation. */
#[test]
fn external_least_squares_solver_participates() {
    let problem = prismatic_problem(10.0);
    let mut workspace = workspace(&problem);
    let solver = ExternalSolver::new();
    let solution = solve_with(&solver, &problem, &mut workspace).expect("external");
    assert_converged("external", &solution);
    assert!(solver.calls.load(Ordering::SeqCst) > 0);

    let failing = ExternalSolver::failing();
    let error = solve_with(&failing, &problem, &mut workspace).expect_err("failing");
    assert!(matches!(
        error,
        KinematicsError::Math(MathError::NumericalFailure)
    ));
    assert!(failing.calls.load(Ordering::SeqCst) > 0);
}

/** Verify dynamic solver selection through a boxed trait object. */
#[test]
fn boxed_solver_selection_participates() {
    let problem = prismatic_problem(6.0);
    let mut workspace = workspace(&problem);
    let solver: Box<dyn LeastSquaresSolver> = Box::new(SvdLeastSquares::new());
    let solution = solve_with(solver, &problem, &mut workspace).expect("boxed");
    assert_converged("boxed", &solution);
    let replacement = DampedLeastSquares::new().with_linear_solver(SvdLeastSquares::new());
    let mut solution = KinematicSolution::invalid();
    replacement
        .solve(&problem, &mut workspace, &mut solution)
        .expect("replacement");
    assert_converged("replacement", &solution);
}

/** Verify one workspace can be reused for consecutive independent targets. */
#[test]
fn workspace_reuse_across_consecutive_targets() {
    let (compiled, frame) = prismatic_fixture();
    let seed = compiled.neutral_configuration().expect("seed");
    let problem = KinematicProblem::new(
        compiled.clone(),
        PositionTask::new(frame, Vector3::new(10.0, 0.0, 0.0).expect("target")),
        seed,
    )
    .expect("first problem");
    let mut workspace = workspace(&problem);
    for solver in [
        &NormalEquationsCholesky::new() as &dyn LeastSquaresSolver,
        &HouseholderQR::new(),
        &SvdLeastSquares::new(),
    ] {
        let first = solve_with(solver, &problem, &mut workspace).expect("first");
        assert_converged("reuse first", &first);
        let second_problem = KinematicProblem::new(
            compiled.clone(),
            PositionTask::new(frame, Vector3::new(-4.0, 0.0, 0.0).expect("target")),
            problem.seed().clone(),
        )
        .expect("second problem");
        let second = solve_with(solver, &second_problem, &mut workspace).expect("second");
        assert_converged("reuse second", &second);
    }
}

/** Verify that an external workspace solver can drive bounded inverse solving. */
#[test]
fn external_workspace_solver_participates() {
    let problem = prismatic_problem(10.0);
    let mut workspace = workspace(&problem);
    let solution = solve_with(ExternalWorkspaceSolver, &problem, &mut workspace)
        .expect("external workspace solver");
    assert_converged("external workspace solver", &solution);
    assert!(solution.iterations() > 0);
}
