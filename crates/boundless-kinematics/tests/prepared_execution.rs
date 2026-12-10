use std::sync::Arc;

use boundless_kinematics::graph::KinematicGraphBuilder;
use boundless_kinematics::models::CartesianXYZCHead;
use boundless_kinematics::solvers::{
    DampedLeastSquares, KinematicProblem, KinematicSolution, KinematicSolver,
    NormalEquationsCholesky, SolutionStatus, SolverWorkspace, SvdLeastSquares,
};
use boundless_kinematics::tasks::{KinematicTask, PositionTask};
use boundless_kinematics::{Transform3, Vector3};

/** Verify that a workspace with different mathematical requirements is rejected. */
#[test]
fn prepared_state_mismatch_is_explicit() {
    let head = CartesianXYZCHead::builder().build().expect("head");
    let compiled = head.compile().expect("compile");
    let seed = compiled.neutral_configuration().expect("seed");
    let task: Arc<dyn KinematicTask> = Arc::new(
        head.task(Vector3::new(20.0, 10.0, 5.0).expect("target"), 0.2)
            .expect("task"),
    );
    let problem = KinematicProblem::new_shared(compiled.clone(), task, seed).expect("problem");
    let mut workspace = SolverWorkspace::new(compiled).expect("workspace");
    let mut output = KinematicSolution::invalid();
    DampedLeastSquares::from_linear_solver(NormalEquationsCholesky::new())
        .prepare(&problem, &mut workspace, &mut output)
        .expect("prepare");
    // Replacing the task dimension invalidates the prepared shape.
    let mut problem = problem;
    problem
        .set_task(PositionTask::new(
            head.frames().tool_tcp,
            Vector3::new(10.0, 0.0, 0.0).expect("position"),
        ))
        .expect("replace task");
    let error = DampedLeastSquares::from_linear_solver(NormalEquationsCholesky::new())
        .solve_into(&problem, &mut workspace, &mut output)
        .expect_err("shape mismatch");
    assert!(matches!(
        error,
        boundless_kinematics::KinematicsError::InvalidSolverConfiguration { .. }
    ));
    assert_eq!(output.status(), SolutionStatus::InvalidProblem);
    assert!(output.configuration().is_none());
}

/** Verify that a failed prepared solve never republishes an older success. */
#[test]
fn failed_prepared_solve_does_not_publish_stale_configuration() {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("stale-base").expect("base");
    let slide = builder.add_link("stale-slide").expect("slide");
    builder
        .add_joint(
            base,
            slide,
            Transform3::identity(),
            boundless_kinematics::joints::PrismaticJoint::new(Vector3::unit_x()).expect("joint"),
        )
        .expect("add joint");
    let frame = builder
        .add_frame(slide, "stale-frame", Transform3::identity())
        .expect("frame");
    let compiled = builder.build().expect("graph").compile().expect("compile");
    let seed = compiled.neutral_configuration().expect("seed");
    let first_task = PositionTask::new(frame, Vector3::new(5.0, 0.0, 0.0).expect("target"));
    let mut problem = KinematicProblem::new(compiled.clone(), first_task, seed).expect("problem");
    let mut workspace = SolverWorkspace::new(compiled).expect("workspace");
    let mut output = KinematicSolution::invalid();
    let solver = DampedLeastSquares::from_linear_solver(SvdLeastSquares::new());
    solver
        .prepare(&problem, &mut workspace, &mut output)
        .expect("prepare");
    solver
        .solve_into(&problem, &mut workspace, &mut output)
        .expect("successful solve");
    assert_eq!(output.status(), SolutionStatus::Converged);
    assert!(output.configuration().is_some());
    problem
        .set_task(PositionTask::new(
            frame,
            Vector3::new(5.0, 10.0, 0.0).expect("unreachable target"),
        ))
        .expect("replace target");
    let error = solver
        .solve_into(&problem, &mut workspace, &mut output)
        .expect_err("unreachable target");
    assert!(matches!(
        error,
        boundless_kinematics::KinematicsError::SolverStalled { .. }
            | boundless_kinematics::KinematicsError::SolverIterationLimit { .. }
    ));
    assert!(output.configuration().is_none());
    assert_ne!(output.status(), SolutionStatus::Converged);
    problem
        .set_task(PositionTask::new(
            frame,
            Vector3::new(5.0, 0.0, 0.0).expect("reachable target"),
        ))
        .expect("restore target");
    solver
        .solve_into(&problem, &mut workspace, &mut output)
        .expect("solve after failure");
    assert_eq!(output.status(), SolutionStatus::Converged);
    assert!(output.configuration().is_some());
}
