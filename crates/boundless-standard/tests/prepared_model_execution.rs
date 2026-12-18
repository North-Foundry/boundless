use std::sync::Arc;

use boundless_kinematics::Vector3;
use boundless_kinematics::solvers::{
    DampedLeastSquares, KinematicProblem, KinematicSolution, KinematicSolver,
    NormalEquationsCholesky, SolutionStatus, SolverWorkspace,
};
use boundless_kinematics::tasks::{KinematicTask, PositionTask};
use boundless_standard::kinematics::CartesianXYZCHead;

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
