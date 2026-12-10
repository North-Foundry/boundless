//! Replaceable inverse-kinematics solvers and their shared problem model.

mod damped_least_squares;
mod problem;
mod settings;
mod solution;
mod workspace;

pub use damped_least_squares::DampedLeastSquares;
pub use problem::{ConstraintPolicy, KinematicProblem};
pub use settings::SolverSettings;
pub(crate) use solution::SolutionOutcome;
pub use solution::{
    JacobianDiagnostics, KinematicDiagnostics, KinematicSolution, KinematicSolutionParts,
    SolutionStatus,
};
pub use workspace::SolverWorkspace;

pub use boundless_math::{
    HouseholderQR, LeastSquaresDiagnostics, LeastSquaresSolver, LeastSquaresWorkspace,
    NormalEquationsCholesky, SvdLeastSquares, WorkspaceRequirements,
};

use crate::KinematicsError;

/// Replaceable numerical or analytical inverse-kinematics algorithm.
pub trait KinematicSolver: Send + Sync {
    /**
     * Solve one validated problem into reusable workspace storage.
     */
    fn solve(
        &self,
        problem: &KinematicProblem,
        workspace: &mut SolverWorkspace,
        output: &mut KinematicSolution,
    ) -> Result<(), KinematicsError>;

    /**
     * Prepare reusable workspace and output storage for repeated execution.
     *
     * Preparation may allocate. The default implementation prepares solver-
     * independent kinematic storage and output buffers; implementations with
     * mathematical workspaces should extend it.
     */
    fn prepare(
        &self,
        problem: &KinematicProblem,
        workspace: &mut SolverWorkspace,
        output: &mut KinematicSolution,
    ) -> Result<(), KinematicsError> {
        workspace.prepare(problem)?;
        output.prepare_storage(problem)?;
        Ok(())
    }

    /**
     * Execute one solve using storage prepared by [`KinematicSolver::prepare`].
     *
     * The default implementation delegates to [`KinematicSolver::solve`], which
     * external implementations already provide. Implementations that support a
     * genuinely allocation-free prepared path override this method.
     */
    fn solve_into(
        &self,
        problem: &KinematicProblem,
        workspace: &mut SolverWorkspace,
        output: &mut KinematicSolution,
    ) -> Result<(), KinematicsError> {
        self.solve(problem, workspace, output)
    }
}
