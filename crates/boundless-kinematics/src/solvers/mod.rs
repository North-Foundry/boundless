//! Replaceable inverse-kinematics solvers and their shared problem model.

mod damped_least_squares;
mod problem;
mod settings;
mod solution;
mod workspace;

pub use damped_least_squares::DampedLeastSquares;
pub use problem::{ConstraintPolicy, KinematicProblem};
pub use settings::SolverSettings;
pub use solution::{KinematicSolution, KinematicSolutionParts, SolutionStatus};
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
}
