use boundless_math::Scalar;

use crate::runtime::KinematicConfiguration;

/// Outcome classification for one inverse solve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolutionStatus {
    /// Every task residual met its configured tolerance.
    Converged,
    /// No bounded backtracking step improved the scaled objective.
    Stalled,
    /// The configured iteration limit was exhausted.
    IterationLimit,
    /// No bounded step satisfied the configured joint limits.
    JointLimitFailure,
    /// A numerical operation failed before convergence.
    NumericalFailure,
    /// The problem, target, seed, or constraints were rejected.
    InvalidProblem,
}

/// Complete fields for one external solver result.
#[derive(Clone, Debug)]
pub struct KinematicSolutionParts {
    pub status: SolutionStatus,
    pub configuration: Option<KinematicConfiguration>,
    pub iterations: usize,
    pub initial_residual_norm: Scalar,
    pub final_residual_norm: Scalar,
    pub scaled_residual_norm: Scalar,
    pub residuals: Vec<Scalar>,
    pub constraint_violation: Option<Scalar>,
}

/// Solver output and diagnostics, including the configuration only on success.
#[derive(Clone, Debug)]
pub struct KinematicSolution {
    status: SolutionStatus,
    configuration: Option<KinematicConfiguration>,
    iterations: usize,
    initial_residual_norm: Scalar,
    final_residual_norm: Scalar,
    scaled_residual_norm: Scalar,
    residuals: Vec<Scalar>,
    constraint_violation: Option<Scalar>,
}

impl KinematicSolution {
    /**
     * Construct an empty invalid-problem result.
     */
    pub fn invalid() -> Self {
        Self {
            status: SolutionStatus::InvalidProblem,
            configuration: None,
            iterations: 0,
            initial_residual_norm: 0.0,
            final_residual_norm: 0.0,
            scaled_residual_norm: 0.0,
            residuals: Vec::new(),
            constraint_violation: None,
        }
    }

    /**
     * Return the outcome classification.
     */
    pub const fn status(&self) -> SolutionStatus {
        self.status
    }

    /**
     * Borrow the final configuration when the solve converged.
     */
    pub fn configuration(&self) -> Option<&KinematicConfiguration> {
        self.configuration.as_ref()
    }

    /**
     * Take the final configuration when the solve converged.
     */
    pub fn into_configuration(self) -> Option<KinematicConfiguration> {
        self.configuration
    }

    /**
     * Return the number of executed solver iterations.
     */
    pub const fn iterations(&self) -> usize {
        self.iterations
    }

    /**
     * Return the initial unscaled residual norm.
     */
    pub const fn initial_residual_norm(&self) -> Scalar {
        self.initial_residual_norm
    }

    /**
     * Return the final unscaled residual norm.
     */
    pub const fn final_residual_norm(&self) -> Scalar {
        self.final_residual_norm
    }

    /**
     * Return the final scaled residual norm.
     */
    pub const fn scaled_residual_norm(&self) -> Scalar {
        self.scaled_residual_norm
    }

    /**
     * Borrow every final unscaled residual component.
     */
    pub fn residuals(&self) -> &[Scalar] {
        &self.residuals
    }

    /**
     * Return the largest absolute constraint residual observed after success.
     */
    pub const fn constraint_violation(&self) -> Option<Scalar> {
        self.constraint_violation
    }

    /**
     * Replace the solution fields from one completed solve.
     */
    pub fn from_parts(parts: KinematicSolutionParts) -> Self {
        Self {
            status: parts.status,
            configuration: parts.configuration,
            iterations: parts.iterations,
            initial_residual_norm: parts.initial_residual_norm,
            final_residual_norm: parts.final_residual_norm,
            scaled_residual_norm: parts.scaled_residual_norm,
            residuals: parts.residuals,
            constraint_violation: parts.constraint_violation,
        }
    }
}

impl Default for KinematicSolution {
    /**
     * Create an empty invalid-problem result for solver output storage.
     */
    fn default() -> Self {
        Self::invalid()
    }
}
