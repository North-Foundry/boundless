use boundless_math::{LeastSquaresDiagnostics, Scalar};

use super::KinematicProblem;
use crate::KinematicsError;
use crate::runtime::KinematicConfiguration;

/// Optional analysis of the undamped Jacobian.
///
/// The current inverse solver reports only the augmented system by default.
/// These fields are the extension point for callers that explicitly request a
/// separate Jacobian rank or conditioning analysis. A Jacobian diagnostic must
/// never be inferred from the damped augmented system.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct JacobianDiagnostics {
    /// Numerical rank of the undamped Jacobian when analysed.
    pub estimated_rank: Option<usize>,
    /// Condition number of the undamped Jacobian when analysed.
    pub condition_number: Option<Scalar>,
    /// Whether the analysis used the physically scaled Jacobian.
    pub scaled: bool,
}

/// Mathematical observations associated with one inverse solve.
///
/// `augmented_system` describes the damped matrix `[J; lambda*I]`, whose rank
/// and condition number can differ from those of the undamped Jacobian. The
/// counters aggregate the mathematical solves performed during the last
/// inverse solve. No dynamic history is retained.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct KinematicDiagnostics {
    /// Latest successful mathematical solve of the augmented system.
    pub augmented_system: Option<LeastSquaresDiagnostics>,
    /// Optional separate undamped Jacobian analysis.
    pub jacobian: Option<JacobianDiagnostics>,
    /// Number of mathematical solves attempted during the inverse solve.
    pub mathematical_solves: usize,
    /// Total mathematical iterations or sweeps reported by those solves.
    pub total_mathematical_iterations: usize,
    /// Largest mathematical iteration or sweep count in one solve.
    pub maximum_mathematical_iterations: usize,
    /// Whether every attempted mathematical solve reported convergence.
    pub mathematical_converged: bool,
    /// Number of step reductions attempted during bounded backtracking.
    pub backtracking_steps: usize,
    /// Number of candidate configurations evaluated during backtracking.
    pub candidate_evaluations: usize,
}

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

/// Reusable record describing one completed publication attempt.
#[derive(Clone, Copy, Debug)]
pub(crate) struct SolutionOutcome<'a> {
    pub status: SolutionStatus,
    pub iterations: usize,
    pub initial_residual_norm: Scalar,
    pub final_residual_norm: Scalar,
    pub scaled_residual_norm: Scalar,
    pub residuals: &'a [Scalar],
    pub constraint_violation: Option<Scalar>,
    pub diagnostics: KinematicDiagnostics,
}

/// Solver output and diagnostics, including the configuration only on success.
#[derive(Clone, Debug)]
pub struct KinematicSolution {
    status: SolutionStatus,
    configuration: Option<KinematicConfiguration>,
    configuration_valid: bool,
    iterations: usize,
    initial_residual_norm: Scalar,
    final_residual_norm: Scalar,
    scaled_residual_norm: Scalar,
    residuals: Vec<Scalar>,
    constraint_violation: Option<Scalar>,
    diagnostics: KinematicDiagnostics,
}

impl KinematicSolution {
    /**
     * Construct an empty invalid-problem result.
     */
    pub fn invalid() -> Self {
        Self {
            status: SolutionStatus::InvalidProblem,
            configuration: None,
            configuration_valid: false,
            iterations: 0,
            initial_residual_norm: 0.0,
            final_residual_norm: 0.0,
            scaled_residual_norm: 0.0,
            residuals: Vec::new(),
            constraint_violation: None,
            diagnostics: KinematicDiagnostics::default(),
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
        self.configuration_valid
            .then_some(self.configuration.as_ref())
            .flatten()
    }

    /**
     * Take the final configuration when the solve converged.
     */
    pub fn into_configuration(self) -> Option<KinematicConfiguration> {
        self.configuration_valid
            .then_some(self.configuration)
            .flatten()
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
     * Borrow mathematical diagnostics from the last inverse solve.
     */
    pub const fn diagnostics(&self) -> &KinematicDiagnostics {
        &self.diagnostics
    }

    /**
     * Replace the solution fields from one completed solve.
     */
    pub fn from_parts(parts: KinematicSolutionParts) -> Self {
        let configuration_valid = parts.configuration.is_some();
        Self {
            status: parts.status,
            configuration: parts.configuration,
            configuration_valid,
            iterations: parts.iterations,
            initial_residual_norm: parts.initial_residual_norm,
            final_residual_norm: parts.final_residual_norm,
            scaled_residual_norm: parts.scaled_residual_norm,
            residuals: parts.residuals,
            constraint_violation: parts.constraint_violation,
            diagnostics: KinematicDiagnostics::default(),
        }
    }

    /**
     * Prepare reusable output storage for one problem.
     *
     * Configuration and residual storage are allocated or grown here, never in
     * prepared execution. An output bound to a different compiled model is
     * rejected instead of being silently reallocated.
     */
    pub fn prepare(&mut self, problem: &KinematicProblem) -> Result<(), KinematicsError> {
        let expected = problem.kinematics().model_identity();
        match &mut self.configuration {
            Some(configuration) => {
                let actual = configuration.model_identity();
                if actual != expected {
                    return Err(KinematicsError::InvalidModelIdentity { expected, actual });
                }
                if configuration.dimension() != problem.kinematics().position_dimension() {
                    return Err(KinematicsError::DimensionMismatch {
                        expected: problem.kinematics().position_dimension(),
                        actual: configuration.dimension(),
                    });
                }
            }
            None => {
                self.configuration = Some(problem.seed().clone());
            }
        }
        self.residuals.resize(problem.task().dimension(), 0.0);
        self.status = SolutionStatus::InvalidProblem;
        self.configuration_valid = false;
        self.iterations = 0;
        self.initial_residual_norm = 0.0;
        self.final_residual_norm = 0.0;
        self.scaled_residual_norm = 0.0;
        self.constraint_violation = None;
        self.diagnostics = KinematicDiagnostics::default();
        Ok(())
    }

    /**
     * Report whether output storage is prepared for one problem shape.
     */
    pub fn is_prepared_for(&self, problem: &KinematicProblem) -> bool {
        self.configuration.as_ref().is_some_and(|configuration| {
            configuration.model_identity() == problem.kinematics().model_identity()
                && configuration.dimension() == problem.kinematics().position_dimension()
                && self.residuals.len() == problem.task().dimension()
        })
    }

    /**
     * Mark an invalid result while retaining prepared storage.
     */
    pub(crate) fn mark_invalid(&mut self, status: SolutionStatus) {
        self.status = status;
        self.configuration_valid = false;
        self.iterations = 0;
        self.initial_residual_norm = Scalar::NAN;
        self.final_residual_norm = Scalar::NAN;
        self.scaled_residual_norm = Scalar::NAN;
        self.residuals.clear();
        self.constraint_violation = None;
        self.diagnostics = KinematicDiagnostics::default();
    }

    /**
     * Mark an invalid result while retaining mathematical observations from
     * earlier successful iterations.
     */
    pub(crate) fn mark_invalid_with_diagnostics(
        &mut self,
        status: SolutionStatus,
        diagnostics: KinematicDiagnostics,
    ) {
        self.mark_invalid(status);
        self.diagnostics = diagnostics;
    }

    /**
     * Publish one completed outcome into prepared storage.
     *
     * A successful configuration is copied into the retained configuration
     * buffer. A failure clears the validity flag without dropping that buffer,
     * so stale coordinates are never exposed as a new success.
     */
    pub(crate) fn publish(
        &mut self,
        outcome: SolutionOutcome<'_>,
        configuration: Option<&KinematicConfiguration>,
    ) {
        match configuration {
            Some(configuration) => {
                match &mut self.configuration {
                    Some(storage) => storage.clone_from(configuration),
                    None => self.configuration = Some(configuration.clone()),
                }
                self.configuration_valid = true;
            }
            None => self.configuration_valid = false,
        }
        self.status = outcome.status;
        self.iterations = outcome.iterations;
        self.initial_residual_norm = outcome.initial_residual_norm;
        self.final_residual_norm = outcome.final_residual_norm;
        self.scaled_residual_norm = outcome.scaled_residual_norm;
        self.residuals.clear();
        self.residuals.extend_from_slice(outcome.residuals);
        self.constraint_violation = outcome.constraint_violation;
        self.diagnostics = outcome.diagnostics;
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
