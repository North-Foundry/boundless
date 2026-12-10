use boundless_math::{
    LeastSquaresDiagnostics, LeastSquaresSolver, MathError, NormalEquationsCholesky, Scalar,
};

use super::problem::{residual_norm, scaled_objective};
use super::{
    ConstraintPolicy, KinematicDiagnostics, KinematicProblem, KinematicSolution, KinematicSolver,
    SolutionOutcome, SolutionStatus, SolverWorkspace,
};
use crate::KinematicsError;
use crate::jacobian::numerical_jacobian;

/// Bounded damped least-squares inverse solver over a replaceable mathematical
/// least-squares implementation.
///
/// The kinematic layer evaluates residuals and Jacobians, applies residual and
/// tangent-coordinate scaling, constructs the augmented damped problem
/// `[J; lambda*I] * delta = [-r; 0]`, integrates candidates, enforces joint
/// limits and performs bounded backtracking. The mathematical solver receives
/// only the dense matrix and right-hand side and knows nothing about
/// mechanics.
///
/// The default mathematical implementation is
/// [`NormalEquationsCholesky`], preserving the behavior of the original inverse
/// solver. Construct another implementation with
/// [`DampedLeastSquares::with_linear_solver`] or
/// [`DampedLeastSquares::from_linear_solver`].
#[derive(Clone, Copy, Debug, Default)]
pub struct DampedLeastSquares<S = NormalEquationsCholesky> {
    linear_solver: S,
}

impl DampedLeastSquares<NormalEquationsCholesky> {
    /**
     * Create a stateless damped least-squares solver with the historical
     * normal-equations Cholesky implementation.
     */
    pub const fn new() -> Self {
        Self {
            linear_solver: NormalEquationsCholesky::new(),
        }
    }
}

impl<S> DampedLeastSquares<S> {
    /**
     * Create a damped least-squares solver over one mathematical solver.
     */
    pub const fn from_linear_solver(linear_solver: S) -> Self {
        Self { linear_solver }
    }

    /**
     * Replace the mathematical solver.
     */
    pub fn with_linear_solver<T>(self, linear_solver: T) -> DampedLeastSquares<T> {
        DampedLeastSquares { linear_solver }
    }
}

impl<S: LeastSquaresSolver> DampedLeastSquares<S> {
    /**
     * Borrow the configured mathematical solver.
     */
    pub const fn linear_solver(&self) -> &S {
        &self.linear_solver
    }
}

impl<S: LeastSquaresSolver> KinematicSolver for DampedLeastSquares<S> {
    /**
     * Prepare reusable storage and solve one problem using bounded damped
     * least squares.
     *
     * This convenience path performs preparation before execution and is not
     * allocation-free. Use [`KinematicSolver::prepare`] followed by repeated
     * [`KinematicSolver::solve_into`] calls for prepared execution.
     */
    fn solve(
        &self,
        problem: &KinematicProblem,
        workspace: &mut SolverWorkspace,
        output: &mut KinematicSolution,
    ) -> Result<(), KinematicsError> {
        if let Err(error) = self.prepare(problem, workspace, output) {
            if matches!(error, KinematicsError::JointLimitViolation { .. }) {
                output.mark_invalid(SolutionStatus::JointLimitFailure);
            } else {
                output.mark_invalid(SolutionStatus::InvalidProblem);
            }
            return Err(error);
        }
        self.solve_into(problem, workspace, output)
    }

    /**
     * Prepare kinematic, mathematical and output storage for repeated solves.
     */
    fn prepare(
        &self,
        problem: &KinematicProblem,
        workspace: &mut SolverWorkspace,
        output: &mut KinematicSolution,
    ) -> Result<(), KinematicsError> {
        workspace.prepare(problem)?;
        workspace.prepare_least_squares(&self.linear_solver)?;
        output.prepare(problem)?;
        if problem.constraint_policy() == ConstraintPolicy::Hard
            && problem.kinematics().constraint_dimension() > 0
        {
            return Err(KinematicsError::UnsupportedConstraint {
                reason:
                    "the damped least-squares solver does not enforce hard equality constraints"
                        .to_owned(),
            });
        }
        Ok(())
    }

    /**
     * Execute one allocation-free solve using prepared storage.
     */
    fn solve_into(
        &self,
        problem: &KinematicProblem,
        workspace: &mut SolverWorkspace,
        output: &mut KinematicSolution,
    ) -> Result<(), KinematicsError> {
        if let Err(error) = workspace.require_prepared(problem) {
            output.mark_invalid(SolutionStatus::InvalidProblem);
            return Err(error);
        }
        if !output.is_prepared_for(problem) {
            output.mark_invalid(SolutionStatus::InvalidProblem);
            return Err(KinematicsError::InvalidSolverConfiguration {
                reason: "solver output storage is not prepared for this problem shape".to_owned(),
            });
        }
        let rows = match workspace
            .residual_dimension
            .checked_add(workspace.active_dimension)
        {
            Some(rows) => rows,
            None => {
                output.mark_invalid(SolutionStatus::InvalidProblem);
                return Err(KinematicsError::InvalidSolverConfiguration {
                    reason: "augmented least-squares dimensions overflowed".to_owned(),
                });
            }
        };
        let requirements = match self
            .linear_solver
            .workspace_requirements(rows, workspace.active_dimension)
        {
            Ok(requirements) => requirements,
            Err(error) => {
                output.mark_invalid(SolutionStatus::InvalidProblem);
                return Err(error.into());
            }
        };
        let available = workspace.linear_workspace.requirements();
        if available.scalars() < requirements.scalars()
            || available.indices() < requirements.indices()
        {
            output.mark_invalid(SolutionStatus::InvalidProblem);
            return Err(KinematicsError::InvalidSolverConfiguration {
                reason: "prepared mathematical workspace is insufficient for the configured solver"
                    .to_owned(),
            });
        }
        if let Err(error) = problem.validate_execution() {
            output.mark_invalid(SolutionStatus::InvalidProblem);
            return Err(error);
        }
        if problem.constraint_policy() == ConstraintPolicy::Hard
            && problem.kinematics().constraint_dimension() > 0
        {
            output.mark_invalid(SolutionStatus::InvalidProblem);
            return Err(KinematicsError::UnsupportedConstraint {
                reason:
                    "the damped least-squares solver does not enforce hard equality constraints"
                        .to_owned(),
            });
        }
        let settings = problem.settings();
        if let Err(error) = evaluate_current(problem, workspace) {
            output.mark_invalid(SolutionStatus::NumericalFailure);
            return Err(error);
        }
        let initial_norm = match residual_norm(&workspace.residual) {
            Ok(norm) => norm,
            Err(error) => {
                output.mark_invalid(SolutionStatus::NumericalFailure);
                return Err(error);
            }
        };
        let mut iterations = 0usize;
        let mut mathematical_diagnostics = KinematicDiagnostics {
            mathematical_converged: true,
            ..KinematicDiagnostics::default()
        };
        loop {
            if tolerances_met(problem.task(), &workspace.residual) {
                return match succeed(
                    problem,
                    workspace,
                    output,
                    iterations,
                    initial_norm,
                    &mathematical_diagnostics,
                ) {
                    Ok(()) => Ok(()),
                    Err(error) => {
                        output.mark_invalid_with_diagnostics(
                            SolutionStatus::NumericalFailure,
                            mathematical_diagnostics,
                        );
                        Err(error)
                    }
                };
            }
            if iterations >= settings.max_iterations {
                let residual = match residual_norm(&workspace.residual) {
                    Ok(residual) => residual,
                    Err(error) => {
                        output.mark_invalid_with_diagnostics(
                            SolutionStatus::NumericalFailure,
                            mathematical_diagnostics,
                        );
                        return Err(error);
                    }
                };
                fail_with_residual(
                    output,
                    workspace,
                    problem,
                    FailureContext {
                        status: SolutionStatus::IterationLimit,
                        iterations,
                        initial_norm,
                        final_norm: residual,
                        diagnostics: &mathematical_diagnostics,
                    },
                );
                return Err(KinematicsError::SolverIterationLimit {
                    iterations,
                    residual,
                });
            }
            iterations += 1;
            if let Err(error) = compute_jacobian(problem, workspace) {
                output.mark_invalid_with_diagnostics(
                    SolutionStatus::NumericalFailure,
                    mathematical_diagnostics,
                );
                return Err(error);
            }
            let step_diagnostics = match solve_damped_step(problem, workspace, &self.linear_solver)
            {
                Ok(diagnostics) => diagnostics,
                Err(error) => {
                    output.mark_invalid_with_diagnostics(
                        SolutionStatus::NumericalFailure,
                        mathematical_diagnostics,
                    );
                    return Err(error);
                }
            };
            record_mathematical(&mut mathematical_diagnostics, step_diagnostics);
            let objective =
                match scaled_objective(&workspace.residual, problem.task().residual_scaling()) {
                    Ok(objective) => objective,
                    Err(error) => {
                        output.mark_invalid_with_diagnostics(
                            SolutionStatus::NumericalFailure,
                            mathematical_diagnostics,
                        );
                        return Err(error);
                    }
                };
            let mut alpha = 1.0;
            let mut accepted = false;
            let mut evaluated = false;
            let mut last_failure = None;
            for _attempt in 0..=settings.max_backtracking_steps {
                workspace.step.fill(0.0);
                for (column, tangent_index) in
                    problem.active_tangent_indices().iter().copied().enumerate()
                {
                    workspace.step[tangent_index] = alpha * workspace.delta[column];
                }
                if let Err(error) = workspace
                    .candidate
                    .prepare_evaluation_copy(&workspace.current)
                {
                    output.mark_invalid_with_diagnostics(
                        SolutionStatus::NumericalFailure,
                        mathematical_diagnostics,
                    );
                    return Err(error);
                }
                if let Err(error) = workspace
                    .current
                    .integrate_into(&workspace.step, &mut workspace.candidate)
                {
                    last_failure = Some(error);
                    mathematical_diagnostics.backtracking_steps = mathematical_diagnostics
                        .backtracking_steps
                        .saturating_add(1);
                    alpha *= 0.5;
                    continue;
                }
                mathematical_diagnostics.candidate_evaluations = mathematical_diagnostics
                    .candidate_evaluations
                    .saturating_add(1);
                if let Err(error) = evaluate_candidate(problem, workspace) {
                    last_failure = Some(error);
                    mathematical_diagnostics.backtracking_steps = mathematical_diagnostics
                        .backtracking_steps
                        .saturating_add(1);
                    alpha *= 0.5;
                    continue;
                }
                evaluated = true;
                let candidate_objective = match scaled_objective(
                    &workspace.candidate_residual,
                    problem.task().residual_scaling(),
                ) {
                    Ok(objective) => objective,
                    Err(error) => {
                        last_failure = Some(error);
                        mathematical_diagnostics.backtracking_steps = mathematical_diagnostics
                            .backtracking_steps
                            .saturating_add(1);
                        alpha *= 0.5;
                        continue;
                    }
                };
                if candidate_objective < objective {
                    std::mem::swap(&mut workspace.current, &mut workspace.candidate);
                    std::mem::swap(
                        &mut workspace.current_runtime,
                        &mut workspace.candidate_runtime,
                    );
                    std::mem::swap(&mut workspace.residual, &mut workspace.candidate_residual);
                    accepted = true;
                    break;
                }
                mathematical_diagnostics.backtracking_steps = mathematical_diagnostics
                    .backtracking_steps
                    .saturating_add(1);
                alpha *= 0.5;
            }
            if !accepted {
                if !evaluated && let Some(error) = last_failure {
                    let status = match error {
                        KinematicsError::JointLimitViolation { .. } => {
                            SolutionStatus::JointLimitFailure
                        }
                        _ => SolutionStatus::NumericalFailure,
                    };
                    output.mark_invalid_with_diagnostics(status, mathematical_diagnostics);
                    return Err(error);
                }
                let residual = match residual_norm(&workspace.residual) {
                    Ok(residual) => residual,
                    Err(error) => {
                        output.mark_invalid_with_diagnostics(
                            SolutionStatus::NumericalFailure,
                            mathematical_diagnostics,
                        );
                        return Err(error);
                    }
                };
                fail_with_residual(
                    output,
                    workspace,
                    problem,
                    FailureContext {
                        status: SolutionStatus::Stalled,
                        iterations,
                        initial_norm,
                        final_norm: residual,
                        diagnostics: &mathematical_diagnostics,
                    },
                );
                return Err(KinematicsError::SolverStalled {
                    iteration: iterations,
                    residual,
                });
            }
        }
    }
}

/**
 * Evaluate the current configuration, task coordinates, and residuals.
 */
fn evaluate_current(
    problem: &KinematicProblem,
    workspace: &mut SolverWorkspace,
) -> Result<(), KinematicsError> {
    workspace.current_runtime.evaluate(&workspace.current)?;
    {
        let context = workspace.current_runtime.context(&workspace.current)?;
        problem.task().evaluate(&context, &mut workspace.task)?;
    }
    problem
        .task()
        .residual(&workspace.task, &mut workspace.residual)
}

/**
 * Evaluate the candidate configuration, task coordinates, and residuals.
 */
fn evaluate_candidate(
    problem: &KinematicProblem,
    workspace: &mut SolverWorkspace,
) -> Result<(), KinematicsError> {
    workspace.candidate_runtime.evaluate(&workspace.candidate)?;
    {
        let context = workspace.candidate_runtime.context(&workspace.candidate)?;
        problem
            .task()
            .evaluate(&context, &mut workspace.candidate_task)?;
    }
    problem
        .task()
        .residual(&workspace.candidate_task, &mut workspace.candidate_residual)
}

/**
 * Compute the residual Jacobian analytically when the task provides one, or
 * numerically otherwise.
 */
fn compute_jacobian(
    problem: &KinematicProblem,
    workspace: &mut SolverWorkspace,
) -> Result<(), KinematicsError> {
    let SolverWorkspace {
        current,
        current_runtime,
        jacobian,
        full_jacobian,
        jacobian_workspace,
        ..
    } = workspace;
    let analytic = {
        let context = current_runtime.context(current)?;
        full_jacobian.values_mut().fill(0.0);
        problem
            .task()
            .analytic_jacobian(&context, full_jacobian, 0)?
    };
    if analytic {
        for row in 0..problem.task().dimension() {
            for (column, tangent_index) in
                problem.active_tangent_indices().iter().copied().enumerate()
            {
                let value = full_jacobian.value(row, tangent_index).ok_or_else(|| {
                    KinematicsError::NumericalFailure {
                        reason: "analytical Jacobian omitted a selected column".to_owned(),
                    }
                })?;
                jacobian.set(row, column, value)?;
            }
        }
        Ok(())
    } else {
        numerical_jacobian(
            problem.kinematics(),
            problem.task(),
            current,
            problem.active_tangent_indices(),
            problem.settings().finite_difference,
            jacobian_workspace,
            jacobian,
        )
    }
}

/**
 * Construct the scaled augmented least-squares problem and solve it with the
 * configured mathematical implementation.
 */
fn solve_damped_step<S: LeastSquaresSolver + ?Sized>(
    problem: &KinematicProblem,
    workspace: &mut SolverWorkspace,
    linear_solver: &S,
) -> Result<LeastSquaresDiagnostics, KinematicsError> {
    let SolverWorkspace {
        residual,
        scaled_residual,
        jacobian,
        scaled_jacobian,
        linear_matrix,
        linear_rhs,
        linear_workspace,
        delta,
        ..
    } = workspace;
    let scaling = problem.task().residual_scaling();
    let active = problem.active_tangent_indices().len();
    scaled_jacobian.values_mut().fill(0.0);
    for (row, ((scaled_value, residual_value), &scale)) in scaled_residual
        .iter_mut()
        .zip(residual.iter())
        .zip(scaling.iter())
        .enumerate()
    {
        *scaled_value = residual_value * scale;
        if !scaled_value.is_finite() {
            return Err(KinematicsError::NumericalFailure {
                reason: "scaled residual is not finite".to_owned(),
            });
        }
        for column in 0..active {
            let tangent_index = problem.active_tangent_indices()[column];
            let tangent_scale = match problem.kinematics().tangent_kind(tangent_index) {
                Some(crate::joints::TangentKind::Linear) => problem.settings().linear_tangent_scale,
                Some(crate::joints::TangentKind::Angular) => {
                    problem.settings().angular_tangent_scale
                }
                None => {
                    return Err(KinematicsError::InvalidSolverConfiguration {
                        reason: "active tangent coordinate has no classification".to_owned(),
                    });
                }
            };
            let value =
                jacobian
                    .value(row, column)
                    .ok_or_else(|| KinematicsError::NumericalFailure {
                        reason: "Jacobian entry is missing".to_owned(),
                    })?
                    * scale
                    * tangent_scale;
            scaled_jacobian.set(row, column, value)?;
        }
    }
    let residual_dimension = scaled_residual.len();
    if linear_matrix.rows() != residual_dimension + active
        || linear_matrix.columns() != active
        || linear_rhs.len() != residual_dimension + active
    {
        return Err(KinematicsError::InvalidSolverConfiguration {
            reason: "augmented least-squares workspace was not prepared".to_owned(),
        });
    }
    linear_matrix.values_mut().fill(0.0);
    for row in 0..residual_dimension {
        for column in 0..active {
            linear_matrix.set(
                row,
                column,
                scaled_jacobian.value(row, column).ok_or_else(|| {
                    KinematicsError::NumericalFailure {
                        reason: "scaled Jacobian entry is missing".to_owned(),
                    }
                })?,
            )?;
        }
        linear_rhs[row] = -scaled_residual[row];
    }
    let damping = problem.settings().damping;
    for (index, rhs_value) in linear_rhs[residual_dimension..].iter_mut().enumerate() {
        *rhs_value = 0.0;
        linear_matrix.set(residual_dimension + index, index, damping)?;
    }
    let diagnostics = linear_solver.solve(linear_matrix, linear_rhs, delta, linear_workspace)?;
    validate_mathematical_diagnostics(&diagnostics)?;
    if !diagnostics.converged {
        return Err(match diagnostics.iterations {
            Some(iterations) => {
                KinematicsError::Math(MathError::SolverDidNotConverge { iterations })
            }
            None => KinematicsError::NumericalFailure {
                reason: "external mathematical solver reported non-convergence".to_owned(),
            },
        });
    }
    for (column, tangent_index) in problem.active_tangent_indices().iter().copied().enumerate() {
        let kind = problem
            .kinematics()
            .tangent_kind(tangent_index)
            .ok_or_else(|| KinematicsError::InvalidSolverConfiguration {
                reason: "active tangent coordinate has no classification".to_owned(),
            })?;
        let limit = match kind {
            crate::joints::TangentKind::Linear => problem.settings().max_linear_step,
            crate::joints::TangentKind::Angular => problem.settings().max_angular_step,
        };
        if !delta[column].is_finite() {
            return Err(KinematicsError::NumericalFailure {
                reason: "damped least-squares step is not finite".to_owned(),
            });
        }
        let tangent_scale = match kind {
            crate::joints::TangentKind::Linear => problem.settings().linear_tangent_scale,
            crate::joints::TangentKind::Angular => problem.settings().angular_tangent_scale,
        };
        delta[column] *= tangent_scale;
        if !delta[column].is_finite() {
            return Err(KinematicsError::NumericalFailure {
                reason: "scaled damped least-squares step is not finite".to_owned(),
            });
        }
        delta[column] = delta[column].clamp(-limit, limit);
    }
    Ok(diagnostics)
}

/**
 * Check every unscaled residual against its absolute tolerance.
 */
fn tolerances_met(task: &dyn crate::tasks::KinematicTask, residual: &[Scalar]) -> bool {
    residual
        .iter()
        .zip(task.residual_tolerance())
        .all(|(residual, tolerance)| residual.abs() <= *tolerance)
}

/**
 * Build and publish a converged solution in prepared output storage.
 */
fn succeed(
    problem: &KinematicProblem,
    workspace: &mut SolverWorkspace,
    output: &mut KinematicSolution,
    iterations: usize,
    initial_norm: Scalar,
    diagnostics: &KinematicDiagnostics,
) -> Result<(), KinematicsError> {
    let final_norm = residual_norm(&workspace.residual)?;
    let scaled_norm =
        scaled_objective(&workspace.residual, problem.task().residual_scaling())?.sqrt();
    let constraint_violation = if problem.kinematics().constraint_dimension() > 0 {
        workspace
            .current_runtime
            .evaluate_constraints_into(&workspace.current, &mut workspace.constraint_residual)?;
        Some(
            workspace
                .constraint_residual
                .iter()
                .fold(0.0 as Scalar, |maximum, residual| {
                    maximum.max(residual.abs())
                }),
        )
    } else {
        None
    };
    output.publish(
        SolutionOutcome {
            status: SolutionStatus::Converged,
            iterations,
            initial_residual_norm: initial_norm,
            final_residual_norm: final_norm,
            scaled_residual_norm: scaled_norm,
            residuals: &workspace.residual,
            constraint_violation,
            diagnostics: *diagnostics,
        },
        Some(&workspace.current),
    );
    Ok(())
}

/// Failure data published with residual diagnostics.
struct FailureContext<'a> {
    status: SolutionStatus,
    iterations: usize,
    initial_norm: Scalar,
    final_norm: Scalar,
    diagnostics: &'a KinematicDiagnostics,
}

/**
 * Write a failure result with the current residuals.
 */
fn fail_with_residual(
    output: &mut KinematicSolution,
    workspace: &SolverWorkspace,
    problem: &KinematicProblem,
    context: FailureContext<'_>,
) {
    let scaled_norm = scaled_objective(&workspace.residual, problem.task().residual_scaling())
        .map(Scalar::sqrt)
        .unwrap_or(Scalar::NAN);
    output.publish(
        SolutionOutcome {
            status: context.status,
            iterations: context.iterations,
            initial_residual_norm: context.initial_norm,
            final_residual_norm: context.final_norm,
            scaled_residual_norm: scaled_norm,
            residuals: &workspace.residual,
            constraint_violation: None,
            diagnostics: *context.diagnostics,
        },
        None,
    );
}

/**
 * Record one mathematical solve in the aggregate diagnostic counters.
 */
fn record_mathematical(summary: &mut KinematicDiagnostics, diagnostics: LeastSquaresDiagnostics) {
    summary.mathematical_solves = summary.mathematical_solves.saturating_add(1);
    if let Some(iterations) = diagnostics.iterations {
        summary.total_mathematical_iterations = summary
            .total_mathematical_iterations
            .saturating_add(iterations);
        summary.maximum_mathematical_iterations =
            summary.maximum_mathematical_iterations.max(iterations);
    }
    if diagnostics.converged {
        summary.augmented_system = Some(diagnostics);
    } else {
        summary.mathematical_converged = false;
    }
}

/**
 * Reject invalid mandatory or optional mathematical diagnostics returned by an
 * external solver.
 */
fn validate_mathematical_diagnostics(
    diagnostics: &LeastSquaresDiagnostics,
) -> Result<(), KinematicsError> {
    if !diagnostics.residual_norm.is_finite() {
        return Err(KinematicsError::Math(MathError::NonFiniteResult));
    }
    for value in [
        diagnostics.largest_singular_value,
        diagnostics.smallest_retained_singular_value,
        diagnostics.rank_threshold,
        diagnostics.condition_number,
    ]
    .into_iter()
    .flatten()
    {
        if !value.is_finite() || value < 0.0 {
            return Err(KinematicsError::Math(MathError::NonFiniteResult));
        }
    }
    Ok(())
}
