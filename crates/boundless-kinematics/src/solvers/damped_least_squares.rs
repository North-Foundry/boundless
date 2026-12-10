use boundless_math::{LeastSquaresSolver, NormalEquationsCholesky, Scalar};

use super::problem::{residual_norm, scaled_objective};
use super::{
    ConstraintPolicy, KinematicProblem, KinematicSolution, KinematicSolutionParts, KinematicSolver,
    SolutionStatus, SolverWorkspace,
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
     * Solve a prepared problem using bounded damped least squares.
     */
    fn solve(
        &self,
        problem: &KinematicProblem,
        workspace: &mut SolverWorkspace,
        output: &mut KinematicSolution,
    ) -> Result<(), KinematicsError> {
        *output = KinematicSolution::invalid();
        if let Err(error) = workspace.prepare(problem) {
            if matches!(error, KinematicsError::JointLimitViolation { .. }) {
                fail_status(output, SolutionStatus::JointLimitFailure);
            } else {
                fail_invalid(output);
            }
            return Err(error);
        }
        if let Err(error) = workspace.prepare_least_squares(&self.linear_solver) {
            fail_invalid(output);
            return Err(error);
        }
        if problem.constraint_policy() == ConstraintPolicy::Hard
            && problem.kinematics().constraint_dimension() > 0
        {
            fail_invalid(output);
            return Err(KinematicsError::UnsupportedConstraint {
                reason:
                    "the damped least-squares solver does not enforce hard equality constraints"
                        .to_owned(),
            });
        }
        let settings = problem.settings();
        if let Err(error) = evaluate_current(problem, workspace) {
            fail_status(output, SolutionStatus::NumericalFailure);
            return Err(error);
        }
        let initial_norm = match residual_norm(&workspace.residual) {
            Ok(norm) => norm,
            Err(error) => {
                fail_status(output, SolutionStatus::NumericalFailure);
                return Err(error);
            }
        };
        let mut iterations = 0usize;
        loop {
            if tolerances_met(problem.task(), &workspace.residual) {
                return succeed(problem, workspace, output, iterations, initial_norm);
            }
            if iterations >= settings.max_iterations {
                let residual = match residual_norm(&workspace.residual) {
                    Ok(residual) => residual,
                    Err(error) => {
                        fail_status(output, SolutionStatus::NumericalFailure);
                        return Err(error);
                    }
                };
                fail_with_residual(
                    output,
                    workspace,
                    problem,
                    SolutionStatus::IterationLimit,
                    iterations,
                    initial_norm,
                    residual,
                );
                return Err(KinematicsError::SolverIterationLimit {
                    iterations,
                    residual,
                });
            }
            iterations += 1;
            if let Err(error) = compute_jacobian(problem, workspace) {
                fail_status(output, SolutionStatus::NumericalFailure);
                return Err(error);
            }
            if let Err(error) = solve_damped_step(problem, workspace, &self.linear_solver) {
                fail_status(output, SolutionStatus::NumericalFailure);
                return Err(error);
            }
            let objective =
                match scaled_objective(&workspace.residual, problem.task().residual_scaling()) {
                    Ok(objective) => objective,
                    Err(error) => {
                        fail_status(output, SolutionStatus::NumericalFailure);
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
                workspace
                    .candidate
                    .prepare_evaluation_copy(&workspace.current)?;
                if let Err(error) = workspace
                    .current
                    .integrate_into(&workspace.step, &mut workspace.candidate)
                {
                    last_failure = Some(error);
                    alpha *= 0.5;
                    continue;
                }
                if let Err(error) = evaluate_candidate(problem, workspace) {
                    last_failure = Some(error);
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
                    fail_status(output, status);
                    return Err(error);
                }
                let residual = match residual_norm(&workspace.residual) {
                    Ok(residual) => residual,
                    Err(error) => {
                        fail_status(output, SolutionStatus::NumericalFailure);
                        return Err(error);
                    }
                };
                fail_with_residual(
                    output,
                    workspace,
                    problem,
                    SolutionStatus::Stalled,
                    iterations,
                    initial_norm,
                    residual,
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
                let value = full_jacobian.value(row, tangent_index).ok_or(
                    KinematicsError::NumericalFailure {
                        reason: "analytical Jacobian omitted a selected column".to_owned(),
                    },
                )?;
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
) -> Result<(), KinematicsError> {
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
            let value = jacobian
                .value(row, column)
                .ok_or(KinematicsError::NumericalFailure {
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
                scaled_jacobian
                    .value(row, column)
                    .ok_or(KinematicsError::NumericalFailure {
                        reason: "scaled Jacobian entry is missing".to_owned(),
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
    linear_solver.solve(linear_matrix, linear_rhs, delta, linear_workspace)?;
    for (column, tangent_index) in problem.active_tangent_indices().iter().copied().enumerate() {
        let kind = problem.kinematics().tangent_kind(tangent_index).ok_or(
            KinematicsError::InvalidSolverConfiguration {
                reason: "active tangent coordinate has no classification".to_owned(),
            },
        )?;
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
        delta[column] = delta[column].clamp(-limit, limit);
    }
    Ok(())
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
 * Build a converged solution with a cloned final configuration.
 */
fn succeed(
    problem: &KinematicProblem,
    workspace: &mut SolverWorkspace,
    output: &mut KinematicSolution,
    iterations: usize,
    initial_norm: Scalar,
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
    *output = KinematicSolution::from_parts(KinematicSolutionParts {
        status: SolutionStatus::Converged,
        configuration: Some(workspace.current.clone()),
        iterations,
        initial_residual_norm: initial_norm,
        final_residual_norm: final_norm,
        scaled_residual_norm: scaled_norm,
        residuals: workspace.residual.clone(),
        constraint_violation,
    });
    Ok(())
}

/**
 * Write a failure result with the current residuals.
 */
fn fail_with_residual(
    output: &mut KinematicSolution,
    workspace: &SolverWorkspace,
    problem: &KinematicProblem,
    status: SolutionStatus,
    iterations: usize,
    initial_norm: Scalar,
    final_norm: Scalar,
) {
    let scaled_norm = scaled_objective(&workspace.residual, problem.task().residual_scaling())
        .map(Scalar::sqrt)
        .unwrap_or(Scalar::NAN);
    *output = KinematicSolution::from_parts(KinematicSolutionParts {
        status,
        configuration: None,
        iterations,
        initial_residual_norm: initial_norm,
        final_residual_norm: final_norm,
        scaled_residual_norm: scaled_norm,
        residuals: workspace.residual.clone(),
        constraint_violation: None,
    });
}

/**
 * Mark the output as an invalid problem without fabricating residual data.
 */
fn fail_invalid(output: &mut KinematicSolution) {
    *output = KinematicSolution::invalid();
}

/**
 * Mark the output with a failure classification.
 */
fn fail_status(output: &mut KinematicSolution, status: SolutionStatus) {
    *output = KinematicSolution::invalid();
    *output = KinematicSolution::from_parts(KinematicSolutionParts {
        status,
        configuration: None,
        iterations: 0,
        initial_residual_norm: Scalar::NAN,
        final_residual_norm: Scalar::NAN,
        scaled_residual_norm: Scalar::NAN,
        residuals: Vec::new(),
        constraint_violation: None,
    });
}
