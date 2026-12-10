use boundless_math::{DenseMatrix, Scalar};

use crate::KinematicsError;
use crate::compiler::CompiledKinematics;
use crate::joints::TangentKind;
use crate::runtime::{KinematicConfiguration, KinematicRuntime};
use crate::tasks::KinematicTask;

/// Positive finite-difference steps for linear and angular tangent coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FiniteDifferenceSteps {
    /// Step for length-like coordinates, in their length unit.
    pub linear: Scalar,
    /// Step for angle-like coordinates, in radians.
    pub angular: Scalar,
}

impl FiniteDifferenceSteps {
    /**
     * Return the default 1e-6 linear and 1e-8 angular steps.
     */
    pub const fn defaults() -> Self {
        Self {
            linear: 1e-6,
            angular: 1e-8,
        }
    }

    /**
     * Reject non-finite or nonpositive steps.
     */
    pub fn validate(&self) -> Result<(), KinematicsError> {
        if !self.linear.is_finite()
            || !self.angular.is_finite()
            || self.linear <= 0.0
            || self.angular <= 0.0
        {
            return Err(KinematicsError::InvalidSolverConfiguration {
                reason: "finite-difference steps must be finite and positive".to_owned(),
            });
        }
        Ok(())
    }

    /**
     * Return the step for one tangent classification.
     */
    pub const fn for_kind(&self, kind: TangentKind) -> Scalar {
        match kind {
            TangentKind::Linear => self.linear,
            TangentKind::Angular => self.angular,
        }
    }
}

/// Reusable configurations, runtimes, and residual buffers for numerical differentiation.
pub struct JacobianWorkspace {
    kinematics: CompiledKinematics,
    residual_dimension: usize,
    plus: KinematicConfiguration,
    minus: KinematicConfiguration,
    base_runtime: KinematicRuntime,
    plus_runtime: KinematicRuntime,
    minus_runtime: KinematicRuntime,
    base_task: Vec<Scalar>,
    base_residual: Vec<Scalar>,
    plus_task: Vec<Scalar>,
    plus_residual: Vec<Scalar>,
    minus_task: Vec<Scalar>,
    minus_residual: Vec<Scalar>,
    increments: Vec<Scalar>,
}

impl JacobianWorkspace {
    /**
     * Allocate reusable differentiation storage for a compiled model and
     * residual dimension.
     */
    pub fn new(
        kinematics: CompiledKinematics,
        residual_dimension: usize,
    ) -> Result<Self, KinematicsError> {
        let neutral = kinematics.neutral_configuration()?;
        Ok(Self {
            plus: neutral.clone(),
            minus: neutral,
            base_runtime: kinematics.create_runtime()?,
            plus_runtime: kinematics.create_runtime()?,
            minus_runtime: kinematics.create_runtime()?,
            base_task: vec![0.0; residual_dimension],
            base_residual: vec![0.0; residual_dimension],
            plus_task: vec![0.0; residual_dimension],
            plus_residual: vec![0.0; residual_dimension],
            minus_task: vec![0.0; residual_dimension],
            minus_residual: vec![0.0; residual_dimension],
            increments: vec![0.0; kinematics.tangent_dimension()],
            kinematics,
            residual_dimension,
        })
    }

    /**
     * Resize buffers when a different task dimension is requested. Reuses
     * capacities where possible and never runs during per-coordinate steps.
     */
    fn ensure(
        &mut self,
        kinematics: &CompiledKinematics,
        residual_dimension: usize,
    ) -> Result<(), KinematicsError> {
        let expected = self.kinematics.model_identity();
        let actual = kinematics.model_identity();
        if expected != actual {
            return Err(KinematicsError::InvalidModelIdentity { expected, actual });
        }
        if self.residual_dimension != residual_dimension {
            self.base_task.resize(residual_dimension, 0.0);
            self.base_residual.resize(residual_dimension, 0.0);
            self.plus_task.resize(residual_dimension, 0.0);
            self.plus_residual.resize(residual_dimension, 0.0);
            self.minus_task.resize(residual_dimension, 0.0);
            self.minus_residual.resize(residual_dimension, 0.0);
            self.residual_dimension = residual_dimension;
        }
        Ok(())
    }
}

/**
 * Evaluate the residual Jacobian with central differences and one-sided
 * fallbacks at joint limits. The output is residual-by-active-coordinate.
 */
pub fn numerical_jacobian(
    kinematics: &CompiledKinematics,
    task: &dyn KinematicTask,
    configuration: &KinematicConfiguration,
    active: &[usize],
    steps: FiniteDifferenceSteps,
    workspace: &mut JacobianWorkspace,
    output: &mut DenseMatrix,
) -> Result<(), KinematicsError> {
    steps.validate()?;
    if task.dimension() == 0 {
        return Err(KinematicsError::InvalidTask {
            reason: "task dimension must be positive".to_owned(),
        });
    }
    if output.rows() != task.dimension() || output.columns() != active.len() {
        return Err(KinematicsError::DimensionMismatch {
            expected: task.dimension() * active.len(),
            actual: output.rows() * output.columns(),
        });
    }
    workspace.ensure(kinematics, task.dimension())?;
    workspace.base_runtime.evaluate(configuration)?;
    {
        let context = workspace.base_runtime.context(configuration)?;
        task.evaluate(&context, &mut workspace.base_task)?;
    }
    task.residual(&workspace.base_task, &mut workspace.base_residual)?;
    output.values_mut().fill(0.0);
    for (column, tangent_index) in active.iter().copied().enumerate() {
        if tangent_index >= kinematics.tangent_dimension() {
            return Err(KinematicsError::InvalidSolverConfiguration {
                reason: "active tangent index exceeds the compiled dimension".to_owned(),
            });
        }
        let Some(kind) = kinematics.tangent_kind(tangent_index) else {
            return Err(KinematicsError::InvalidSolverConfiguration {
                reason: "active tangent index has no classification".to_owned(),
            });
        };
        let step = steps.for_kind(kind);
        workspace.increments.fill(0.0);
        workspace.increments[tangent_index] = step;
        workspace.plus.prepare_evaluation_copy(configuration)?;
        let plus_valid = configuration
            .integrate_into(&workspace.increments, &mut workspace.plus)
            .is_ok();
        let plus_evaluated = plus_valid
            && workspace.plus_runtime.evaluate(&workspace.plus).is_ok()
            && evaluate_residual(
                &workspace.plus_runtime,
                task,
                &workspace.plus,
                &mut workspace.plus_task,
                &mut workspace.plus_residual,
            )
            .is_ok();

        workspace.increments[tangent_index] = -step;
        workspace.minus.prepare_evaluation_copy(configuration)?;
        let minus_valid = configuration
            .integrate_into(&workspace.increments, &mut workspace.minus)
            .is_ok();
        let minus_evaluated = minus_valid
            && workspace.minus_runtime.evaluate(&workspace.minus).is_ok()
            && evaluate_residual(
                &workspace.minus_runtime,
                task,
                &workspace.minus,
                &mut workspace.minus_task,
                &mut workspace.minus_residual,
            )
            .is_ok();

        if plus_evaluated && minus_evaluated {
            for row in 0..task.dimension() {
                let value =
                    (workspace.plus_residual[row] - workspace.minus_residual[row]) / (2.0 * step);
                if !value.is_finite() {
                    return Err(KinematicsError::NumericalFailure {
                        reason: "central finite difference overflowed".to_owned(),
                    });
                }
                output.set(row, column, value)?;
            }
        } else if plus_evaluated {
            for row in 0..task.dimension() {
                let value = (workspace.plus_residual[row] - workspace.base_residual[row]) / step;
                if !value.is_finite() {
                    return Err(KinematicsError::NumericalFailure {
                        reason: "forward finite difference overflowed".to_owned(),
                    });
                }
                output.set(row, column, value)?;
            }
        } else if minus_evaluated {
            for row in 0..task.dimension() {
                let value = (workspace.base_residual[row] - workspace.minus_residual[row]) / step;
                if !value.is_finite() {
                    return Err(KinematicsError::NumericalFailure {
                        reason: "backward finite difference overflowed".to_owned(),
                    });
                }
                output.set(row, column, value)?;
            }
        } else {
            return Err(KinematicsError::NumericalFailure {
                reason: format!(
                    "no valid finite-difference perturbation for tangent coordinate {tangent_index}"
                ),
            });
        }
    }
    Ok(())
}

/**
 * Evaluate a task's current coordinates and residual into preallocated buffers.
 */
fn evaluate_residual(
    runtime: &KinematicRuntime,
    task: &dyn KinematicTask,
    configuration: &KinematicConfiguration,
    task_buffer: &mut [Scalar],
    residual_buffer: &mut [Scalar],
) -> Result<(), KinematicsError> {
    let context = runtime.context(configuration)?;
    task.evaluate(&context, task_buffer)?;
    task.residual(task_buffer, residual_buffer)
}
