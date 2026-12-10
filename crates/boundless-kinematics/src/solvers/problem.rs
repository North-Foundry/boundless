use std::sync::Arc;

use boundless_math::Scalar;

use super::SolverSettings;
use crate::KinematicsError;
use crate::compiler::CompiledKinematics;
use crate::runtime::KinematicConfiguration;
use crate::tasks::KinematicTask;

/// Policy for graph constraints in an inverse solve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConstraintPolicy {
    /// Constraints are not part of the inverse problem and may still be
    /// reported diagnostically after success.
    Ignored,
    /// Hard equality constraints are required. The initial damped least-squares
    /// solver rejects this policy when the model has constraints.
    Hard,
}

/// Solver-independent inverse problem: compiled model, task, seed, active
/// tangent coordinates, settings, and constraint policy.
#[derive(Clone)]
pub struct KinematicProblem {
    kinematics: CompiledKinematics,
    task: Arc<dyn KinematicTask>,
    seed: KinematicConfiguration,
    active_tangent_indices: Vec<usize>,
    settings: SolverSettings,
    constraint_policy: ConstraintPolicy,
}

impl KinematicProblem {
    /**
     * Build a problem from an owned task and seed configuration. Active
     * coordinates default to every tangent coordinate of actively controlled joints.
     */
    pub fn new<T: KinematicTask + 'static>(
        kinematics: CompiledKinematics,
        task: T,
        seed: KinematicConfiguration,
    ) -> Result<Self, KinematicsError> {
        Self::new_shared(kinematics, Arc::new(task), seed)
    }

    /**
     * Build a problem from a shared task implementation.
     */
    pub fn new_shared(
        kinematics: CompiledKinematics,
        task: Arc<dyn KinematicTask>,
        seed: KinematicConfiguration,
    ) -> Result<Self, KinematicsError> {
        let active_tangent_indices = kinematics.active_tangent_indices();
        let problem = Self {
            kinematics,
            task,
            seed,
            active_tangent_indices,
            settings: SolverSettings::default(),
            constraint_policy: ConstraintPolicy::Ignored,
        };
        problem.validate()?;
        Ok(problem)
    }

    /**
     * Replace the selected active tangent coordinates.
     */
    pub fn with_active_tangent_indices(
        mut self,
        indices: Vec<usize>,
    ) -> Result<Self, KinematicsError> {
        self.active_tangent_indices = indices;
        self.validate_active()?;
        Ok(self)
    }

    /**
     * Replace the task mapping while preserving the compiled model, seed and
     * active-coordinate selection.
     *
     * The task is validated against the compiled model. A prepared workspace
     * may be reused immediately when the task dimension and active layout are
     * unchanged; otherwise the next prepared solve reports an explicit
     * incompatibility and the workspace must be prepared again.
     */
    pub fn set_task_shared(&mut self, task: Arc<dyn KinematicTask>) -> Result<(), KinematicsError> {
        task.validate(&self.kinematics)?;
        self.validate_task_shape(task.as_ref())?;
        self.task = task;
        Ok(())
    }

    /**
     * Replace the task mapping from an owned implementation.
     */
    pub fn set_task<T: KinematicTask + 'static>(&mut self, task: T) -> Result<(), KinematicsError> {
        self.set_task_shared(Arc::new(task))
    }

    /**
     * Mutably borrow the task when no other shared handle exists.
     *
     * External tasks can update their targets through an implementation-defined
     * method. Structural changes are detected by the next prepared solve.
     */
    pub fn task_mut(&mut self) -> Option<&mut dyn KinematicTask> {
        Arc::get_mut(&mut self.task).map(|task| task as &mut dyn KinematicTask)
    }

    /**
     * Replace numerical solver settings.
     */
    pub fn with_settings(mut self, settings: SolverSettings) -> Result<Self, KinematicsError> {
        settings.validate()?;
        self.settings = settings;
        Ok(self)
    }

    /**
     * Replace the constraint policy.
     */
    pub const fn with_constraint_policy(mut self, policy: ConstraintPolicy) -> Self {
        self.constraint_policy = policy;
        self
    }

    /**
     * Borrow the compiled model.
     */
    pub const fn kinematics(&self) -> &CompiledKinematics {
        &self.kinematics
    }

    /**
     * Borrow the task mapping.
     */
    pub fn task(&self) -> &dyn KinematicTask {
        self.task.as_ref()
    }

    /**
     * Clone the shared task handle.
     */
    pub fn task_shared(&self) -> Arc<dyn KinematicTask> {
        Arc::clone(&self.task)
    }

    /**
     * Borrow the seed configuration.
     */
    pub const fn seed(&self) -> &KinematicConfiguration {
        &self.seed
    }

    /**
     * Replace the seed configuration while preserving the compiled model,
     * task and active-coordinate selection. Existing storage is reused by the
     * configuration clone.
     */
    pub fn set_seed(&mut self, seed: &KinematicConfiguration) -> Result<(), KinematicsError> {
        let expected = self.kinematics.model_identity();
        let actual = seed.model_identity();
        if expected != actual {
            return Err(KinematicsError::InvalidModelIdentity { expected, actual });
        }
        seed.validate()?;
        self.seed.clone_from(seed);
        Ok(())
    }

    /**
     * Borrow selected active tangent indices.
     */
    pub fn active_tangent_indices(&self) -> &[usize] {
        &self.active_tangent_indices
    }

    /**
     * Return numerical solver settings.
     */
    pub const fn settings(&self) -> SolverSettings {
        self.settings
    }

    /**
     * Return the constraint policy.
     */
    pub const fn constraint_policy(&self) -> ConstraintPolicy {
        self.constraint_policy
    }

    /**
     * Validate dimensions, task references, scaling, tolerances, and seed state.
     */
    pub fn validate(&self) -> Result<(), KinematicsError> {
        let expected = self.kinematics.model_identity();
        let actual = self.seed.model_identity();
        if expected != actual {
            return Err(KinematicsError::InvalidModelIdentity { expected, actual });
        }
        self.seed.validate()?;
        self.task.validate(&self.kinematics)?;
        self.validate_task_shape(self.task.as_ref())?;
        self.validate_active()?;
        self.settings.validate()
    }

    /**
     * Validate dynamic execution inputs without repeating static graph or
     * active-layout validation.
     *
     * This checks the seed manifold and limits, the task shape and weights, the
     * active-index range and the settings. Duplicate active coordinates are a
     * construction invariant validated by [`KinematicProblem::validate`].
     */
    pub fn validate_execution(&self) -> Result<(), KinematicsError> {
        let expected = self.kinematics.model_identity();
        let actual = self.seed.model_identity();
        if expected != actual {
            return Err(KinematicsError::InvalidModelIdentity { expected, actual });
        }
        self.seed.validate()?;
        self.validate_task_shape(self.task.as_ref())?;
        if self.active_tangent_indices.is_empty() {
            return Err(KinematicsError::InvalidSolverConfiguration {
                reason: "at least one active tangent coordinate is required".to_owned(),
            });
        }
        if self
            .active_tangent_indices
            .iter()
            .any(|index| *index >= self.kinematics.tangent_dimension())
        {
            return Err(KinematicsError::InvalidSolverConfiguration {
                reason: "active tangent index exceeds the compiled dimension".to_owned(),
            });
        }
        self.settings.validate()
    }

    /**
     * Require a positive task dimension and finite, consistent weights.
     */
    fn validate_task_shape(&self, task: &dyn KinematicTask) -> Result<(), KinematicsError> {
        if task.dimension() == 0 {
            return Err(KinematicsError::InvalidTask {
                reason: "task dimension must be positive".to_owned(),
            });
        }
        if task.residual_scaling().len() != task.dimension()
            || task.residual_tolerance().len() != task.dimension()
        {
            return Err(KinematicsError::InvalidTask {
                reason: "task scaling and tolerance must match the residual dimension".to_owned(),
            });
        }
        if task
            .residual_scaling()
            .iter()
            .any(|value| !value.is_finite() || *value <= 0.0)
            || task
                .residual_tolerance()
                .iter()
                .any(|value| !value.is_finite() || *value < 0.0)
        {
            return Err(KinematicsError::InvalidTask {
                reason: "task scaling must be positive and tolerances nonnegative".to_owned(),
            });
        }
        Ok(())
    }

    /**
     * Require nonempty, unique, in-range active tangent coordinates.
     */
    fn validate_active(&self) -> Result<(), KinematicsError> {
        if self.active_tangent_indices.is_empty() {
            return Err(KinematicsError::InvalidSolverConfiguration {
                reason: "at least one active tangent coordinate is required".to_owned(),
            });
        }
        for (position, index) in self.active_tangent_indices.iter().enumerate() {
            if *index >= self.kinematics.tangent_dimension() {
                return Err(KinematicsError::InvalidSolverConfiguration {
                    reason: "active tangent index exceeds the compiled dimension".to_owned(),
                });
            }
            if self.active_tangent_indices[..position].contains(index) {
                return Err(KinematicsError::InvalidSolverConfiguration {
                    reason: "active tangent indices must be unique".to_owned(),
                });
            }
        }
        Ok(())
    }
}

/**
 * Convert a scalar residual vector into its Euclidean norm.
 */
pub(crate) fn residual_norm(residual: &[Scalar]) -> Result<Scalar, KinematicsError> {
    let maximum = residual
        .iter()
        .map(|value| value.abs())
        .fold(0.0, Scalar::max);
    if maximum == 0.0 {
        return Ok(0.0);
    }
    let mut sum = 0.0;
    for value in residual {
        let scaled = value / maximum;
        sum = scaled.mul_add(scaled, sum);
    }
    let norm = maximum * sum.sqrt();
    if norm.is_finite() {
        Ok(norm)
    } else {
        Err(KinematicsError::NumericalFailure {
            reason: "residual norm overflowed".to_owned(),
        })
    }
}

/**
 * Compute the scaled least-squares objective from residuals and scales.
 */
pub(crate) fn scaled_objective(
    residual: &[Scalar],
    scaling: &[Scalar],
) -> Result<Scalar, KinematicsError> {
    let mut sum = 0.0;
    for (residual, scale) in residual.iter().zip(scaling) {
        let scaled = residual * scale;
        if !scaled.is_finite() {
            return Err(KinematicsError::NumericalFailure {
                reason: "scaled residual is not finite".to_owned(),
            });
        }
        sum = scaled.mul_add(scaled, sum);
    }
    if sum.is_finite() {
        Ok(sum)
    } else {
        Err(KinematicsError::NumericalFailure {
            reason: "scaled residual objective overflowed".to_owned(),
        })
    }
}
