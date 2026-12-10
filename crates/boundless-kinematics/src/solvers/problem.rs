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
        if self.task.dimension() == 0 {
            return Err(KinematicsError::InvalidTask {
                reason: "task dimension must be positive".to_owned(),
            });
        }
        if self.task.residual_scaling().len() != self.task.dimension()
            || self.task.residual_tolerance().len() != self.task.dimension()
        {
            return Err(KinematicsError::InvalidTask {
                reason: "task scaling and tolerance must match the residual dimension".to_owned(),
            });
        }
        if self
            .task
            .residual_scaling()
            .iter()
            .any(|value| !value.is_finite() || *value <= 0.0)
            || self
                .task
                .residual_tolerance()
                .iter()
                .any(|value| !value.is_finite() || *value < 0.0)
        {
            return Err(KinematicsError::InvalidTask {
                reason: "task scaling must be positive and tolerances nonnegative".to_owned(),
            });
        }
        self.validate_active()?;
        self.settings.validate()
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
        let mut seen = vec![false; self.kinematics.tangent_dimension()];
        for index in &self.active_tangent_indices {
            if *index >= seen.len() {
                return Err(KinematicsError::InvalidSolverConfiguration {
                    reason: "active tangent index exceeds the compiled dimension".to_owned(),
                });
            }
            if std::mem::replace(&mut seen[*index], true) {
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
