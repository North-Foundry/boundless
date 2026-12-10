//! Forward evaluation, configuration storage, and frame transformations.

mod configuration;
mod context;
mod frames;

use boundless_math::{Scalar, Transform3};

pub use configuration::KinematicConfiguration;
pub use context::KinematicEvaluationContext;
pub use frames::FrameReference;

use crate::KinematicsError;
use crate::compiler::CompiledKinematics;
use crate::identity::{FrameId, LinkId};

/**
 * One independent forward-evaluation workspace sharing an immutable compiled
 * model. A failed evaluation invalidates the previous result explicitly.
 */
pub struct KinematicRuntime {
    kinematics: CompiledKinematics,
    link_transforms: Vec<Transform3>,
    frame_transforms: Vec<Transform3>,
    candidate_link_transforms: Vec<Transform3>,
    candidate_frame_transforms: Vec<Transform3>,
    evaluated: bool,
}

impl KinematicRuntime {
    /**
     * Allocate transform storage for one compiled model.
     */
    pub(crate) fn new(kinematics: CompiledKinematics) -> Result<Self, KinematicsError> {
        let link_count = kinematics.link_count();
        let frame_count = kinematics.frame_count();
        Ok(Self {
            kinematics,
            link_transforms: vec![Transform3::identity(); link_count],
            frame_transforms: vec![Transform3::identity(); frame_count],
            candidate_link_transforms: vec![Transform3::identity(); link_count],
            candidate_frame_transforms: vec![Transform3::identity(); frame_count],
            evaluated: false,
        })
    }

    /**
     * Borrow the compiled model.
     */
    pub const fn kinematics(&self) -> &CompiledKinematics {
        &self.kinematics
    }

    /**
     * Report whether the workspace currently holds a successful evaluation.
     */
    pub const fn evaluated(&self) -> bool {
        self.evaluated
    }

    /**
     * Evaluate every link and frame transactionally. Successful evaluation does
     * not allocate. Any error invalidates the workspace.
     */
    pub fn evaluate(
        &mut self,
        configuration: &KinematicConfiguration,
    ) -> Result<(), KinematicsError> {
        self.evaluated = false;
        let expected = self.kinematics.model_identity();
        let actual = configuration.model_identity();
        if expected != actual {
            return Err(KinematicsError::InvalidModelIdentity { expected, actual });
        }
        configuration.validate()?;
        for &joint_index in self.kinematics.traversal() {
            let joint = &self.kinematics.joints()[joint_index];
            let coordinates = &configuration.coordinates()[joint.position_range()];
            let variable = joint.model().transform(coordinates)?;
            let parent = self.candidate_link_transforms[joint.parent_link_index()];
            let child = parent.compose(&joint.placement())?.compose(&variable)?;
            self.candidate_link_transforms[joint.child_link_index()] = child;
        }
        for (index, frame) in self.kinematics.frames().iter().enumerate() {
            self.candidate_frame_transforms[index] =
                self.candidate_link_transforms[frame.link_index()].compose(&frame.placement())?;
        }
        self.link_transforms
            .copy_from_slice(&self.candidate_link_transforms);
        self.frame_transforms
            .copy_from_slice(&self.candidate_frame_transforms);
        self.evaluated = true;
        Ok(())
    }

    /**
     * Return an absolute frame transform from the last successful evaluation.
     */
    pub fn frame_transform(&self, frame: FrameId) -> Result<Transform3, KinematicsError> {
        if !self.evaluated {
            return Err(KinematicsError::UnevaluatedRuntime);
        }
        let frame = self.kinematics.frame(frame)?;
        self.frame_transforms
            .get(frame.id().index())
            .copied()
            .ok_or(KinematicsError::InvalidFrameReference)
    }

    /**
     * Return an absolute link transform from the last successful evaluation.
     */
    pub fn link_transform(&self, link: LinkId) -> Result<Transform3, KinematicsError> {
        if !self.evaluated {
            return Err(KinematicsError::UnevaluatedRuntime);
        }
        let expected = self.kinematics.model_identity();
        let actual = link.model();
        if expected != actual {
            return Err(KinematicsError::InvalidModelIdentity { expected, actual });
        }
        self.link_transforms
            .get(link.index())
            .copied()
            .ok_or(KinematicsError::InvalidLinkReference)
    }

    /**
     * Return `T_reference_target` for two arbitrary moving frames.
     */
    pub fn relative_transform(
        &self,
        reference: FrameId,
        target: FrameId,
    ) -> Result<Transform3, KinematicsError> {
        let reference = self.frame_transform(reference)?;
        let target = self.frame_transform(target)?;
        Ok(reference.inverse()?.compose(&target)?)
    }

    /**
     * Re-evaluate the configuration for consistency and evaluate every graph
     * constraint into preallocated residual storage.
     */
    pub fn evaluate_constraints_into(
        &mut self,
        configuration: &KinematicConfiguration,
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        self.evaluate(configuration)?;
        if output.len() != self.kinematics.constraint_dimension() {
            return Err(KinematicsError::DimensionMismatch {
                expected: self.kinematics.constraint_dimension(),
                actual: output.len(),
            });
        }
        let context = KinematicEvaluationContext::new(&self.kinematics, self, configuration);
        let mut offset = 0usize;
        for constraint in self.kinematics.constraints() {
            let end = offset + constraint.dimension();
            constraint
                .constraint()
                .evaluate(&context, &mut output[offset..end])?;
            offset = end;
        }
        if output.iter().any(|value| !value.is_finite()) {
            return Err(KinematicsError::NumericalFailure {
                reason: "constraint evaluation produced non-finite residuals".to_owned(),
            });
        }
        Ok(())
    }

    /**
     * Allocate and return every constraint residual for one configuration.
     */
    pub fn constraint_values(
        &mut self,
        configuration: &KinematicConfiguration,
    ) -> Result<Vec<Scalar>, KinematicsError> {
        let mut output = vec![0.0; self.kinematics.constraint_dimension()];
        self.evaluate_constraints_into(configuration, &mut output)?;
        Ok(output)
    }

    /**
     * Evaluate one task's current coordinates and residual at a configuration
     * into preallocated buffers. This is the public building block for external
     * inverse-solver implementations.
     */
    pub fn evaluate_task_into(
        &mut self,
        task: &dyn crate::tasks::KinematicTask,
        configuration: &KinematicConfiguration,
        task_values: &mut [Scalar],
        residual: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        self.evaluate(configuration)?;
        {
            let context = self.context(configuration)?;
            task.evaluate(&context, task_values)?;
        }
        task.residual(task_values, residual)
    }

    /**
     * Evaluate a task's optional analytical Jacobian after evaluating the
     * configuration. Returns `Ok(false)` when the task has no analytical form.
     * This is the public counterpart used by external solver implementations.
     */
    pub fn evaluate_analytic_jacobian_into(
        &mut self,
        task: &dyn crate::tasks::KinematicTask,
        configuration: &KinematicConfiguration,
        output: &mut boundless_math::DenseMatrix,
    ) -> Result<bool, KinematicsError> {
        self.evaluate(configuration)?;
        let context = self.context(configuration)?;
        task.analytic_jacobian(&context, output, 0)
    }

    /**
     * Report whether every constraint residual is within an absolute tolerance.
     */
    pub fn constraints_satisfied(
        &mut self,
        configuration: &KinematicConfiguration,
        tolerance: Scalar,
    ) -> Result<bool, KinematicsError> {
        if !tolerance.is_finite() || tolerance < 0.0 {
            return Err(KinematicsError::InvalidSolverConfiguration {
                reason: "constraint tolerance must be finite and nonnegative".to_owned(),
            });
        }
        let residuals = self.constraint_values(configuration)?;
        Ok(residuals.iter().all(|residual| residual.abs() <= tolerance))
    }

    /**
     * Build an evaluation context after this workspace has been evaluated.
     */
    pub(crate) fn context<'a>(
        &'a self,
        configuration: &'a KinematicConfiguration,
    ) -> Result<KinematicEvaluationContext<'a>, KinematicsError> {
        if !self.evaluated {
            return Err(KinematicsError::UnevaluatedRuntime);
        }
        Ok(KinematicEvaluationContext::new(
            &self.kinematics,
            self,
            configuration,
        ))
    }
}
