use boundless_math::{Scalar, Transform3, UnitQuaternion, Vector3};

use super::{KinematicTask, TaskWeights, orientation_residual, position_residual, require_output};
use crate::KinematicsError;
use crate::compiler::CompiledKinematics;
use crate::identity::FrameId;
use crate::runtime::{FrameReference, KinematicEvaluationContext};

/// Six position and shortest-rotation residuals of an attached frame in the world frame.
#[derive(Clone, Debug, PartialEq)]
pub struct PoseTask {
    target_frame: FrameId,
    target: Transform3,
    weights: TaskWeights,
}

impl PoseTask {
    /**
     * Target the world-frame pose of one attached frame.
     */
    pub fn new(target_frame: FrameId, target: Transform3) -> Self {
        Self {
            target_frame,
            target,
            weights: TaskWeights::pose(1e-6, 1e-8),
        }
    }

    /**
     * Replace the six residual scaling factors.
     */
    pub fn with_scaling(mut self, scaling: Vec<Scalar>) -> Result<Self, KinematicsError> {
        self.weights = self.weights.with_scaling(scaling)?;
        Ok(self)
    }

    /**
     * Replace the six absolute tolerances.
     */
    pub fn with_tolerance(mut self, tolerance: Vec<Scalar>) -> Result<Self, KinematicsError> {
        self.weights = self.weights.with_tolerance(tolerance)?;
        Ok(self)
    }
}

impl KinematicTask for PoseTask {
    /**
     * Return three translational and three rotational residuals.
     */
    fn dimension(&self) -> usize {
        6
    }

    /**
     * Require the target frame to resolve.
     */
    fn validate(&self, kinematics: &CompiledKinematics) -> Result<(), KinematicsError> {
        kinematics.frame(self.target_frame)?;
        Ok(())
    }

    /**
     * Evaluate the absolute frame pose with a shortest rotation vector.
     */
    fn evaluate(
        &self,
        context: &KinematicEvaluationContext<'_>,
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        require_output(output, 6)?;
        let transform = context.frame_transform(self.target_frame)?;
        output[..3].copy_from_slice(transform.translation().as_array());
        output[3..].copy_from_slice(transform.rotation().log()?.as_array());
        Ok(())
    }

    /**
     * Compute translational and shortest rotational residuals.
     */
    fn residual(&self, current: &[Scalar], output: &mut [Scalar]) -> Result<(), KinematicsError> {
        require_output(current, 6)?;
        require_output(output, 6)?;
        position_residual(&current[..3], self.target.translation(), &mut output[..3])?;
        let current_rotation =
            UnitQuaternion::exp(Vector3::from_array([current[3], current[4], current[5]])?)?;
        orientation_residual(current_rotation, self.target.rotation(), &mut output[3..])
    }

    /**
     * Borrow all six scaling factors.
     */
    fn residual_scaling(&self) -> &[Scalar] {
        self.weights.scaling()
    }

    /**
     * Borrow all six absolute tolerances.
     */
    fn residual_tolerance(&self) -> &[Scalar] {
        self.weights.tolerance()
    }
}

/// Six pose residuals of one frame relative to another moving frame.
#[derive(Clone, Debug, PartialEq)]
pub struct RelativePoseTask {
    reference: FrameId,
    target_frame: FrameId,
    target: Transform3,
    weights: TaskWeights,
}

impl RelativePoseTask {
    /**
     * Target the pose of `target_frame` expressed in `reference`.
     */
    pub fn new(reference: FrameId, target_frame: FrameId, target: Transform3) -> Self {
        Self {
            reference,
            target_frame,
            target,
            weights: TaskWeights::pose(1e-6, 1e-8),
        }
    }

    /**
     * Replace the six residual scaling factors.
     */
    pub fn with_scaling(mut self, scaling: Vec<Scalar>) -> Result<Self, KinematicsError> {
        self.weights = self.weights.with_scaling(scaling)?;
        Ok(self)
    }

    /**
     * Replace the six absolute tolerances.
     */
    pub fn with_tolerance(mut self, tolerance: Vec<Scalar>) -> Result<Self, KinematicsError> {
        self.weights = self.weights.with_tolerance(tolerance)?;
        Ok(self)
    }
}

impl KinematicTask for RelativePoseTask {
    /**
     * Return three translational and three rotational residuals.
     */
    fn dimension(&self) -> usize {
        6
    }

    /**
     * Require both frames to resolve.
     */
    fn validate(&self, kinematics: &CompiledKinematics) -> Result<(), KinematicsError> {
        kinematics.frame(self.reference)?;
        kinematics.frame(self.target_frame)?;
        Ok(())
    }

    /**
     * Evaluate the relative frame pose with a shortest rotation vector.
     */
    fn evaluate(
        &self,
        context: &KinematicEvaluationContext<'_>,
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        require_output(output, 6)?;
        let transform =
            context.relative_to(FrameReference::Frame(self.reference), self.target_frame)?;
        output[..3].copy_from_slice(transform.translation().as_array());
        output[3..].copy_from_slice(transform.rotation().log()?.as_array());
        Ok(())
    }

    /**
     * Compute translational and shortest rotational residuals.
     */
    fn residual(&self, current: &[Scalar], output: &mut [Scalar]) -> Result<(), KinematicsError> {
        require_output(current, 6)?;
        require_output(output, 6)?;
        position_residual(&current[..3], self.target.translation(), &mut output[..3])?;
        let current_rotation =
            UnitQuaternion::exp(Vector3::from_array([current[3], current[4], current[5]])?)?;
        orientation_residual(current_rotation, self.target.rotation(), &mut output[3..])
    }

    /**
     * Borrow all six scaling factors.
     */
    fn residual_scaling(&self) -> &[Scalar] {
        self.weights.scaling()
    }

    /**
     * Borrow all six absolute tolerances.
     */
    fn residual_tolerance(&self) -> &[Scalar] {
        self.weights.tolerance()
    }
}
