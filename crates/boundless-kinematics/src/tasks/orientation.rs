use boundless_math::{Scalar, UnitQuaternion, Vector3};

use super::{KinematicTask, TaskWeights, orientation_residual, require_output};
use crate::KinematicsError;
use crate::compiler::CompiledKinematics;
use crate::identity::FrameId;
use crate::runtime::{FrameReference, KinematicEvaluationContext};

/// Three residuals of an attached frame orientation relative to the world frame.
#[derive(Clone, Debug, PartialEq)]
pub struct OrientationTask {
    target_frame: FrameId,
    target_rotation: UnitQuaternion,
    weights: TaskWeights,
}

impl OrientationTask {
    /**
     * Target one frame's absolute orientation using shortest rotational residuals.
     */
    pub fn new(target_frame: FrameId, target_rotation: UnitQuaternion) -> Self {
        Self {
            target_frame,
            target_rotation,
            weights: TaskWeights::uniform(3, 1e-8),
        }
    }

    /**
     * Replace the three residual scaling factors.
     */
    pub fn with_scaling(mut self, scaling: Vec<Scalar>) -> Result<Self, KinematicsError> {
        self.weights = self.weights.with_scaling(scaling)?;
        Ok(self)
    }

    /**
     * Replace the three absolute tolerances.
     */
    pub fn with_tolerance(mut self, tolerance: Vec<Scalar>) -> Result<Self, KinematicsError> {
        self.weights = self.weights.with_tolerance(tolerance)?;
        Ok(self)
    }

    /**
     * Return the target frame identity.
     */
    pub const fn target_frame(&self) -> FrameId {
        self.target_frame
    }
}

impl KinematicTask for OrientationTask {
    /**
     * Return three rotational residuals.
     */
    fn dimension(&self) -> usize {
        3
    }

    /**
     * Require the target frame to resolve.
     */
    fn validate(&self, kinematics: &CompiledKinematics) -> Result<(), KinematicsError> {
        kinematics.frame(self.target_frame)?;
        Ok(())
    }

    /**
     * Evaluate the absolute frame orientation.
     */
    fn evaluate(
        &self,
        context: &KinematicEvaluationContext<'_>,
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        require_output(output, 3)?;
        let transform = context.frame_transform(self.target_frame)?;
        output.copy_from_slice(transform.rotation().log()?.as_array());
        Ok(())
    }

    /**
     * Convert current quaternion components into a shortest rotational residual.
     */
    fn residual(&self, current: &[Scalar], output: &mut [Scalar]) -> Result<(), KinematicsError> {
        require_output(current, 3)?;
        let current_rotation =
            UnitQuaternion::exp(Vector3::from_array([current[0], current[1], current[2]])?)?;
        orientation_residual(current_rotation, self.target_rotation, output)
    }

    /**
     * Borrow the three scaling factors.
     */
    fn residual_scaling(&self) -> &[Scalar] {
        self.weights.scaling()
    }

    /**
     * Borrow the three absolute tolerances.
     */
    fn residual_tolerance(&self) -> &[Scalar] {
        self.weights.tolerance()
    }
}

/**
 * Three shortest rotational residuals of one frame relative to another moving frame.
 */
#[derive(Clone, Debug, PartialEq)]
pub struct RelativeOrientationTask {
    reference: FrameId,
    target_frame: FrameId,
    target_rotation: UnitQuaternion,
    weights: TaskWeights,
}

impl RelativeOrientationTask {
    /**
     * Target the orientation of `target_frame` expressed in `reference`.
     */
    pub fn new(reference: FrameId, target_frame: FrameId, target_rotation: UnitQuaternion) -> Self {
        Self {
            reference,
            target_frame,
            target_rotation,
            weights: TaskWeights::uniform(3, 1e-8),
        }
    }

    /**
     * Replace the three residual scaling factors.
     */
    pub fn with_scaling(mut self, scaling: Vec<Scalar>) -> Result<Self, KinematicsError> {
        self.weights = self.weights.with_scaling(scaling)?;
        Ok(self)
    }

    /**
     * Replace the three absolute tolerances.
     */
    pub fn with_tolerance(mut self, tolerance: Vec<Scalar>) -> Result<Self, KinematicsError> {
        self.weights = self.weights.with_tolerance(tolerance)?;
        Ok(self)
    }
}

impl KinematicTask for RelativeOrientationTask {
    /**
     * Return three rotational residuals.
     */
    fn dimension(&self) -> usize {
        3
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
     * Evaluate the relative frame orientation.
     */
    fn evaluate(
        &self,
        context: &KinematicEvaluationContext<'_>,
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        require_output(output, 3)?;
        let transform =
            context.relative_to(FrameReference::Frame(self.reference), self.target_frame)?;
        output.copy_from_slice(transform.rotation().log()?.as_array());
        Ok(())
    }

    /**
     * Convert current quaternion components into a shortest rotational residual.
     */
    fn residual(&self, current: &[Scalar], output: &mut [Scalar]) -> Result<(), KinematicsError> {
        require_output(current, 3)?;
        let current_rotation =
            UnitQuaternion::exp(Vector3::from_array([current[0], current[1], current[2]])?)?;
        orientation_residual(current_rotation, self.target_rotation, output)
    }

    /**
     * Borrow the three scaling factors.
     */
    fn residual_scaling(&self) -> &[Scalar] {
        self.weights.scaling()
    }

    /**
     * Borrow the three absolute tolerances.
     */
    fn residual_tolerance(&self) -> &[Scalar] {
        self.weights.tolerance()
    }
}
