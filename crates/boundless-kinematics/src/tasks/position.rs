use boundless_math::{Scalar, Vector3};

use super::{KinematicTask, TaskWeights, evaluate_position, position_residual};
use crate::KinematicsError;
use crate::compiler::CompiledKinematics;
use crate::identity::FrameId;
use crate::runtime::{FrameReference, KinematicEvaluationContext};

/// Three position residuals of an attached frame relative to the world frame.
#[derive(Clone, Debug, PartialEq)]
pub struct PositionTask {
    target_frame: FrameId,
    target: Vector3,
    weights: TaskWeights,
}

impl PositionTask {
    /**
     * Target the world-frame origin position of one frame.
     */
    pub fn new(target_frame: FrameId, target: Vector3) -> Self {
        Self {
            target_frame,
            target,
            weights: TaskWeights::uniform(3, 1e-6),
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

impl KinematicTask for PositionTask {
    /**
     * Return three position residuals.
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
     * Evaluate the absolute target-frame position.
     */
    fn evaluate(
        &self,
        context: &KinematicEvaluationContext<'_>,
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        evaluate_position(context, FrameReference::World, self.target_frame, output)
    }

    /**
     * Subtract the stored target position.
     */
    fn residual(&self, current: &[Scalar], output: &mut [Scalar]) -> Result<(), KinematicsError> {
        position_residual(current, self.target, output)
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

/// Three position residuals of one frame relative to another moving frame.
#[derive(Clone, Debug, PartialEq)]
pub struct RelativePositionTask {
    reference: FrameId,
    target_frame: FrameId,
    target: Vector3,
    weights: TaskWeights,
}

impl RelativePositionTask {
    /**
     * Target the position of `target_frame` expressed in `reference`.
     */
    pub fn new(reference: FrameId, target_frame: FrameId, target: Vector3) -> Self {
        Self {
            reference,
            target_frame,
            target,
            weights: TaskWeights::uniform(3, 1e-6),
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
     * Return the reference frame identity.
     */
    pub const fn reference(&self) -> FrameId {
        self.reference
    }

    /**
     * Return the target frame identity.
     */
    pub const fn target_frame(&self) -> FrameId {
        self.target_frame
    }
}

impl KinematicTask for RelativePositionTask {
    /**
     * Return three position residuals.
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
     * Evaluate the relative position.
     */
    fn evaluate(
        &self,
        context: &KinematicEvaluationContext<'_>,
        output: &mut [Scalar],
    ) -> Result<(), KinematicsError> {
        evaluate_position(
            context,
            FrameReference::Frame(self.reference),
            self.target_frame,
            output,
        )
    }

    /**
     * Subtract the stored target position.
     */
    fn residual(&self, current: &[Scalar], output: &mut [Scalar]) -> Result<(), KinematicsError> {
        position_residual(current, self.target, output)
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
