use boundless_math::{Scalar, Transform3};

use super::{FrameReference, KinematicConfiguration, KinematicRuntime};
use crate::KinematicsError;
use crate::compiler::CompiledKinematics;
use crate::identity::{FrameId, JointId};

/// Read-only view of one evaluated configuration, used by tasks and constraints.
/// The runtime and configuration are guaranteed consistent by construction.
pub struct KinematicEvaluationContext<'a> {
    kinematics: &'a CompiledKinematics,
    runtime: &'a KinematicRuntime,
    configuration: &'a KinematicConfiguration,
}

impl<'a> KinematicEvaluationContext<'a> {
    /**
     * Create a context for an already evaluated runtime and matching configuration.
     */
    pub(crate) fn new(
        kinematics: &'a CompiledKinematics,
        runtime: &'a KinematicRuntime,
        configuration: &'a KinematicConfiguration,
    ) -> Self {
        Self {
            kinematics,
            runtime,
            configuration,
        }
    }

    /**
     * Borrow the compiled model.
     */
    pub const fn kinematics(&self) -> &CompiledKinematics {
        self.kinematics
    }

    /**
     * Borrow the evaluated configuration.
     */
    pub const fn configuration(&self) -> &KinematicConfiguration {
        self.configuration
    }

    /**
     * Return one frame's absolute world transform.
     */
    pub fn frame_transform(&self, frame: FrameId) -> Result<Transform3, KinematicsError> {
        self.runtime.frame_transform(frame)
    }

    /**
     * Resolve a world or attached reference to its world transform.
     */
    pub fn reference_transform(
        &self,
        reference: FrameReference,
    ) -> Result<Transform3, KinematicsError> {
        reference.world_transform(self)
    }

    /**
     * Return `T_reference_target` for two attached frames.
     */
    pub fn relative_transform(
        &self,
        reference: FrameId,
        target: FrameId,
    ) -> Result<Transform3, KinematicsError> {
        self.runtime.relative_transform(reference, target)
    }

    /**
     * Return `T_reference_target` for a world or attached reference.
     */
    pub fn relative_to(
        &self,
        reference: FrameReference,
        target: FrameId,
    ) -> Result<Transform3, KinematicsError> {
        let reference = self.reference_transform(reference)?;
        Ok(reference
            .inverse()?
            .compose(&self.frame_transform(target)?)?)
    }

    /**
     * Borrow one joint's position coordinates.
     */
    pub fn joint_coordinates(&self, joint: JointId) -> Result<&[Scalar], KinematicsError> {
        self.configuration.joint_coordinates(joint)
    }

    /**
     * Read one scalar joint position coordinate.
     */
    pub fn joint_coordinate(
        &self,
        joint: JointId,
        coordinate: usize,
    ) -> Result<Scalar, KinematicsError> {
        self.joint_coordinates(joint)?
            .get(coordinate)
            .copied()
            .ok_or_else(|| KinematicsError::InvalidTask {
                reason: "joint coordinate index is outside the position dimension".to_owned(),
            })
    }
}
