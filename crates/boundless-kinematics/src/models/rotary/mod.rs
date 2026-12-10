//! Shared XYZC configuration and the two reference topologies.

mod configuration;
mod head;
mod table;

pub use configuration::{
    CartesianXYZCHeadKind, CartesianXYZCTableKind, RotaryBuilder, RotaryConfiguration,
    RotationSense,
};
pub use head::CartesianXYZCHead;
pub use table::CartesianXYZCTable;

use boundless_math::Scalar;

use crate::KinematicsError;
use crate::compiler::CompiledKinematics;
use crate::graph::KinematicGraph;
use crate::identity::{ActuatorId, FrameId, JointId};
use crate::joints::JointCoordinate;
use crate::tasks::{CompositeTask, JointCoordinateTask, RelativePositionTask};

/// Typed joint handles shared by both XYZC topologies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RotaryJoints {
    pub x: JointId,
    pub y: JointId,
    pub z: JointId,
    pub c: JointId,
}

/// Typed frame handles shared by both XYZC topologies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RotaryFrames {
    pub workpiece: FrameId,
    pub tool_tcp: FrameId,
}

/// Typed actuator handles shared by both XYZC topologies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RotaryActuators {
    pub x: ActuatorId,
    pub y: ActuatorId,
    pub z: ActuatorId,
    pub c: ActuatorId,
}

/**
 * Construct the default relative-position plus unwrapped-C task without any
 * machine-specific residual mathematics.
 */
pub(crate) fn default_task(
    frames: RotaryFrames,
    joints: RotaryJoints,
    target_position: boundless_math::Vector3,
    target_c: Scalar,
) -> Result<CompositeTask, KinematicsError> {
    let position = RelativePositionTask::new(frames.workpiece, frames.tool_tcp, target_position);
    let coordinate = JointCoordinateTask::new(JointCoordinate::new(joints.c, 0), target_c)?;
    CompositeTask::new()
        .with_component(position)?
        .with_component(coordinate)
}

/**
 * Compile a reference model graph through the shared compiler.
 */
pub(crate) fn compile(graph: &KinematicGraph) -> Result<CompiledKinematics, KinematicsError> {
    graph.compile()
}
