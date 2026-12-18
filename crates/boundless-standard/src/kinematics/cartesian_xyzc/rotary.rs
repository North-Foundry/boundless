//! Joint, frame, and actuator handles shared by the XYZC models.

use boundless_kinematics::identity::{ActuatorId, FrameId, JointId};
use boundless_kinematics::joints::JointCoordinate;
use boundless_kinematics::tasks::{CompositeTask, JointCoordinateTask, RelativePositionTask};
use boundless_kinematics::{KinematicsError, Scalar};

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
 * Add an unwrapped rotary joint target, in radians, to a tool position task.
 */
pub(super) fn task_with_c(
    position: RelativePositionTask,
    c_joint: JointId,
    target_c: Scalar,
) -> Result<CompositeTask, KinematicsError> {
    let coordinate = JointCoordinateTask::new(JointCoordinate::new(c_joint, 0), target_c)?;
    CompositeTask::new()
        .with_component(position)?
        .with_component(coordinate)
}
