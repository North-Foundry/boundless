use boundless_math::{Scalar, Vector3};

use super::configuration::RotaryBuilder;
use super::{
    CartesianXYZCHeadKind, RotaryActuators, RotaryConfiguration, RotaryFrames, RotaryJoints,
    compile, default_task,
};
use crate::KinematicsError;
use crate::actuators::Actuator;
use crate::compiler::CompiledKinematics;
use crate::graph::{JointControl, KinematicGraph, KinematicGraphBuilder};
use crate::identity::ActuatorId;
use crate::joints::{PrismaticJoint, RevoluteJoint};
use crate::tasks::CompositeTask;

/// An XYZC configuration with the rotary C axis on the tool head.
#[derive(Clone)]
pub struct CartesianXYZCHead {
    graph: KinematicGraph,
    joints: RotaryJoints,
    frames: RotaryFrames,
    actuators: RotaryActuators,
}

impl CartesianXYZCHead {
    /**
     * Create a builder for the rotary-head topology.
     */
    pub fn builder() -> RotaryBuilder<CartesianXYZCHeadKind> {
        RotaryBuilder::new()
    }

    /**
     * Borrow the constructed mechanical graph.
     */
    pub const fn graph(&self) -> &KinematicGraph {
        &self.graph
    }

    /**
     * Compile the graph through the shared generic compiler.
     */
    pub fn compile(&self) -> Result<CompiledKinematics, KinematicsError> {
        compile(&self.graph)
    }

    /**
     * Return typed joint handles.
     */
    pub const fn joints(&self) -> RotaryJoints {
        self.joints
    }

    /**
     * Return typed frame handles.
     */
    pub const fn frames(&self) -> RotaryFrames {
        self.frames
    }

    /**
     * Return typed actuator handles.
     */
    pub const fn actuators(&self) -> RotaryActuators {
        self.actuators
    }

    /**
     * Build the default relative-position plus unwrapped-C task.
     */
    pub fn task(
        &self,
        target_position: Vector3,
        target_c: Scalar,
    ) -> Result<CompositeTask, KinematicsError> {
        default_task(self.frames, self.joints, target_position, target_c)
    }

    /**
     * Borrow one typed actuator descriptor.
     */
    pub fn actuator(&self, actuator: ActuatorId) -> Result<&Actuator, KinematicsError> {
        self.graph.actuator(actuator)
    }
}

/**
 * Construct the rotary-head graph from shared XYZC configuration.
 */
pub(crate) fn build(
    configuration: RotaryConfiguration,
) -> Result<CartesianXYZCHead, KinematicsError> {
    let mut builder = KinematicGraphBuilder::new();
    let base = builder.add_link("xyzc-base")?;
    let x_carriage = builder.add_link("xyzc-x-carriage")?;
    let y_carriage = builder.add_link("xyzc-y-carriage")?;
    let z_carriage = builder.add_link("xyzc-z-carriage")?;
    let head = builder.add_link("xyzc-tool-head")?;
    let x = builder.add_joint_with_limits(
        base,
        x_carriage,
        configuration.x_placement,
        PrismaticJoint::new(configuration.x_direction)?,
        configuration.x_limits.clone(),
        JointControl::Active,
    )?;
    let y = builder.add_joint_with_limits(
        x_carriage,
        y_carriage,
        configuration.y_placement,
        PrismaticJoint::new(configuration.y_direction)?,
        configuration.y_limits.clone(),
        JointControl::Active,
    )?;
    let z = builder.add_joint_with_limits(
        y_carriage,
        z_carriage,
        configuration.z_placement,
        PrismaticJoint::new(configuration.z_direction)?,
        configuration.z_limits.clone(),
        JointControl::Active,
    )?;
    let c = builder.add_joint_with_limits(
        z_carriage,
        head,
        configuration.c_placement,
        RevoluteJoint::new(configuration.c_direction())?,
        configuration.c_limits.clone(),
        JointControl::Active,
    )?;
    let tool_tcp = builder.add_frame(head, "tool-tcp", configuration.tool_placement)?;
    let workpiece = builder.add_frame(base, "workpiece", configuration.workpiece_placement)?;
    let x_actuator = builder.add_actuator("xyzc-x-actuator", 1)?;
    let y_actuator = builder.add_actuator("xyzc-y-actuator", 1)?;
    let z_actuator = builder.add_actuator("xyzc-z-actuator", 1)?;
    let c_actuator = builder.add_actuator("xyzc-c-actuator", 1)?;
    builder.add_direct_transmission(x_actuator, x)?;
    builder.add_direct_transmission(y_actuator, y)?;
    builder.add_direct_transmission(z_actuator, z)?;
    builder.add_direct_transmission(c_actuator, c)?;
    Ok(CartesianXYZCHead {
        graph: builder.build()?,
        joints: RotaryJoints { x, y, z, c },
        frames: RotaryFrames {
            workpiece,
            tool_tcp,
        },
        actuators: RotaryActuators {
            x: x_actuator,
            y: y_actuator,
            z: z_actuator,
            c: c_actuator,
        },
    })
}
