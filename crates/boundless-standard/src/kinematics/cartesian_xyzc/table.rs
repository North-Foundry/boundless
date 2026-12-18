use boundless_kinematics::actuators::Actuator;
use boundless_kinematics::compiler::CompiledKinematics;
use boundless_kinematics::graph::{JointControl, KinematicGraph, KinematicGraphBuilder};
use boundless_kinematics::identity::{ActuatorId, FrameId};
use boundless_kinematics::joints::{PrismaticJoint, RevoluteJoint};
use boundless_kinematics::tasks::CompositeTask;
use boundless_kinematics::{KinematicsError, MachineKinematics, Scalar, Vector3};

use super::rotary::{RotaryActuators, RotaryFrames, RotaryJoints, task_with_c};
use super::rotary_configuration::RotaryBuilder;

/// Mark a builder that constructs the rotary-table topology.
#[derive(Clone, Copy, Debug)]
pub struct CartesianXYZCTableKind;

/// An XYZC configuration with the rotary C axis on the workpiece table.
#[derive(Clone)]
pub struct CartesianXYZCTable {
    graph: KinematicGraph,
    joints: RotaryJoints,
    frames: RotaryFrames,
    actuators: RotaryActuators,
}

impl CartesianXYZCTable {
    /**
     * Create a builder for the rotary-table topology.
     */
    pub fn builder() -> RotaryBuilder<CartesianXYZCTableKind> {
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
        MachineKinematics::compile(self)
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
     * Build a relative tool position task with an unwrapped target for the
     * physical rotary-table joint, in radians.
     */
    pub fn task(
        &self,
        target_position: Vector3,
        target_c: Scalar,
    ) -> Result<CompositeTask, KinematicsError> {
        task_with_c(self.position_task(target_position), self.joints.c, target_c)
    }

    /**
     * Borrow one typed actuator descriptor.
     */
    pub fn actuator(&self, actuator: ActuatorId) -> Result<&Actuator, KinematicsError> {
        self.graph.actuator(actuator)
    }
}

impl MachineKinematics for CartesianXYZCTable {
    /**
     * Borrow the rotary-table graph.
     */
    fn graph(&self) -> &KinematicGraph {
        self.graph()
    }

    /**
     * Use the tool center point on the head as the tool frame.
     */
    fn tool_frame(&self) -> FrameId {
        self.frames.tool_tcp
    }

    /**
     * Use the workpiece frame on the rotating table as the position reference.
     */
    fn workpiece_frame(&self) -> FrameId {
        self.frames.workpiece
    }
}

impl RotaryBuilder<CartesianXYZCTableKind> {
    /**
     * Validate the configuration and construct the rotary-table topology.
     */
    pub fn build(self) -> Result<CartesianXYZCTable, KinematicsError> {
        let configuration = self.configuration;
        configuration.validate()?;

        let mut builder = KinematicGraphBuilder::new();
        let base = builder.add_link("xyzc-base")?;
        let x_carriage = builder.add_link("xyzc-x-carriage")?;
        let y_carriage = builder.add_link("xyzc-y-carriage")?;
        let head = builder.add_link("xyzc-tool-head")?;
        let table = builder.add_link("xyzc-rotary-table")?;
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
            head,
            configuration.z_placement,
            PrismaticJoint::new(configuration.z_direction)?,
            configuration.z_limits.clone(),
            JointControl::Active,
        )?;
        let c = builder.add_joint_with_limits(
            base,
            table,
            configuration.c_placement,
            RevoluteJoint::new(configuration.c_direction())?,
            configuration.c_limits.clone(),
            JointControl::Active,
        )?;
        let tool_tcp = builder.add_frame(head, "tool-tcp", configuration.tool_placement)?;
        let workpiece = builder.add_frame(table, "workpiece", configuration.workpiece_placement)?;
        let x_actuator = builder.add_actuator("xyzc-x-actuator", 1)?;
        let y_actuator = builder.add_actuator("xyzc-y-actuator", 1)?;
        let z_actuator = builder.add_actuator("xyzc-z-actuator", 1)?;
        let c_actuator = builder.add_actuator("xyzc-c-actuator", 1)?;
        builder.add_direct_transmission(x_actuator, x)?;
        builder.add_direct_transmission(y_actuator, y)?;
        builder.add_direct_transmission(z_actuator, z)?;
        builder.add_direct_transmission(c_actuator, c)?;
        Ok(CartesianXYZCTable {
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
}
