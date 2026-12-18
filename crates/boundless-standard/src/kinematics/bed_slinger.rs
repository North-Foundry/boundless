use boundless_kinematics::actuators::Actuator;
use boundless_kinematics::compiler::CompiledKinematics;
use boundless_kinematics::graph::{JointControl, KinematicGraph, KinematicGraphBuilder};
use boundless_kinematics::identity::{ActuatorId, FrameId, JointId};
use boundless_kinematics::joints::{JointLimits, PrismaticJoint};
use boundless_kinematics::tasks::RelativePositionTask;
use boundless_kinematics::{KinematicsError, MachineKinematics, Transform3, Vector3};

/// Typed joint handles for the bed-slinger reference machine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BedSlingerJoints {
    pub x: JointId,
    pub y: JointId,
    pub z: JointId,
}

/// Typed frame handles for the bed-slinger reference machine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BedSlingerFrames {
    pub nozzle_tcp: FrameId,
    pub build_plate: FrameId,
}

/// Typed actuator handles for the bed-slinger reference machine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BedSlingerActuators {
    pub x: ActuatorId,
    pub y: ActuatorId,
    pub z: ActuatorId,
}

/// A Cartesian printer with X and Z on the nozzle branch and Y on the bed branch.
#[derive(Clone)]
pub struct BedSlinger {
    graph: KinematicGraph,
    joints: BedSlingerJoints,
    frames: BedSlingerFrames,
    actuators: BedSlingerActuators,
}

impl BedSlinger {
    /**
     * Create a builder with identity placements, positive unit directions,
     * unbounded limits, and zero frame offsets.
     */
    pub fn builder() -> BedSlingerBuilder {
        BedSlingerBuilder::default()
    }

    /**
     * Borrow the constructed mechanical graph for advanced use.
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
    pub const fn joints(&self) -> BedSlingerJoints {
        self.joints
    }

    /**
     * Return typed frame handles.
     */
    pub const fn frames(&self) -> BedSlingerFrames {
        self.frames
    }

    /**
     * Return typed actuator handles.
     */
    pub const fn actuators(&self) -> BedSlingerActuators {
        self.actuators
    }

    /**
     * Build the default nozzle-relative-to-build-plate position task.
     */
    pub fn position_task(&self, target: Vector3) -> RelativePositionTask {
        MachineKinematics::position_task(self, target)
    }

    /**
     * Borrow one typed actuator descriptor.
     */
    pub fn actuator(&self, actuator: ActuatorId) -> Result<&Actuator, KinematicsError> {
        self.graph.actuator(actuator)
    }
}

impl MachineKinematics for BedSlinger {
    /**
     * Borrow the bed-slinger graph.
     */
    fn graph(&self) -> &KinematicGraph {
        self.graph()
    }

    /**
     * Use the nozzle center point as the tool frame.
     */
    fn tool_frame(&self) -> FrameId {
        self.frames.nozzle_tcp
    }

    /**
     * Use the moving build plate as the workpiece frame.
     */
    fn workpiece_frame(&self) -> FrameId {
        self.frames.build_plate
    }
}

/// Configuration builder for the bed-slinger reference machine.
#[derive(Clone, Debug)]
pub struct BedSlingerBuilder {
    x_direction: Vector3,
    y_direction: Vector3,
    z_direction: Vector3,
    x_placement: Transform3,
    y_placement: Transform3,
    z_placement: Transform3,
    x_limits: JointLimits,
    y_limits: JointLimits,
    z_limits: JointLimits,
    nozzle_placement: Transform3,
    build_plate_placement: Transform3,
}

impl BedSlingerBuilder {
    /**
     * Replace default physical axis directions. Directions are normalized by
     * the generic prismatic joint; zero directions are rejected at build.
     */
    pub const fn with_axis_directions(mut self, x: Vector3, y: Vector3, z: Vector3) -> Self {
        self.x_direction = x;
        self.y_direction = y;
        self.z_direction = z;
        self
    }

    /**
     * Replace fixed parent-to-joint placements.
     */
    pub const fn with_joint_placements(
        mut self,
        x: Transform3,
        y: Transform3,
        z: Transform3,
    ) -> Self {
        self.x_placement = x;
        self.y_placement = y;
        self.z_placement = z;
        self
    }

    /**
     * Replace per-axis finite or unbounded limits.
     */
    pub fn with_joint_limits(mut self, x: JointLimits, y: JointLimits, z: JointLimits) -> Self {
        self.x_limits = x;
        self.y_limits = y;
        self.z_limits = z;
        self
    }

    /**
     * Replace the fixed nozzle TCP placement on the X carriage.
     */
    pub const fn with_nozzle_placement(mut self, placement: Transform3) -> Self {
        self.nozzle_placement = placement;
        self
    }

    /**
     * Replace the fixed build-plate placement on the Y carriage.
     */
    pub const fn with_build_plate_placement(mut self, placement: Transform3) -> Self {
        self.build_plate_placement = placement;
        self
    }

    /**
     * Validate dimensions and construct the mechanical graph.
     */
    pub fn build(self) -> Result<BedSlinger, KinematicsError> {
        for limits in [&self.x_limits, &self.y_limits, &self.z_limits] {
            if limits.dimension() != 1 {
                return Err(KinematicsError::DimensionMismatch {
                    expected: 1,
                    actual: limits.dimension(),
                });
            }
        }
        let mut builder = KinematicGraphBuilder::new();
        let base = builder.add_link("bed-slinger-base")?;
        let z_carriage = builder.add_link("z-carriage")?;
        let x_carriage = builder.add_link("x-carriage")?;
        let bed_carriage = builder.add_link("bed-carriage")?;
        let z = builder.add_joint_with_limits(
            base,
            z_carriage,
            self.z_placement,
            PrismaticJoint::new(self.z_direction)?,
            self.z_limits,
            JointControl::Active,
        )?;
        let x = builder.add_joint_with_limits(
            z_carriage,
            x_carriage,
            self.x_placement,
            PrismaticJoint::new(self.x_direction)?,
            self.x_limits,
            JointControl::Active,
        )?;
        let y = builder.add_joint_with_limits(
            base,
            bed_carriage,
            self.y_placement,
            PrismaticJoint::new(self.y_direction)?,
            self.y_limits,
            JointControl::Active,
        )?;
        let nozzle_tcp = builder.add_frame(x_carriage, "nozzle-tcp", self.nozzle_placement)?;
        let build_plate =
            builder.add_frame(bed_carriage, "build-plate", self.build_plate_placement)?;
        let x_actuator = builder.add_actuator("x-actuator", 1)?;
        let y_actuator = builder.add_actuator("y-actuator", 1)?;
        let z_actuator = builder.add_actuator("z-actuator", 1)?;
        builder.add_direct_transmission(x_actuator, x)?;
        builder.add_direct_transmission(y_actuator, y)?;
        builder.add_direct_transmission(z_actuator, z)?;
        Ok(BedSlinger {
            graph: builder.build()?,
            joints: BedSlingerJoints { x, y, z },
            frames: BedSlingerFrames {
                nozzle_tcp,
                build_plate,
            },
            actuators: BedSlingerActuators {
                x: x_actuator,
                y: y_actuator,
                z: z_actuator,
            },
        })
    }
}

impl Default for BedSlingerBuilder {
    /**
     * Create the documented default Cartesian configuration.
     */
    fn default() -> Self {
        Self {
            x_direction: Vector3::unit_x(),
            y_direction: Vector3::unit_y(),
            z_direction: Vector3::unit_z(),
            x_placement: Transform3::identity(),
            y_placement: Transform3::identity(),
            z_placement: Transform3::identity(),
            x_limits: JointLimits::unbounded(1),
            y_limits: JointLimits::unbounded(1),
            z_limits: JointLimits::unbounded(1),
            nozzle_placement: Transform3::identity(),
            build_plate_placement: Transform3::identity(),
        }
    }
}
