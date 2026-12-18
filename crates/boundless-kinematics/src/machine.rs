//! Interface for mechanical graphs with tool and workpiece frames.

use crate::compiler::CompiledKinematics;
use crate::graph::KinematicGraph;
use crate::identity::FrameId;
use crate::tasks::RelativePositionTask;
use crate::{KinematicsError, Vector3};

/**
 * An interchangeable machine topology with a tool center point and a
 * workpiece reference. Both frame handles belong to the machine graph.
 */
pub trait MachineKinematics: Send + Sync {
    /**
     * Borrow the mechanical graph that owns the machine's frames and joints.
     */
    fn graph(&self) -> &KinematicGraph;

    /**
     * Return the frame at the tool center point.
     */
    fn tool_frame(&self) -> FrameId;

    /**
     * Return the frame used as the workpiece reference.
     */
    fn workpiece_frame(&self) -> FrameId;

    /**
     * Compile the graph for evaluation and inverse solving. Returns a
     * kinematics error if graph compilation fails.
     */
    fn compile(&self) -> Result<CompiledKinematics, KinematicsError> {
        self.graph().compile()
    }

    /**
     * Build a tool position target expressed in the workpiece frame, in the
     * machine's configured length unit. Applications can compose the position
     * task with orientation or joint coordinate tasks as needed.
     */
    fn position_task(&self, target: Vector3) -> RelativePositionTask {
        RelativePositionTask::new(self.workpiece_frame(), self.tool_frame(), target)
    }
}
