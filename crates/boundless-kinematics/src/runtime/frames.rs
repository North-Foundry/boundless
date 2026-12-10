use boundless_math::Transform3;

use super::KinematicEvaluationContext;
use crate::KinematicsError;
use crate::identity::FrameId;

/// Reference to either the world frame or an attached mechanical frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FrameReference {
    /// The inertial world frame, fixed at the root link.
    World,
    /// A frame attached to one link.
    Frame(FrameId),
}

impl FrameReference {
    /**
     * Return the attached frame identity, or `None` for the world frame.
     */
    pub const fn frame_id(self) -> Option<FrameId> {
        match self {
            Self::World => None,
            Self::Frame(frame) => Some(frame),
        }
    }

    /**
     * Resolve this reference to a world transformation in an evaluated context.
     */
    pub fn world_transform(
        self,
        context: &KinematicEvaluationContext<'_>,
    ) -> Result<Transform3, KinematicsError> {
        match self {
            Self::World => Ok(Transform3::identity()),
            Self::Frame(frame) => context.frame_transform(frame),
        }
    }
}
