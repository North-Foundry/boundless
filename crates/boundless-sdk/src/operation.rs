//! Finite operation descriptions for sequential CNC execution.

use crate::{AxisKinematicLimits, TraversalPath, TraversalSequence};

/// Source selected for one operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OperationKind {
    Planned,
    Reactive,
    Traversal,
}

/// One operation in a nonempty, ordered, single-use program. Adjacent
/// operations meet at an identical stationary machine reference.
#[derive(Clone, Debug)]
pub enum MotionOperation {
    /// A self-contained source program planned on all machine axes. Its
    /// initial position comes from the preceding operation or initial feedback.
    Planned(String),
    /// Follow a path under normalized demand until settled at its far end.
    /// No timeout or automatic return. Negative demand retraces the path.
    Reactive {
        /// Absolute geometry beginning at the entry reference.
        path: TraversalPath,
        /// Physical bounds in geometry axis order.
        limits: AxisKinematicLimits,
        /// Required numerical HAL channel, normalized to [-1, 1].
        channel: usize,
        /// Full positive demand in mm/s.
        max_advance_velocity: f64,
        /// Magnitude at full negative demand in mm/s.
        max_retract_velocity: f64,
    },
    /// Retry timed attempts until every item has succeeded and returned home.
    Traversal {
        /// All items share this operation's entry reference.
        sequence: TraversalSequence,
        /// Physical bounds in geometry axis order.
        limits: AxisKinematicLimits,
    },
}

impl MotionOperation {
    /**
     * Identify the source without borrowing its configuration.
     */
    pub fn kind(&self) -> OperationKind {
        match self {
            Self::Planned(_) => OperationKind::Planned,
            Self::Reactive { .. } => OperationKind::Reactive,
            Self::Traversal { .. } => OperationKind::Traversal,
        }
    }
}
