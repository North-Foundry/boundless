//! Streaming operation descriptions for sequential CNC execution.

use crate::{AxisKinematicLimits, TraversalPath, TraversalSequence};

/// Source selected for one operation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum OperationKind {
    /// A settled executable instruction, possibly awaiting a child movement.
    Instruction,
    Planned,
    Reactive,
    Traversal,
}

/// One operation in a nonempty, ordered, single-use program. Adjacent
/// planned chunks share lookahead. Source changes require settlement.
#[derive(Clone, Debug)]
pub enum MotionOperation {
    /// A chunk of complete source lines in the same modal program.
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

/// A single-use, lazy source. The item count is metadata, not a reservation.
/// The producer calls next outside cyclic execution. Calls must return in
/// bounded time for cooperative cancellation. Adjacent planned chunks share
/// a planner. The maximum traversal size reserves observation storage.
pub struct OperationStream {
    operations: Box<dyn ExactSizeIterator<Item = MotionOperation> + Send>,
    traversal_capacity: usize,
}

impl OperationStream {
    /**
     * Describe a source without pulling or buffering its first operation.
     */
    pub fn new(
        operations: impl ExactSizeIterator<Item = MotionOperation> + Send + 'static,
        traversal_capacity: usize,
    ) -> Self {
        Self {
            operations: Box::new(operations),
            traversal_capacity,
        }
    }

    /**
     * Return the declared maximum number of items in any single traversal.
     */
    pub fn traversal_capacity(&self) -> usize {
        self.traversal_capacity
    }
}

impl Iterator for OperationStream {
    type Item = MotionOperation;
    /**
     * Pull one owned source declaration on the producer thread.
     */
    fn next(&mut self) -> Option<Self::Item> {
        self.operations.next()
    }

    /**
     * Forward the source's remaining declaration count.
     */
    fn size_hint(&self) -> (usize, Option<usize>) {
        self.operations.size_hint()
    }
}
impl ExactSizeIterator for OperationStream {}
