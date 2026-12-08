use std::time::Duration;

use crate::{AxisSpace, Position, PrimitiveId};

/// Context supplied to validators for one proposed execution.
#[derive(Clone, Debug)]
pub struct ValidationContext<'context> {
    current_position: &'context Position,
    execution_time: Duration,
    primitive_id: Option<PrimitiveId>,
}

impl<'context> ValidationContext<'context> {
    /**
     * Capture the current position and virtual execution context for a proposal.
     */
    pub(crate) fn new(
        current_position: &'context Position,
        execution_time: Duration,
        primitive_id: Option<PrimitiveId>,
    ) -> Self {
        Self {
            current_position,
            execution_time,
            primitive_id,
        }
    }

    /**
     * Borrow the position currently committed at the start of the proposal.
     */
    pub fn current_position(&self) -> &Position {
        self.current_position
    }

    /**
     * Borrow the ordered axis space used by this execution context.
     */
    pub fn axis_space(&self) -> &AxisSpace {
        self.current_position.axis_space()
    }

    /**
     * Return the virtual execution time associated with this proposal.
     */
    pub fn execution_time(&self) -> Duration {
        self.execution_time
    }

    /**
     * Return the primitive associated with this proposal, if known.
     */
    pub fn primitive_id(&self) -> Option<PrimitiveId> {
        self.primitive_id
    }
}
