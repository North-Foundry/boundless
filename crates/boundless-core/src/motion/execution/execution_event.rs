use std::time::Duration;

use crate::{Position, PrimitiveId};

/// Ordered observations generated while processing an executor tick.
#[derive(Clone, Debug, PartialEq)]
pub enum ExecutionEvent {
    PrimitiveStarted {
        primitive_id: PrimitiveId,
        name: String,
        execution_time: Duration,
    },
    PrimitiveCompleted {
        primitive_id: PrimitiveId,
        execution_time: Duration,
        position: Position,
    },
    PrimitiveFaulted {
        primitive_id: PrimitiveId,
        execution_time: Duration,
    },
    ExecutionCompleted {
        execution_time: Duration,
    },
}
