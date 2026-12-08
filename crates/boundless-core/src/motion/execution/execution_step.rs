use std::time::Duration;

use crate::{ExecutionEvent, ExecutionSnapshot};

/// Observations and exact time accounting for one tick, including a partial tick on fault.
#[derive(Clone, Debug, PartialEq)]
pub struct ExecutionStep {
    pub(super) snapshot: ExecutionSnapshot,
    pub(super) events: Vec<ExecutionEvent>,
    pub(super) consumed_time: Duration,
    pub(super) remaining_time: Duration,
}

impl ExecutionStep {
    /**
     * Borrow the final committed state reached during the tick.
     */
    pub fn snapshot(&self) -> &ExecutionSnapshot {
        &self.snapshot
    }

    /**
     * Borrow the tick's lifecycle events in execution order.
     */
    pub fn events(&self) -> &[ExecutionEvent] {
        &self.events
    }

    /**
     * Return logical time committed during the tick.
     */
    pub fn consumed_time(&self) -> Duration {
        self.consumed_time
    }

    /**
     * Return time the caller can carry forward after an early stop.
     */
    pub fn remaining_time(&self) -> Duration {
        self.remaining_time
    }
}
