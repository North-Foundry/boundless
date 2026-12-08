use std::time::Duration;

/// Whether a primitive needs more execution time.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PrimitiveStatus {
    Running,
    Completed,
}

/// A primitive's requested time consumption and lifecycle status for one invocation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct PrimitiveResult {
    status: PrimitiveStatus,
    consumed_time: Duration,
}

impl PrimitiveResult {
    /**
     * Continue execution after consuming the entire supplied budget.
     */
    pub fn running(consumed_time: Duration) -> Self {
        Self {
            status: PrimitiveStatus::Running,
            consumed_time,
        }
    }

    /**
     * Finish execution after consuming up to the supplied budget.
     */
    pub fn completed(consumed_time: Duration) -> Self {
        Self {
            status: PrimitiveStatus::Completed,
            consumed_time,
        }
    }

    /**
     * Return the requested lifecycle status.
     */
    pub fn status(self) -> PrimitiveStatus {
        self.status
    }

    /**
     * Return the requested logical time consumption.
     */
    pub fn consumed_time(self) -> Duration {
        self.consumed_time
    }
}
