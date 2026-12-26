//! Symbolic process associations are resolved once and exchanged at bus cadence.
mod binding;
mod exchange;
mod mailbox;
mod publication;

use crate::Execution;
use boundless_hal::Sample;
use boundless_state::{Access, Authority, Component, StateDefinition, StateLifetime};

pub(crate) use binding::resolve;
pub(crate) use exchange::{Frame, Worker};
pub(crate) use publication::Publisher;

const EXECUTION: &str = "/cnc/execution_code";

impl Execution {
    /**
     * Stable wire values, independent of Rust enum layout.
     */
    pub const fn code(self) -> i64 {
        match self {
            Self::Empty => 0,
            Self::Ready => 1,
            Self::Running => 2,
            Self::Pausing => 3,
            Self::Paused => 4,
            Self::Stopping => 5,
            Self::Stopped => 6,
            Self::Completed => 7,
            Self::Faulted => 8,
        }
    }

    /**
     * Explicitly authorize this component to publish and export the numeric
     * projection of the CNC lifecycle. Keep the writer with the controller.
     */
    pub fn declare_code(component: &mut Component, owner: &Authority) {
        component.declare(
            StateDefinition::new(EXECUTION, Self::Empty.code())
                .lifetime(StateLifetime::Runtime)
                .external_access(Access::ReadOnly)
                .allow_read(owner)
                .allow_write(owner),
        );
        component.require_read_write::<i64>(EXECUTION);
    }
}

/// A scalar in an off-worker process observation.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum ProcessValue {
    /// Finite floating-point value.
    Numeric(f64),
    /// Signed integer value.
    Integer(i64),
    /// Boolean signal.
    Digital(bool),
}

/// Latest reported observations. A successful transfer does not confirm
/// physical application. Registry requests can already be newer.
#[derive(Clone, Debug, Default)]
pub struct ProcessStatus {
    /// Exchange targeted when the worker acquired the batch.
    pub acquired_for: Option<u64>,
    /// Last confirmed successful exchange in this observation.
    pub transmitted_at: Option<u64>,
    /// HAL quality at the reported exchange, after state validation.
    pub inputs: Vec<(String, Sample<ProcessValue>)>,
    /// Values acquired for output, including any failed transfer.
    pub acquired: Vec<(String, ProcessValue)>,
    /// Last successful output batch in the same order as acquired.
    pub transmitted: Vec<(String, ProcessValue)>,
}

#[cfg(test)]
mod tests;
