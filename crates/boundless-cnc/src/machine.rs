//! Machine configuration, operating modes, execution states and public errors.

use crate::{Axis, Limits};
use serde::Serialize;
use thiserror::Error;

/**
 * Maximum number of axes carried in cyclic command and feedback buffers.
 */
pub(crate) const MAX_AXES: usize = 16;

/**
 * Machine identity, axis definitions and motion limits used to configure the CNC.
 */
pub struct Configuration {
    /**
     * Identifier for the machine.
     */
    pub id: String,
    /**
     * Axes in machine order.
     */
    pub axes: Vec<Axis>,
    /**
     * Motion limits and cycle timing for the machine.
     */
    pub limits: Limits,
}

/**
 * Selects how motion commands are supplied to the machine.
 */
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum OperatingMode {
    /**
     * Manual mode with neither program buffer selected.
     */
    Manual,
    /**
     * Select the AUTO program buffer.
     */
    Auto,
    /**
     * Select the program supplied through manual data entry.
     */
    Mdi,
}

/**
 * Lifecycle state of the current motion execution.
 */
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum Execution {
    /**
     * No execution is present.
     */
    Empty,
    /**
     * An execution is ready to start.
     */
    Ready,
    /**
     * The cyclic worker is executing the active path.
     */
    Running,
    /**
     * Motion is decelerating toward a hold.
     */
    Pausing,
    /**
     * Motion is held and the execution retains ownership.
     */
    Paused,
    /**
     * Motion is decelerating toward termination.
     */
    Stopping,
    /**
     * The execution has stopped.
     */
    Stopped,
    /**
     * The execution reached its end and feedback settled.
     */
    Completed,
    /**
     * Execution ended with a fault.
     */
    Faulted,
}

impl Execution {
    /**
     * Return whether the execution owns motion, including while held or braking.
     */
    pub(crate) fn active(self) -> bool {
        matches!(
            self,
            Self::Running | Self::Pausing | Self::Paused | Self::Stopping
        )
    }
}

/**
 * Errors encountered when configuring or commanding the CNC.
 */
#[derive(Debug, Error)]
pub enum Error {
    /** The selected instruction dialect could not be configured. */
    #[error("could not configure instruction dialect: {0}")]
    Dialect(#[from] boundless_runtime::SetupError),
    /** The scheduler could not prepare the cyclic worker. */
    #[error("could not configure cyclic scheduling: {0}")]
    Scheduling(#[from] crate::SchedulingError),
    #[error("invalid machine configuration")]
    /**
     * Machine configuration is invalid.
     */
    Configuration,
    #[error("state publication failed")]
    /**
     * Publishing machine state failed.
     */
    State(#[from] boundless_state::Error),
    #[error("drive unavailable")]
    /**
     * The drive reported a fault.
     */
    Drive(#[from] boundless_hal::DriveFault),
    #[error("command inhibited")]
    /**
     * The current state inhibits the command.
     */
    Inhibited,
    #[error("no program")]
    /**
     * No program is available.
     */
    Empty,
    #[error("execution failed")]
    /**
     * Motion execution failed.
     */
    Fault,
    #[error("controller unavailable")]
    /**
     * The controller could not be reached or started.
     */
    Unavailable,
}

/**
 * Errors reported after joining the CNC workers.
 */
#[derive(Clone, Copy, Debug, Error, PartialEq, Eq)]
pub enum ShutdownError {
    /** Waiting for the next cyclic deadline failed. */
    #[error("cyclic deadline wait failed: {0}")]
    Scheduling(crate::SchedulingError),
    #[error("{0} worker panicked")]
    /**
     * A named worker panicked.
     */
    Worker(&'static str),
    #[error("motion ended with fault {0}")]
    /**
     * Motion terminated with the supplied fault code.
     */
    Motion(&'static str),
}
