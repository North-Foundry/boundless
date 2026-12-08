use boundless_core::{AxisError, MotionError, PlanningError};
use thiserror::Error;

/// An invalid simulation configuration or a failure to execute a movement.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum SimulationError {
    #[error("simulation requires an axis space")]
    MissingAxisSpace,
    #[error("simulation requires an initial position")]
    MissingInitialPosition,
    #[error("simulation cycle time must be positive")]
    ZeroCycleTime,
    #[error("simulation time exceeds the u64 nanosecond range")]
    TimestampOverflow,
    #[error("production executor failed: {0}")]
    Execution(String),
    #[error("movement axis space is incompatible with the simulation")]
    IncompatibleAxisSpace,
    #[error("movement start does not match the previous absolute position")]
    DiscontinuousMovement,
    #[error(
        "trace would exceed the resource limit of {maximum_samples} samples for this axis space"
    )]
    TraceLimit { maximum_samples: usize },
    #[error(transparent)]
    Axis(#[from] AxisError),
    #[error(transparent)]
    Motion(#[from] MotionError),
    #[error(transparent)]
    Planning(PlanningError),
}

impl From<PlanningError> for SimulationError {
    /**
     * Preserve the original simulation errors for invalid interpolation inputs.
     */
    fn from(error: PlanningError) -> Self {
        match error {
            PlanningError::Geometry(error) => Self::Motion(error),
            other => Self::Planning(other),
        }
    }
}
