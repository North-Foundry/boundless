use std::time::Duration;

use boundless_math::{MathError, Scalar};
use thiserror::Error;

use crate::{AxisError, CommandedVelocityError, ProfileError};

/// A rejected geometric or temporal interpolation input or result.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum MotionError {
    #[error("axis spaces are incompatible")]
    IncompatibleAxisSpace,
    #[error("progress {0} must be finite and within [0, 1]")]
    InvalidProgress(Scalar),
    #[error("output buffer has length {actual}, expected {expected}")]
    OutputDimension { expected: usize, actual: usize },
    #[error("path did not write a finite coordinate at index {index}")]
    NonFiniteCoordinate { index: usize },
    #[error("movement duration must be positive")]
    ZeroDuration,
    #[error("elapsed time {elapsed:?} exceeds movement duration {duration:?}")]
    ElapsedOutOfRange {
        elapsed: Duration,
        duration: Duration,
    },
    #[error(transparent)]
    Axis(#[from] AxisError),
    #[error(transparent)]
    Math(#[from] MathError),
    #[error(transparent)]
    Profile(#[from] ProfileError),
    #[error(transparent)]
    CommandedVelocity(#[from] CommandedVelocityError),
}
