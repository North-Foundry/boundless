use boundless_math::Scalar;
use thiserror::Error;

use crate::{AxisUnit, MetricError, MotionError};

/// A rejected cursor path, metric, unit, or advancement.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum CursorError {
    #[error("velocity {0} must be finite")]
    InvalidVelocity(Scalar),
    #[error("cursor unit {actual} does not match path length unit {expected}")]
    UnitMismatch {
        expected: AxisUnit,
        actual: AxisUnit,
    },
    #[error("distance advancement is not finite")]
    InvalidAdvancement,
    #[error("distance-based cursors require affine path progress")]
    NonAffinePath,
    #[error("zero metric length requires coincident path endpoints")]
    InvalidZeroLengthPath,
    #[error("positive metric length is inconsistent with coincident endpoints")]
    InvalidStationaryLength,
    #[error("trajectory must contain at least one segment")]
    EmptyTrajectory,
    #[error("trajectory segments use incompatible axis spaces")]
    IncompatibleAxisSpace,
    #[error("trajectory segments must connect exactly")]
    DisconnectedSegments,
    #[error("trajectory segment lengths use incompatible units")]
    IncompatibleUnits,
    #[error("zero-length trajectory segments are not allowed")]
    ZeroLengthSegment,
    #[error("cumulative trajectory length overflowed")]
    CumulativeLengthOverflow,
    #[error("cumulative length precision cannot distinguish adjacent segments")]
    CumulativeOrderingLost,
    #[error(transparent)]
    Metric(#[from] MetricError),
    #[error(transparent)]
    Motion(#[from] MotionError),
}
