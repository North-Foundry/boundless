use boundless_math::Scalar;
use thiserror::Error;

use crate::{
    AxisUnit, FeedRateError, FeedUnit, KinematicError, MetricError, MotionError, ProfileError,
};

/// A movement request that cannot be converted into executable motion.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum PlanningError {
    #[error("a motion sequence requires at least one block")]
    EmptySequence,
    #[error("coordinated projection requires affine geometry")]
    UnsupportedGeometry,
    #[error("block {index} does not start at the preceding target")]
    Disconnected { index: usize },
    #[error("block {index} has incompatible path length units")]
    IncompatibleUnits { index: usize },
    #[error("block {index}, axis {axis} requires {required}, selected {selected}")]
    IncompatibleLaw {
        index: usize,
        axis: usize,
        required: String,
        selected: String,
    },
    #[error("expected {expected} boundary speeds, received {actual}")]
    BoundaryCount { expected: usize, actual: usize },
    #[error("invalid or infeasible velocity at boundary {index}")]
    InvalidBoundary { index: usize },
    #[error(transparent)]
    Feed(#[from] FeedRateError),
    #[error(transparent)]
    Metric(#[from] MetricError),
    #[error("feed unit {feed} is incompatible with path length unit {length}")]
    IncompatibleFeedUnit { feed: FeedUnit, length: AxisUnit },
    #[error("cannot feed program a zero-length movement")]
    ZeroLength,
    #[error("feed-programmed movement duration is outside the representable range")]
    UnrepresentableDuration,
    #[error("normalized {parameter} constraint {value} must be finite and positive")]
    InvalidNormalizedConstraint {
        /// Name of the normalized constraint.
        parameter: &'static str,
        /// Rejected normalized value.
        value: Scalar,
    },
    #[error(transparent)]
    Kinematics(#[from] KinematicError),
    #[error(transparent)]
    Profile(#[from] ProfileError),
    #[error(transparent)]
    Geometry(#[from] MotionError),
}
