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
    #[error("unsupported or uncertifiable path geometry")]
    UnsupportedGeometry,
    #[error("path tolerance {0} must be finite and positive")]
    InvalidTolerance(Scalar),
    #[error("invalid geometric replacement at junction after block {index}")]
    InvalidTransition { index: usize },
    #[error("block {index} does not start at the preceding target")]
    Disconnected { index: usize },
    #[error("block {index} has incompatible path length units")]
    IncompatibleUnits { index: usize },
    #[error("expected {expected} boundary speeds, received {actual}")]
    BoundaryCount { expected: usize, actual: usize },
    #[error("invalid or infeasible velocity at boundary {index}")]
    InvalidBoundary { index: usize },
    #[error("{endpoint} boundary velocity {value} must be finite and nonnegative")]
    InvalidBoundaryVelocity {
        /// Boundary label (`initial` or `terminal`).
        endpoint: &'static str,
        /// Rejected physical path velocity.
        value: Scalar,
    },
    #[error(
        "{endpoint} boundary acceleration {value} is unsupported by this velocity-only motion law"
    )]
    UnsupportedBoundaryAcceleration {
        /// Boundary label (`initial` or `terminal`).
        endpoint: &'static str,
        /// Requested physical path acceleration.
        value: Scalar,
    },
    #[error("{endpoint} boundary acceleration {value} must be finite")]
    InvalidBoundaryAcceleration {
        /// Boundary label (`initial` or `terminal`).
        endpoint: &'static str,
        /// Rejected physical path acceleration.
        value: Scalar,
    },
    #[error("{endpoint} boundary velocity {velocity} exceeds the feasible cap {cap}")]
    BoundaryExceedsCap {
        /// Boundary label (`initial` or `terminal`).
        endpoint: &'static str,
        /// Requested physical path velocity.
        velocity: Scalar,
        /// Maximum physical path velocity.
        cap: Scalar,
    },
    #[error("{endpoint} boundary velocity {velocity} is unreachable over the available path")]
    UnreachableBoundary {
        /// Boundary label (`initial` or `terminal`).
        endpoint: &'static str,
        /// Requested physical path velocity.
        velocity: Scalar,
    },
    #[error(
        "an open motion fragment cannot be converted to a closed plan: {endpoint} velocity is nonzero"
    )]
    OpenBoundary {
        /// Open boundary label (`initial` or `terminal`).
        endpoint: &'static str,
    },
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
