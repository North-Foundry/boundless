use boundless_math::Scalar;
use thiserror::Error;

use crate::{
    AxisUnit, FeedRateError, FeedUnit, KinematicError, MetricError, MotionError, ProfileError,
};

/// A movement request that cannot be converted into executable motion.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum PlanningError {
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
