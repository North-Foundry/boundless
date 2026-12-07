use thiserror::Error;

use crate::{AxisUnit, FeedRateError, FeedUnit, MetricError, MotionError};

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
    #[error(transparent)]
    Geometry(#[from] MotionError),
}
