//! Axis spaces and externally timed motion interpolation.
#![forbid(unsafe_code)]

mod axes;

pub use axes::{
    AxisConfig, AxisError, AxisId, AxisKind, AxisSpace, AxisSpaceBuilder, AxisUnit, Position,
};

mod motion;

pub use motion::{
    CommandedVelocity, EuclideanMetric, FeedRate, FeedRateError, FeedUnit, LinearPath, MetricError,
    MotionError, MotionPlanner, MotionTiming, Path, PathLength, PathMetric, PathVelocity,
    PlanningError, TimedMovement, validate_path_sample,
};
