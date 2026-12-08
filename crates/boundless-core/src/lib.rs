//! Axis spaces and externally timed motion interpolation.
#![forbid(unsafe_code)]

mod axes;

pub use axes::{
    AxisConfig, AxisError, AxisId, AxisKind, AxisLimit, AxisLimitBoundary, AxisLimitViolation,
    AxisLimits, AxisLimitsBuilder, AxisLimitsCheckError, AxisLimitsError, AxisSpace,
    AxisSpaceBuilder, AxisTarget, AxisTargetError, AxisUnit, DistanceMode, Position,
    resolve_axis_targets,
};

mod motion;

pub use motion::{
    CommandedVelocity, CommandedVelocityError, EuclideanMetric, FeedRate, FeedRateError, FeedUnit,
    LinearPath, MetricError, MotionError, MotionPlanner, MotionTiming, Path, PathLength,
    PathMetric, PathVelocity, PlanningError, TimedMovement, validate_path_sample,
};
