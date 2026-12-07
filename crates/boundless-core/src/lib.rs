//! Axis spaces and externally timed motion interpolation.
#![forbid(unsafe_code)]

mod axes;

pub use axes::{
    AxisConfig, AxisError, AxisId, AxisKind, AxisSpace, AxisSpaceBuilder, AxisUnit, Position,
};

mod motion;

pub use motion::{LinearPath, MotionError, Path, TimedMovement, validate_path_sample};

pub use motion::{FeedRate, FeedRateError, FeedUnit, MotionTiming};

pub use motion::{EuclideanMetric, MetricError, PathLength, PathMetric};

pub use motion::{MotionPlanner, PlanningError};
