//! Convenience imports for defining and sampling motion through the public SDK.

pub use crate::{
    AxisConfig, AxisKind, AxisSpace, AxisUnit, CommandedVelocity, EuclideanMetric, FeedRate,
    FeedRateError, FeedUnit, LinearPath, MetricError, MotionError, MotionPlanner, MotionTiming,
    Path, PathLength, PathMetric, PathVelocity, PlanningError, Point, Position, Scalar,
    TimedMovement, Tolerance, Vector, validate_path_sample,
};

#[cfg(feature = "simulation")]
pub use crate::{Simulation, Trace, TraceMetadata, TraceMovement, TraceSample};
