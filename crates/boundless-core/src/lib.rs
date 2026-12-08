//! Axis geometry, interpolation, and deterministic externally clocked motion execution.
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
    CommandedVelocity, CommandedVelocityError, EuclideanMetric, ExecutionContext, ExecutionError,
    ExecutionEvent, ExecutionSnapshot, ExecutionState, ExecutionStep, FaultCode, FaultDetails,
    FaultSource, FeedRate, FeedRateError, FeedUnit, LinearPath, MetricError, MotionDiagnostics,
    MotionError, MotionExecutor, MotionExecutorBuilder, MotionFault, MotionPlanner,
    MotionPrimitive, MotionSegmentRef, MotionTiming, MotionValidator, Path, PathLength, PathMetric,
    PathVelocity, PlanningError, PositionLimitValidator, PrimitiveError, PrimitiveId,
    PrimitiveResult, PrimitiveStatus, ProposedMotion, TimedMovement, ValidationContext,
    ValidationError, ValidationPipeline, validate_path_sample,
};
