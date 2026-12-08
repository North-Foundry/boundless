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
    CommandedVelocity, CommandedVelocityError, CursorBoundary, CursorError, CursorStep, Dwell,
    EuclideanMetric, ExecutionContext, ExecutionError, ExecutionEvent, ExecutionSnapshot,
    ExecutionState, ExecutionStep, FaultCode, FaultDetails, FaultSource, FeedRate, FeedRateError,
    FeedUnit, LinearMovement, LinearMovementBuilder, LinearPath, MetricError, MotionDiagnostics,
    MotionError, MotionExecutor, MotionExecutorBuilder, MotionFault, MotionPlanner,
    MotionPrimitive, MotionSegmentRef, MotionTiming, MotionValidator, Path, PathCursor, PathLength,
    PathMetric, PathVelocity, PlanningError, PositionLimitValidator, PrimitiveError, PrimitiveId,
    PrimitiveResult, PrimitiveStatus, ProposedMotion, TimedMovement, TimedMovementPrimitive,
    Trajectory, TrajectoryBuilder, TrajectoryCursor, TrajectorySegment, ValidationContext,
    ValidationError, ValidationPipeline, validate_path_sample,
};
