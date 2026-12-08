//! Axis geometry, interpolation, and deterministic externally clocked motion execution.
#![forbid(unsafe_code)]

mod axes;

pub use axes::{
    AxisConfig, AxisError, AxisId, AxisKind, AxisLimit, AxisLimitBoundary, AxisLimitViolation,
    AxisLimits, AxisLimitsBuilder, AxisLimitsCheckError, AxisLimitsError, AxisSpace,
    AxisSpaceBuilder, AxisTarget, AxisTargetError, AxisUnit, DistanceMode, Position,
    resolve_axis_targets, validate_axis_targets,
};

mod motion;

pub use motion::{
    CommandedVelocity, CommandedVelocityError, CursorBoundary, CursorError, CursorStep,
    ExecutionContext, ExecutionError, ExecutionEvent, ExecutionSnapshot, ExecutionState,
    ExecutionStep, FaultCode, FaultDetails, FaultSource, FeedRate, FeedRateError, FeedUnit,
    LinearPath, MetricError, MotionDiagnostics, MotionError, MotionExecutor, MotionExecutorBuilder,
    MotionFault, MotionPlanner, MotionPrimitive, MotionSegmentRef, MotionTiming, MotionValidator,
    Path, PathCursor, PathLength, PathMetric, PathVelocity, PlanningError, PrimitiveError,
    PrimitiveId, PrimitiveResult, PrimitiveStatus, ProposedMotion, TimedMovement, Trajectory,
    TrajectoryBuilder, TrajectoryCursor, TrajectorySegment, ValidationContext, ValidationError,
    ValidationPipeline, euclidean_linear_length, validate_path_sample,
};
