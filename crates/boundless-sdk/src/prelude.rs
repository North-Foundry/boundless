//! Convenience imports for defining and executing motion through the public SDK.

pub use crate::{
    AxisConfig, AxisError, AxisId, AxisKind, AxisLimit, AxisLimitBoundary, AxisLimitViolation,
    AxisLimits, AxisLimitsBuilder, AxisLimitsCheckError, AxisLimitsError, AxisSpace, AxisTarget,
    AxisTargetError, AxisUnit, CommandedVelocity, CommandedVelocityError, CursorBoundary,
    CursorError, CursorStep, DistanceMode, Dwell, EuclideanMetric, ExecutionContext,
    ExecutionError, ExecutionEvent, ExecutionSnapshot, ExecutionState, ExecutionStep, FaultCode,
    FaultDetails, FaultSource, FeedRate, FeedRateError, FeedUnit, LinearMovement,
    LinearMovementBuilder, LinearPath, MetricError, MotionDiagnostics, MotionError, MotionExecutor,
    MotionExecutorBuilder, MotionFault, MotionPlanner, MotionPrimitive, MotionSegmentRef,
    MotionTiming, MotionValidator, Path, PathCursor, PathLength, PathMetric, PathVelocity,
    PlanningError, Point, Position, PositionLimitValidator, PrimitiveError, PrimitiveId,
    PrimitiveResult, PrimitiveStatus, ProposedMotion, Scalar, TimedMovement,
    TimedMovementPrimitive, Tolerance, Trajectory, TrajectoryBuilder, TrajectoryCursor,
    TrajectorySegment, ValidationContext, ValidationError, Vector, resolve_axis_targets,
    validate_axis_targets, validate_path_sample,
};

#[cfg(feature = "simulation")]
pub use crate::{
    GenericSimulationError, RunOutcome, Simulation, Trace, TraceMetadata, TraceMovement,
    TraceSample, drive_executor,
};
