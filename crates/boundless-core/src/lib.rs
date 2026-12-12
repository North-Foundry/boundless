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

pub use motion::{ArcLengthPath, DerivativeBounds, Geometry, PathDerivatives};
pub use motion::{
    AxisKinematicLimit, AxisKinematicLimits, AxisKinematicLimitsBuilder, CommandedVelocity,
    CommandedVelocityError, CursorBoundary, CursorError, CursorStep, ExecutionContext,
    ExecutionError, ExecutionEvent, ExecutionSnapshot, ExecutionState, ExecutionStep, FaultCode,
    FaultDetails, FaultSource, FeedRate, FeedRateError, FeedUnit, KinematicError, LinearPath,
    LookAheadStrategy, MetricError, MotionBlock, MotionDiagnostics, MotionError, MotionExecutor,
    MotionExecutorBuilder, MotionFault, MotionLaw, MotionPlan, MotionPlanner, MotionPrimitive,
    MotionProfile, MotionProfileGenerator, MotionSegmentRef, MotionTiming, MotionValidator, Path,
    PathCursor, PathLength, PathMetric, PathVelocity, PlanningError, PlanningSegment,
    PrimitiveError, PrimitiveId, PrimitiveResult, PrimitiveStatus, ProfileDerivative, ProfileError,
    ProfileSample, ProgressConstraints, ProposedMotion, TimedMovement, TimedMovementSample,
    Trajectory, TrajectoryBuilder, TrajectoryCursor, TrajectorySegment, ValidationContext,
    ValidationError, ValidationPipeline, euclidean_linear_length, project_linear_constraints,
    validate_path_sample, validate_profile_sample,
};
pub use motion::CircularPath;
pub use motion::project_nonlinear_constraints;
