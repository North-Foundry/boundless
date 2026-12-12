//! Convenience imports for defining and executing motion through the public SDK.

pub use crate::{ArcLengthPath, DerivativeBounds, Geometry, PathDerivatives};
pub use crate::{
    AxisConfig, AxisError, AxisId, AxisKind, AxisKinematicLimit, AxisKinematicLimits,
    AxisKinematicLimitsBuilder, AxisLimit, AxisLimitBoundary, AxisLimitViolation, AxisLimits,
    AxisLimitsBuilder, AxisLimitsCheckError, AxisLimitsError, AxisSpace, AxisTarget,
    AxisTargetError, AxisUnit, CommandedVelocity, CommandedVelocityError, CursorBoundary,
    CursorError, CursorStep, DistanceMode, ExecutionContext, ExecutionError, ExecutionEvent,
    ExecutionSnapshot, ExecutionState, ExecutionStep, FaultCode, FaultDetails, FaultSource,
    FeedRate, FeedRateError, FeedUnit, KinematicError, LinearPath, LookAheadStrategy, MetricError,
    MotionBlock, MotionDiagnostics, MotionError, MotionExecutor, MotionExecutorBuilder,
    MotionFault, MotionLaw, MotionPlan, MotionPlanner, MotionPrimitive, MotionProfile,
    MotionProfileGenerator, MotionSegmentRef, MotionTiming, MotionValidator, Path, PathCursor,
    PathLength, PathMetric, PathVelocity, PlanningError, PlanningSegment, Point, Position,
    PrimitiveError, PrimitiveId, PrimitiveResult, PrimitiveStatus, ProfileDerivative, ProfileError,
    ProfileSample, ProgressConstraints, ProposedMotion, Scalar, TimedMovement, TimedMovementSample,
    Tolerance, Trajectory, TrajectoryBuilder, TrajectoryCursor, TrajectorySegment,
    ValidationContext, ValidationError, Vector, euclidean_linear_length,
    project_linear_constraints, resolve_axis_targets, validate_axis_targets, validate_path_sample,
    validate_profile_sample,
};
