//! Convenience imports for defining and executing motion through the public SDK.

pub use crate::{
    ArcLengthPath, AxisConfig, AxisError, AxisId, AxisKind, AxisKinematicLimit,
    AxisKinematicLimits, AxisKinematicLimitsBuilder, AxisLimit, AxisLimitBoundary,
    AxisLimitViolation, AxisLimits, AxisLimitsBuilder, AxisLimitsCheckError, AxisLimitsError,
    AxisSpace, AxisTarget, AxisTargetError, AxisUnit, BlendFallback, CircularPath,
    CommandedVelocity, CommandedVelocityError, CornerAction, CornerDiagnostic, CursorBoundary,
    CursorError, CursorStep, DerivativeBounds, DistanceMode, ExecutionContext, ExecutionError,
    ExecutionEvent, ExecutionSnapshot, ExecutionState, ExecutionStep, FaultCode, FaultDetails,
    FaultSource, FeedRate, FeedRateError, FeedUnit, GeometricPlan, Geometry, KinematicError,
    LinearPath, LookAheadStrategy, MetricError, MotionBlock, MotionBoundary, MotionDiagnostics,
    MotionError, MotionExecutor, MotionExecutorBuilder, MotionFault, MotionFragment, MotionLaw,
    MotionPlan, MotionPlanner, MotionPrimitive, MotionProfile, MotionProfileGenerator,
    MotionSegmentRef, MotionTiming, MotionValidator, Path, PathControl, PathCursor,
    PathDerivatives, PathLength, PathMetric, PathPlanner, PathStrategy, PathTolerance,
    PathVelocity, PlanningError, PlanningSegment, Point, Position, PrimitiveError, PrimitiveId,
    PrimitiveResult, PrimitiveStatus, ProfileDerivative, ProfileError, ProfileSample,
    ProgressConstraints, ProposedMotion, Scalar, SegmentSource, TimedMovement, TimedMovementSample,
    Tolerance, Trajectory, TrajectoryBuilder, TrajectoryCursor, TrajectorySegment,
    ValidationContext, ValidationError, Vector, euclidean_linear_length,
    project_linear_constraints, project_nonlinear_constraints, resolve_axis_targets,
    validate_axis_targets, validate_path_sample, validate_profile_sample,
};
