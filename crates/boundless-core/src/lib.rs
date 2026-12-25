//! Axis geometry, interpolation, and deterministic externally clocked motion execution.
//!
//! Use [`CircularArc`] for a programmed sweep and [`CircularPath`] for a fillet.
//! [`ReactiveCircularPath`] adds signed, bounded velocity tracking to a sweep.
//! [`ReactiveGeometricPath`] combines reversible lines and finite arcs.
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
    ArcLengthPath, AxisKinematicLimit, AxisKinematicLimits, AxisKinematicLimitsBuilder,
    BlendFallback, BoundaryDiagnostic, BoundarySelection, CircularArc, CircularPath,
    CommandedVelocity, CommandedVelocityError, CornerAction, CornerDiagnostic, CursorBoundary,
    CursorError, CursorStep, DerivativeBounds, ExecutionCapacities, ExecutionContext,
    ExecutionError, ExecutionEvent, ExecutionSnapshot, ExecutionState, ExecutionStep, FaultCode,
    FaultDetails, FaultSource, FeedRate, FeedRateError, FeedUnit, GeometricPlan, Geometry,
    IncrementalLookAhead, JunctionCondition, KinematicError, LinearPath, LookAheadStrategy,
    LookAheadWindow, MetricError, MotionBlock, MotionBoundary, MotionDiagnostics, MotionError,
    MotionExecutor, MotionExecutorBuilder, MotionFault, MotionFragment, MotionLaw, MotionPlan,
    MotionPlanner, MotionPrimitive, MotionProfile, MotionProfileGenerator, MotionSegmentRef,
    MotionTiming, MotionValidator, MovementBuffer, OnlineMotion, OnlineMotionError,
    OnlineMotionState, Path, PathControl, PathCursor, PathDerivatives, PathElement, PathLength,
    PathMetric, PathPlanner, PathStrategy, PathTolerance, PathVelocity, PlanningDiagnostics,
    PlanningError, PlanningSegment, PreparationError, PreparedEvent, PreparedOutcome, PreparedStep,
    PrimitiveError, PrimitiveId, PrimitiveResult, PrimitiveStatus, ProfileDerivative, ProfileError,
    ProfileSample, ProgressConstraints, ProposedMotion, RadialDirection, RadialVectorConfig,
    RadialVectorError, ReactiveCircularPath, ReactiveGeometricPath, ReactiveLinearPath,
    ReactivePathError, ReactivePolyline, SegmentDiagnostic, SegmentSource, StreamInput,
    StreamingConfig, StreamingError, StreamingPlanner, StreamingPolicy, StreamingStats,
    TimedMovement, TimedMovementSample, Trajectory, TrajectoryBuilder, TrajectoryCursor,
    TrajectorySegment, ValidationContext, ValidationError, ValidationPipeline, VelocityReduction,
    WindowStatus, euclidean_linear_length, generate_radial_vectors, project_linear_constraints,
    project_nonlinear_constraints, validate_path_sample, validate_profile_sample,
};
