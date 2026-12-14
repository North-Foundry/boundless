//! Public extension API for Boundless geometry, planning, and motion execution.
//!
//! ```
//! use std::time::Duration;
//! use boundless_sdk::prelude::*;
//!
//! let axes = AxisSpace::builder().linear("slide").build()?;
//! let movement = MotionPlanner::new().plan_linear(
//!     axes.position([-2.0])?,
//!     axes.position([6.0])?,
//!     FeedRate::millimeters_per_second(4.0)?,
//! )?;
//! let position = movement.position_at(Duration::from_secs(1))?;
//! assert_eq!(position.coordinate("slide")?, 2.0);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
#![forbid(unsafe_code)]

pub mod prelude;

pub use boundless_core::{
    ArcLengthPath, AxisConfig, AxisError, AxisId, AxisKind, AxisKinematicLimit,
    AxisKinematicLimits, AxisKinematicLimitsBuilder, AxisLimit, AxisLimitBoundary,
    AxisLimitViolation, AxisLimits, AxisLimitsBuilder, AxisLimitsCheckError, AxisLimitsError,
    AxisSpace, AxisSpaceBuilder, AxisTarget, AxisTargetError, AxisUnit, BlendFallback,
    BoundaryDiagnostic, BoundarySelection, CircularPath, CommandedVelocity, CommandedVelocityError,
    CornerAction, CornerDiagnostic, CursorBoundary, CursorError, CursorStep, DerivativeBounds,
    DistanceMode, ExecutionCapacities, ExecutionContext, ExecutionError, ExecutionEvent,
    ExecutionSnapshot, ExecutionState, ExecutionStep, FaultCode, FaultDetails, FaultSource,
    FeedRate, FeedRateError, FeedUnit, GeometricPlan, Geometry, IncrementalLookAhead,
    JunctionCondition, KinematicError, LinearPath, LookAheadStrategy, LookAheadWindow, MetricError,
    MotionBlock, MotionBoundary, MotionDiagnostics, MotionError, MotionExecutor,
    MotionExecutorBuilder, MotionFault, MotionFragment, MotionLaw, MotionPlan, MotionPlanner,
    MotionPrimitive, MotionProfile, MotionProfileGenerator, MotionSegmentRef, MotionTiming,
    MotionValidator, MovementBuffer, Path, PathControl, PathCursor, PathDerivatives, PathLength,
    PathMetric, PathPlanner, PathStrategy, PathTolerance, PathVelocity, PlanningDiagnostics,
    PlanningError, PlanningSegment, Position, PreparationError, PreparedEvent, PreparedOutcome,
    PreparedStep, PrimitiveError, PrimitiveId, PrimitiveResult, PrimitiveStatus, ProfileDerivative,
    ProfileError, ProfileSample, ProgressConstraints, ProposedMotion, SegmentDiagnostic,
    SegmentSource, StreamInput, StreamingConfig, StreamingError, StreamingPlanner, StreamingPolicy,
    StreamingStats, TimedMovement, TimedMovementSample, Trajectory, TrajectoryBuilder,
    TrajectoryCursor, TrajectorySegment, ValidationContext, ValidationError, ValidationPipeline,
    VelocityReduction, WindowStatus, euclidean_linear_length, project_linear_constraints,
    project_nonlinear_constraints, resolve_axis_targets, validate_axis_targets,
    validate_path_sample, validate_profile_sample,
};
pub use boundless_math::{MathError, Point, Scalar, Tolerance, Vector, interpolate_component};
