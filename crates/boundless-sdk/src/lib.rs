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

pub use boundless_core::{ArcLengthPath, DerivativeBounds, Geometry, PathDerivatives};
pub use boundless_core::{
    AxisConfig, AxisError, AxisId, AxisKind, AxisKinematicLimit, AxisKinematicLimits,
    AxisKinematicLimitsBuilder, AxisLimit, AxisLimitBoundary, AxisLimitViolation, AxisLimits,
    AxisLimitsBuilder, AxisLimitsCheckError, AxisLimitsError, AxisSpace, AxisSpaceBuilder,
    AxisTarget, AxisTargetError, AxisUnit, CommandedVelocity, CommandedVelocityError,
    CursorBoundary, CursorError, CursorStep, DistanceMode, ExecutionContext, ExecutionError,
    ExecutionEvent, ExecutionSnapshot, ExecutionState, ExecutionStep, FaultCode, FaultDetails,
    FaultSource, FeedRate, FeedRateError, FeedUnit, KinematicError, LinearPath, LookAheadStrategy,
    MetricError, MotionBlock, MotionDiagnostics, MotionError, MotionExecutor,
    MotionExecutorBuilder, MotionFault, MotionLaw, MotionPlan, MotionPlanner, MotionPrimitive,
    MotionProfile, MotionProfileGenerator, MotionSegmentRef, MotionTiming, MotionValidator, Path,
    PathCursor, PathLength, PathMetric, PathVelocity, PlanningError, PlanningSegment, Position,
    PrimitiveError, PrimitiveId, PrimitiveResult, PrimitiveStatus, ProfileDerivative, ProfileError,
    ProfileSample, ProgressConstraints, ProposedMotion, TimedMovement, TimedMovementSample,
    Trajectory, TrajectoryBuilder, TrajectoryCursor, TrajectorySegment, ValidationContext,
    ValidationError, ValidationPipeline, euclidean_linear_length, project_linear_constraints,
    resolve_axis_targets, validate_axis_targets, validate_path_sample, validate_profile_sample,
};
pub use boundless_math::{MathError, Point, Scalar, Tolerance, Vector, interpolate_component};
