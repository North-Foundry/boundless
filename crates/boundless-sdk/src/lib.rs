//! Public API for Boundless geometry, planning, and extensible motion execution.
//!
//! The default `simulation` feature adds virtual execution and trace export.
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
    AxisConfig, AxisError, AxisId, AxisKind, AxisLimit, AxisLimitBoundary, AxisLimitViolation,
    AxisLimits, AxisLimitsBuilder, AxisLimitsCheckError, AxisLimitsError, AxisSpace,
    AxisSpaceBuilder, AxisTarget, AxisTargetError, AxisUnit, CommandedVelocity,
    CommandedVelocityError, CursorBoundary, CursorError, CursorStep, DistanceMode,
    ExecutionContext, ExecutionError, ExecutionEvent, ExecutionSnapshot, ExecutionState,
    ExecutionStep, FaultCode, FaultDetails, FaultSource, FeedRate, FeedRateError, FeedUnit,
    LinearPath, MetricError, MotionDiagnostics, MotionError, MotionExecutor, MotionExecutorBuilder,
    MotionFault, MotionPlanner, MotionPrimitive, MotionSegmentRef, MotionTiming, MotionValidator,
    Path, PathCursor, PathLength, PathMetric, PathVelocity, PlanningError, Position,
    PrimitiveError, PrimitiveId, PrimitiveResult, PrimitiveStatus, ProposedMotion, TimedMovement,
    Trajectory, TrajectoryBuilder, TrajectoryCursor, TrajectorySegment, ValidationContext,
    ValidationError, ValidationPipeline, resolve_axis_targets, validate_axis_targets,
    validate_path_sample,
};
pub use boundless_math::{MathError, Point, Scalar, Tolerance, Vector, interpolate_component};
pub use boundless_standard::{
    Dwell, EuclideanMetric, LinearMovement, LinearMovementBuilder, PositionLimitValidator,
    TimedMovementPrimitive,
};

#[cfg(feature = "simulation")]
pub use boundless_sim::{
    ExportError, ExportPaths, GenericSimulationError, RunOutcome, Simulation, SimulationBuilder,
    SimulationError, Trace, TraceMetadata, TraceMovement, TraceSample, drive_executor,
};
