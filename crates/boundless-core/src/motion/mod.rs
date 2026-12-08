mod commanded_velocity;
mod diagnostics;
mod error;
mod execution;
mod linear_path;
mod metric;
mod path;
mod planning;
mod primitive;
mod progress;
mod timed_movement;
mod timing;
mod validation;

pub use commanded_velocity::{CommandedVelocity, CommandedVelocityError, PathVelocity};
pub use diagnostics::{FaultCode, FaultDetails, FaultSource, MotionFault};
pub use error::MotionError;
pub use execution::{
    ExecutionContext, ExecutionError, ExecutionEvent, ExecutionSnapshot, ExecutionState,
    ExecutionStep, MotionDiagnostics, MotionExecutor, MotionExecutorBuilder,
};
pub use linear_path::LinearPath;
pub use metric::{EuclideanMetric, MetricError, PathLength, PathMetric};
pub use path::{Path, validate_path_sample};
pub use planning::{MotionPlanner, PlanningError};
pub use primitive::{
    Dwell, LinearMovement, LinearMovementBuilder, MotionPrimitive, PrimitiveError, PrimitiveId,
    PrimitiveResult, PrimitiveStatus, TimedMovementPrimitive,
};
pub use timed_movement::TimedMovement;
pub use timing::{FeedRate, FeedRateError, FeedUnit, MotionTiming};
pub use validation::{
    MotionSegmentRef, MotionValidator, PositionLimitValidator, ProposedMotion, ValidationContext,
    ValidationError, ValidationPipeline,
};
