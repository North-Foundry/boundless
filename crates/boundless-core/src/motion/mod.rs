mod circular_arc;
mod circular_path;
mod commanded_velocity;
mod cursor;
mod diagnostics;
mod error;
mod execution;
mod geometry;
mod kinematics;
mod linear_path;
mod metric;
mod movement_buffer;
mod online_motion;
mod path;
mod planning;
mod primitive;
mod profile;
mod progress;
mod radial_vectors;
mod reactive_circular_path;
mod reactive_geometric_path;
mod reactive_linear_path;
mod timed_movement;
mod timed_movement_sample;
mod timing;
mod trajectory;
mod validation;

pub use circular_arc::CircularArc;
pub use circular_path::CircularPath;
pub use commanded_velocity::{CommandedVelocity, CommandedVelocityError, PathVelocity};
pub use cursor::{CursorBoundary, CursorError, CursorStep, PathCursor};
pub use diagnostics::{FaultCode, FaultDetails, FaultSource, MotionFault};
pub use error::MotionError;
pub use execution::{
    ExecutionCapacities, ExecutionContext, ExecutionError, ExecutionEvent, ExecutionSnapshot,
    ExecutionState, ExecutionStep, MotionDiagnostics, MotionExecutor, MotionExecutorBuilder,
    PreparationError, PreparedEvent, PreparedOutcome, PreparedStep,
};
pub use geometry::{ArcLengthPath, DerivativeBounds, Geometry, PathDerivatives};
pub use kinematics::{
    AxisKinematicLimit, AxisKinematicLimits, AxisKinematicLimitsBuilder, KinematicError,
    ProgressConstraints, project_linear_constraints, project_nonlinear_constraints,
};
pub use linear_path::LinearPath;
pub use metric::{MetricError, PathLength, PathMetric, euclidean_linear_length};
pub use movement_buffer::MovementBuffer;
pub use online_motion::{OnlineMotion, OnlineMotionError, OnlineMotionState};
pub use path::{Path, validate_path_sample};
pub use planning::{
    BlendFallback, BoundaryDiagnostic, BoundarySelection, CornerAction, CornerDiagnostic,
    GeometricPlan, IncrementalLookAhead, JunctionCondition, LookAheadStrategy, LookAheadWindow,
    MotionBlock, MotionBoundary, MotionFragment, MotionLaw, MotionPlan, MotionPlanner, PathControl,
    PathPlanner, PathStrategy, PathTolerance, PlanningDiagnostics, PlanningError, PlanningSegment,
    SegmentDiagnostic, SegmentSource, StreamInput, StreamingConfig, StreamingError,
    StreamingPlanner, StreamingPolicy, StreamingStats, VelocityReduction, WindowStatus,
};
pub use primitive::{
    MotionPrimitive, PrimitiveError, PrimitiveId, PrimitiveResult, PrimitiveStatus,
};
pub use profile::{
    MotionProfile, MotionProfileGenerator, ProfileDerivative, ProfileError, ProfileSample,
    validate_profile_sample,
};
pub use radial_vectors::{
    RadialDirection, RadialVectorConfig, RadialVectorError, generate_radial_vectors,
};
pub use reactive_circular_path::ReactiveCircularPath;
pub use reactive_geometric_path::{PathElement, ReactiveGeometricPath};
pub use reactive_linear_path::{ReactiveLinearPath, ReactivePathError, ReactivePolyline};
pub use timed_movement::TimedMovement;
pub use timed_movement_sample::TimedMovementSample;
pub use timing::{FeedRate, FeedRateError, FeedUnit, MotionTiming};
pub use trajectory::{Trajectory, TrajectoryBuilder, TrajectoryCursor, TrajectorySegment};
pub use validation::{
    MotionSegmentRef, MotionValidator, ProposedMotion, ValidationContext, ValidationError,
    ValidationPipeline,
};
