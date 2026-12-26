//! Public extension API for Boundless geometry, planning, motion execution, and
//! bytecode host linking.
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
//!
//! Host functions use the same public extension surface. Applications define
//! their own context and handlers, register them without any mandatory or
//! predefined entries, link immutable programs, and execute with
//! program-local dispatch:
//! Every declared result starts as `None` and must be set to `Some(value)` by
//! a handler returning `HostOutcome::Completed`; omitted results fault with
//! `VmError::UninitializedHostResult`, and wrong types fault with
//! `VmError::InvalidHostResultType`. `WouldBlock` and `Failed` never commit
//! partial results. See `boundless-vm` for the complete handler contract and
//! zero-result, single-result, multiple-result, and backpressure examples.
//!
//! ```
//! use std::sync::Arc;
//! use boundless_sdk::prelude::*;
//!
//! #[derive(Default)]
//! struct ApplicationContext {
//!     accepted_operations: i64,
//! }
//!
//! fn emit(
//!     context: &mut ApplicationContext,
//!     arguments: &[Value],
//!     results: &mut [Option<Value>],
//! ) -> HostOutcome {
//!     let ([Value::Integer(operation)], [result]) = (arguments, results) else {
//!         return HostOutcome::Failed(HostError::new(1));
//!     };
//!     context.accepted_operations += operation;
//!     *result = Some(Value::Integer(context.accepted_operations));
//!     HostOutcome::Completed
//! }
//!
//! let mut builder = Program::builder();
//! let operation = builder.add_constant(Value::Integer(2))?;
//! let signature = HostFunctionSignature::new(
//!     vec![ValueType::Integer],
//!     vec![ValueType::Integer],
//! );
//! let import = builder.add_host_import("application.emit", signature.clone())?;
//! builder.push(Instruction::PushConstant(operation))?;
//! builder.push_host_call(import)?;
//! builder.push(Instruction::Halt)?;
//! let program = Arc::new(builder.build()?);
//!
//! let mut registry = HostRegistry::<ApplicationContext>::new();
//! registry.register("application.emit", signature, emit)?;
//! let linked = registry.link(&program)?;
//! let mut runtime = linked.virtual_machine(VmConfig::default())?;
//! let mut context = ApplicationContext::default();
//! let outcome = runtime.run(100, &mut context)?;
//! assert_eq!(outcome.reason, StopReason::Halted);
//! assert_eq!(context.accepted_operations, 2);
//! assert_eq!(runtime.stack(), &[Value::Integer(2)]);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```
#![forbid(unsafe_code)]

pub mod prelude;

pub use boundless_bytecode::{
    HostFunctionSignature, HostImport, Instruction, Program, ProgramBuilder,
    ValidationError as BytecodeValidationError, Value, ValueType,
};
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
pub use boundless_core::{
    CircularArc, OnlineMotion, OnlineMotionError, OnlineMotionState, PathElement,
    ReactiveCircularPath, ReactiveGeometricPath, ReactiveLinearPath, ReactivePathError,
    ReactivePolyline,
};
pub use boundless_hal as hal;
pub use boundless_math::{MathError, Point, Scalar, Tolerance, Vector, interpolate_component};
pub use boundless_vm::{
    Host, HostBindingError, HostError, HostFunctionId, HostHandler, HostLinkError, HostOutcome,
    HostRegistrationError, HostRegistry, LinkedHost, LinkedVirtualMachine, RunOutcome, StepOutcome,
    StopReason, VirtualMachine, VmConfig, VmError, VmInitError, VmResource, VmStatus,
};

mod traversal;
pub use traversal::{
    InfeasibleRetractionPolicy, PeriodicRetractionConfig, RetractionDestination, RetractionStatus,
    TraversalConfig, TraversalItem, TraversalItemStatus, TraversalOutcome, TraversalPath,
    TraversalPhase, TraversalSequence, TraversalSequenceStatus, TraversalStatus,
};

mod operation;
pub use operation::{MotionOperation, OperationKind, OperationStream};

/// Declarative mapping between state paths and HAL channels.
pub mod process;

/// Typed state declarations and restricted access for application extensions.
pub mod state;

/// Capabilities for submitting programmed motion from an instruction.
pub mod motion_context;
/// Generic instruction, parameter and dialect contracts.
pub use boundless_gcode as gcode;

/// Ordered asynchronous instructions and their restricted execution capabilities.
pub mod executable;
pub use executable::{
    CompletionKey, Executable, ExecutableInstruction,
    ExecutionContext as InstructionExecutionContext, ExecutionError as InstructionExecutionError,
    ExecutionHost, InstructionCompletion, InstructionLifecycle, InstructionTransaction,
    PlanningPolicy,
};
