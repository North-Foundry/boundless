use std::{num::NonZeroUsize, time::Duration};

use boundless_core::{
    AxisSpace, ExecutionContext, ExecutionError, ExecutionState, FaultDetails, MotionError,
    MotionExecutor, MotionFault, MotionPrimitive, MotionValidator, Position, PrimitiveError,
    PrimitiveResult, ProposedMotion, ValidationContext, ValidationError,
};
use boundless_sim::{GenericSimulationError, drive_executor};

struct Instantaneous;

impl MotionPrimitive for Instantaneous {
    /**
     * Name this stationary test primitive.
     */
    fn name(&self) -> &str {
        "instantaneous"
    }

    /**
     * Complete without consuming time or changing the commanded position.
     */
    fn tick(
        &mut self,
        context: &mut boundless_core::ExecutionContext<'_>,
        _available_time: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        context.command_position(context.commanded_position().clone())?;
        Ok(PrimitiveResult::completed(Duration::ZERO))
    }
}

/**
 * Bound a generic primitive burst and preserve its unused tick budget.
 */
#[test]
fn drive_executor_carries_budget_across_bounded_yields() {
    let position = AxisSpace::builder()
        .linear("slide")
        .build()
        .unwrap()
        .position([0.0])
        .unwrap();
    let mut executor = MotionExecutor::new(position).unwrap();
    for _ in 0..1_025 {
        executor.enqueue(Instantaneous).unwrap();
    }
    executor.start().unwrap();

    let budget = Duration::from_secs(1);
    let mut observed = 0;
    let first = drive_executor(&mut executor, budget, NonZeroUsize::new(2).unwrap(), |_| {
        observed += 1
    })
    .unwrap();
    assert_eq!(first.ticks(), 2);
    assert_eq!(first.remaining_time(), budget);
    assert_eq!(first.snapshot().pending_count(), 0);
    assert_eq!(first.snapshot().state(), ExecutionState::Completed);
    assert_eq!(observed, 2);
}

struct NeverCompletes;

impl MotionPrimitive for NeverCompletes {
    /**
     * Name this stationary primitive that keeps running.
     */
    fn name(&self) -> &str {
        "stationary hold"
    }

    /**
     * Hold the current position while consuming the entire tick budget.
     */
    fn tick(
        &mut self,
        context: &mut ExecutionContext<'_>,
        available_time: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        context.command_position(context.commanded_position().clone())?;
        Ok(PrimitiveResult::running(available_time))
    }
}

/**
 * Stop a genuinely non-completing stationary primitive at the explicit tick bound.
 */
#[test]
fn drive_executor_stops_stationary_primitive_at_max_ticks() {
    let position = AxisSpace::builder()
        .linear("slide")
        .build()
        .unwrap()
        .position([0.0])
        .unwrap();
    let mut executor = MotionExecutor::new(position).unwrap();
    executor.enqueue(NeverCompletes).unwrap();
    executor.start().unwrap();
    let mut observed = 0;
    let outcome = drive_executor(
        &mut executor,
        Duration::from_millis(2),
        NonZeroUsize::new(3).unwrap(),
        |_| observed += 1,
    )
    .unwrap();

    assert_eq!(outcome.ticks(), 3);
    assert_eq!(outcome.snapshot().state(), ExecutionState::Running);
    assert_eq!(
        outcome.snapshot().execution_time(),
        Duration::from_millis(6)
    );
    assert_eq!(outcome.snapshot().commanded_position().as_slice(), [0.0]);
    assert_eq!(outcome.remaining_time(), Duration::ZERO);
    assert_eq!(observed, 3);
}

struct Faulting;

impl MotionPrimitive for Faulting {
    /**
     * Name this deliberately failing primitive.
     */
    fn name(&self) -> &str {
        "faulting"
    }

    /**
     * Fail during the tick with a typed interpolation error.
     */
    fn tick(
        &mut self,
        _context: &mut boundless_core::ExecutionContext<'_>,
        _available_time: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        Err(MotionError::ZeroDuration.into())
    }
}

/**
 * Retain a typed executor fault, its partial step and observer notification.
 */
#[test]
fn drive_executor_retains_typed_errors_and_partial_steps() {
    let position = AxisSpace::builder()
        .linear("slide")
        .build()
        .unwrap()
        .position([0.0])
        .unwrap();
    let mut executor = MotionExecutor::new(position).unwrap();
    executor.enqueue(Faulting).unwrap();
    executor.start().unwrap();
    let mut observed = 0;
    let error = drive_executor(
        &mut executor,
        Duration::from_millis(1),
        NonZeroUsize::new(1).unwrap(),
        |_| observed += 1,
    )
    .unwrap_err();
    assert!(matches!(error, GenericSimulationError::Execution(_)));
    assert!(error.execution_error().is_some());
    assert!(error.partial_step().is_some());
    assert_eq!(observed, 1);
}

struct MoveTo {
    target: Position,
}

impl MotionPrimitive for MoveTo {
    /**
     * Name this primitive used to exercise validation failures.
     */
    fn name(&self) -> &str {
        "move to target"
    }

    /**
     * Propose the target and complete after consuming the supplied budget.
     */
    fn tick(
        &mut self,
        context: &mut ExecutionContext<'_>,
        available_time: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        context.command_position(self.target.clone())?;
        Ok(PrimitiveResult::completed(available_time))
    }
}

struct RejectMotion;

impl MotionValidator for RejectMotion {
    /**
     * Reject every proposed movement with a stable custom diagnostic.
     */
    fn validate(
        &self,
        _context: &ValidationContext<'_>,
        _proposed: &ProposedMotion<'_>,
    ) -> Result<(), ValidationError> {
        Err(ValidationError::new(MotionFault::new(
            "test.motion.rejected",
            "test.validator",
            "deliberate rejection",
            None,
            Duration::ZERO,
            FaultDetails::default(),
        )))
    }
}

/**
 * Preserve a custom validator rejection and its partial execution step.
 */
#[test]
fn drive_executor_retains_custom_validation_failure() {
    let axis_space = AxisSpace::builder().linear("slide").build().unwrap();
    let initial = axis_space.position([0.0]).unwrap();
    let target = axis_space.position([1.0]).unwrap();
    let mut executor = MotionExecutor::builder()
        .initial_position(initial.clone())
        .validator(RejectMotion)
        .build()
        .unwrap();
    executor.enqueue(MoveTo { target }).unwrap();
    executor.start().unwrap();
    let mut observed = 0;

    let error = drive_executor(
        &mut executor,
        Duration::from_millis(1),
        NonZeroUsize::new(1).unwrap(),
        |_| observed += 1,
    )
    .unwrap_err();

    assert!(matches!(
        error.execution_error(),
        Some(ExecutionError::Faulted { .. })
    ));
    assert_eq!(
        error
            .execution_error()
            .unwrap()
            .fault()
            .unwrap()
            .code
            .as_str(),
        "test.motion.rejected"
    );
    assert!(error.partial_step().is_some());
    assert_eq!(executor.snapshot().commanded_position(), &initial);
    assert_eq!(observed, 1);
}

/**
 * Require explicit start and preserve an existing fault without making another tick.
 */
#[test]
fn drive_executor_reports_entry_state_without_losing_a_retained_fault() {
    let axes = AxisSpace::builder().linear("slide").build().unwrap();
    let mut executor = MotionExecutor::new(axes.position([0.0]).unwrap()).unwrap();
    let budget = Duration::from_secs(1);
    let mut observed = 0;
    let idle = drive_executor(&mut executor, budget, NonZeroUsize::MIN, |_| observed += 1);
    assert!(matches!(idle, Err(GenericSimulationError::NotStarted)));

    let identifier = executor.enqueue(Faulting).unwrap();
    executor.start().unwrap();
    let error = executor.tick(budget).unwrap_err();
    let retained =
        drive_executor(&mut executor, budget, NonZeroUsize::MIN, |_| observed += 1).unwrap_err();
    assert!(matches!(retained, GenericSimulationError::RetainedFault(_)));
    assert_eq!(retained.fault().unwrap().primitive_id, Some(identifier));
    assert_eq!(retained.fault().unwrap().code, error.fault().unwrap().code);
    assert!(retained.partial_step().is_none());
    assert_eq!(observed, 0);
}
