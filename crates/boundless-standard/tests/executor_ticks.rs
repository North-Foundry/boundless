use std::time::Duration;

use boundless_sdk::{
    AxisSpace, ExecutionContext, ExecutionError, ExecutionState, FaultDetails, MotionError,
    MotionExecutor, MotionFault, MotionPrimitive, MotionValidator, Position, PrimitiveError,
    PrimitiveResult, ProposedMotion, ValidationContext, ValidationError,
};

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
        context: &mut boundless_sdk::ExecutionContext<'_>,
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
fn executor_carries_budget_across_bounded_yields() {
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
    let first = executor.tick(budget).unwrap();
    assert_eq!(first.remaining_time(), budget);
    assert_eq!(first.snapshot().state(), ExecutionState::Running);
    let second = executor.tick(first.remaining_time()).unwrap();
    assert_eq!(second.remaining_time(), budget);
    assert_eq!(second.snapshot().pending_count(), 0);
    assert_eq!(second.snapshot().state(), ExecutionState::Completed);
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
fn executor_stops_stationary_primitive_at_max_ticks() {
    let position = AxisSpace::builder()
        .linear("slide")
        .build()
        .unwrap()
        .position([0.0])
        .unwrap();
    let mut executor = MotionExecutor::new(position).unwrap();
    executor.enqueue(NeverCompletes).unwrap();
    executor.start().unwrap();
    for _ in 0..3 {
        let step = executor.tick(Duration::from_millis(2)).unwrap();
        assert_eq!(step.remaining_time(), Duration::ZERO);
    }
    let outcome = executor.snapshot();
    assert_eq!(outcome.state(), ExecutionState::Running);
    assert_eq!(outcome.execution_time(), Duration::from_millis(6));
    assert_eq!(outcome.commanded_position().as_slice(), [0.0]);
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
        _context: &mut boundless_sdk::ExecutionContext<'_>,
        _available_time: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        Err(MotionError::ZeroDuration.into())
    }
}

/**
 * Retain a typed executor fault, its partial step and original cause.
 */
#[test]
fn executor_retains_typed_errors_and_partial_steps() {
    let position = AxisSpace::builder()
        .linear("slide")
        .build()
        .unwrap()
        .position([0.0])
        .unwrap();
    let mut executor = MotionExecutor::new(position).unwrap();
    executor.enqueue(Faulting).unwrap();
    executor.start().unwrap();
    let error = executor.tick(Duration::from_millis(1)).unwrap_err();

    assert_eq!(
        error
            .fault()
            .unwrap()
            .cause()
            .unwrap()
            .downcast_ref::<MotionError>(),
        Some(&MotionError::ZeroDuration)
    );
    assert!(error.step().is_some());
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
fn executor_retains_custom_validation_failure() {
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
    let error = executor.tick(Duration::from_millis(1)).unwrap_err();

    assert!(matches!(error, ExecutionError::Faulted { .. }));
    assert_eq!(error.fault().unwrap().code.as_str(), "test.motion.rejected");
    assert!(error.step().is_some());
    assert_eq!(executor.snapshot().commanded_position(), &initial);
}

/**
 * Check the initial state and the retained fault after a failed tick.
 */
#[test]
fn executor_reports_entry_state_without_losing_a_retained_fault() {
    let axes = AxisSpace::builder().linear("slide").build().unwrap();
    let mut executor = MotionExecutor::new(axes.position([0.0]).unwrap()).unwrap();
    let budget = Duration::from_secs(1);
    assert_eq!(executor.state(), ExecutionState::Idle);
    let identifier = executor.enqueue(Faulting).unwrap();
    executor.start().unwrap();
    let error = executor.tick(budget).unwrap_err();
    let retained = executor.fault().unwrap();
    assert_eq!(retained.primitive_id, Some(identifier));
    assert_eq!(retained.code, error.fault().unwrap().code);
}
