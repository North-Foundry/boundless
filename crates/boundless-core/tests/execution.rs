use std::{cell::RefCell, error::Error, time::Duration};

use boundless_core::{
    AxisSpace, ExecutionContext, ExecutionError, ExecutionEvent, ExecutionState, MotionExecutor,
    MotionPrimitive, Position, PrimitiveError, PrimitiveResult,
};

#[derive(Clone, Copy, PartialEq, Eq)]
enum Failure {
    Initialize,
    Tick,
    Finalize,
}

struct Observed<'events> {
    calls: &'events RefCell<Vec<(&'static str, Duration)>>,
    failure: Option<Failure>,
    remaining: Duration,
    target: Option<Position>,
}

impl MotionPrimitive for Observed<'_> {
    /**
     * Name this borrowed external primitive.
     */
    fn name(&self) -> &str {
        "observed"
    }

    /**
     * Record activation before any budget is consumed.
     */
    fn initialize(&mut self, context: &ExecutionContext<'_>) -> Result<(), PrimitiveError> {
        self.record("initialize", context, Failure::Initialize)
    }

    /**
     * Propose the target, if any, before reporting success or failure.
     */
    fn tick(
        &mut self,
        context: &mut ExecutionContext<'_>,
        budget: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        if let Some(position) = &self.target {
            context.command_position(position.clone())?;
        }
        self.record("tick", context, Failure::Tick)?;
        let consumed = self.remaining.min(budget);
        self.remaining -= consumed;
        Ok(if self.remaining.is_zero() {
            PrimitiveResult::completed(consumed)
        } else {
            PrimitiveResult::running(consumed)
        })
    }

    /**
     * Record finalization at the end of the validated candidate.
     */
    fn finalize(&mut self, context: &ExecutionContext<'_>) -> Result<(), PrimitiveError> {
        self.record("finalize", context, Failure::Finalize)
    }

    /**
     * Record abnormal termination at the committed timestamp.
     */
    fn abort(&mut self, context: &ExecutionContext<'_>) {
        self.calls
            .borrow_mut()
            .push(("abort", context.execution_time()));
    }
}

impl Observed<'_> {
    /**
     * Capture the lifecycle call and inject a deterministic failure if requested.
     */
    fn record(
        &self,
        event: &'static str,
        context: &ExecutionContext<'_>,
        phase: Failure,
    ) -> Result<(), PrimitiveError> {
        self.calls
            .borrow_mut()
            .push((event, context.execution_time()));
        if self.failure == Some(phase) {
            return Err(PrimitiveError::new("example.lifecycle.failure", event)
                .with_cause(std::io::Error::other("external cause")));
        }
        Ok(())
    }
}

struct Instant;

impl MotionPrimitive for Instant {
    /**
     * Provide a second, stationary primitive implementation.
     */
    fn name(&self) -> &str {
        "instant"
    }

    /**
     * Finish without advancing the clock.
     */
    fn tick(
        &mut self,
        _context: &mut ExecutionContext<'_>,
        _budget: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        Ok(PrimitiveResult::completed(Duration::ZERO))
    }
}

/**
 * Create a configured one-axis machine for tests.
 */
fn position(coordinate: f64) -> Position {
    AxisSpace::builder()
        .linear("slide")
        .build()
        .unwrap()
        .position([coordinate])
        .unwrap()
}

/**
 * Express a reference time in integer microseconds.
 */
fn microseconds(value: u64) -> Duration {
    Duration::from_micros(value)
}

/**
 * Carry all time across FIFO boundaries while preserving identity, timestamps and lifecycle.
 */
#[test]
fn carries_time_across_heterogeneous_fifo_and_pause() {
    let calls = RefCell::new(Vec::new());
    let mut executor = MotionExecutor::new(position(0.0)).unwrap();
    let first = executor
        .enqueue(Observed {
            calls: &calls,
            failure: None,
            remaining: microseconds(700),
            target: Some(position(1.0)),
        })
        .unwrap();
    let instant = executor.enqueue_boxed(Box::new(Instant)).unwrap();
    assert!(matches!(
        executor.tick(microseconds(1)),
        Err(ExecutionError::InvalidTransition { .. })
    ));
    executor.start().unwrap();
    let second = executor
        .enqueue(Observed {
            calls: &calls,
            failure: None,
            remaining: microseconds(800),
            target: Some(position(2.0)),
        })
        .unwrap();
    assert_eq!([first.value(), instant.value(), second.value()], [0, 1, 2]);
    assert!(executor.start().is_err());
    assert!(executor.resume().is_err());
    assert!(executor.reset().is_err());

    let step = executor.tick(microseconds(1_000)).unwrap();
    assert_eq!(step.consumed_time(), microseconds(1_000));
    assert_eq!(step.remaining_time(), Duration::ZERO);
    assert_eq!(step.snapshot().execution_time(), microseconds(1_000));
    assert_eq!(step.snapshot().active_primitive(), Some(second));
    assert_eq!(step.snapshot().active_primitive_name(), Some("observed"));
    assert_eq!(step.snapshot().pending_count(), 0);
    assert_eq!(
        step.snapshot().primitive_elapsed_time(),
        Some(microseconds(300))
    );
    assert!(matches!(
        step.events(),
        [
            ExecutionEvent::PrimitiveStarted { primitive_id: start, .. },
            ExecutionEvent::PrimitiveCompleted { primitive_id: end, execution_time, position: endpoint },
            ExecutionEvent::PrimitiveStarted { primitive_id: instant_start, .. },
            ExecutionEvent::PrimitiveCompleted { primitive_id: instant_end, .. },
            ExecutionEvent::PrimitiveStarted { primitive_id: second_start, .. },
        ] if *start == first && *end == first && *instant_start == instant
            && *instant_end == instant && *second_start == second
            && *execution_time == microseconds(700) && endpoint == &position(1.0)
    ));

    executor.pause().unwrap();
    assert!(executor.pause().is_err());
    let paused = executor.tick(microseconds(10_000)).unwrap();
    assert_eq!(paused.remaining_time(), microseconds(10_000));
    assert_eq!(paused.snapshot().execution_time(), microseconds(1_000));
    assert_eq!(paused.snapshot().commanded_position(), &position(2.0));
    assert!(paused.events().is_empty());
    executor.resume().unwrap();

    let end = executor.tick(microseconds(1_000)).unwrap();
    assert_eq!(end.consumed_time(), microseconds(500));
    assert_eq!(end.remaining_time(), microseconds(500));
    assert_eq!(end.snapshot().state(), ExecutionState::Completed);
    assert_eq!(end.snapshot().execution_time(), microseconds(1_500));
    assert!(matches!(
        end.events(),
        [ExecutionEvent::PrimitiveCompleted { primitive_id, .. }, ExecutionEvent::ExecutionCompleted { .. }]
            if *primitive_id == second
    ));
    assert_eq!(
        calls.borrow().as_slice(),
        [
            ("initialize", microseconds(0)),
            ("tick", microseconds(0)),
            ("finalize", microseconds(700)),
            ("initialize", microseconds(700)),
            ("tick", microseconds(700)),
            ("tick", microseconds(1_000)),
            ("finalize", microseconds(1_500)),
        ]
    );
}

/**
 * Exercise errors in every lifecycle phase and retain earlier successful transitions.
 */
#[test]
fn lifecycle_failure_rejects_candidate_and_retains_prior_transitions() {
    for (phase, expected_failed_calls) in [
        (Failure::Initialize, vec!["initialize", "abort"]),
        (Failure::Tick, vec!["initialize", "tick", "abort"]),
        (
            Failure::Finalize,
            vec!["initialize", "tick", "finalize", "abort"],
        ),
    ] {
        let first_calls = RefCell::new(Vec::new());
        let failed_calls = RefCell::new(Vec::new());
        let mut executor = MotionExecutor::new(position(0.0)).unwrap();
        let first = executor
            .enqueue(Observed {
                calls: &first_calls,
                failure: None,
                remaining: microseconds(3),
                target: Some(position(1.0)),
            })
            .unwrap();
        let failed = executor
            .enqueue(Observed {
                calls: &failed_calls,
                failure: Some(phase),
                remaining: microseconds(3),
                target: Some(position(10.0)),
            })
            .unwrap();
        executor.enqueue(Instant).unwrap();
        executor.start().unwrap();

        let error = executor.tick(microseconds(7)).unwrap_err();
        let step = error.step().unwrap();
        assert_eq!(step.consumed_time(), microseconds(3));
        assert_eq!(step.remaining_time(), microseconds(4));
        assert_eq!(step.snapshot().commanded_position(), &position(1.0));
        assert_eq!(step.snapshot().active_primitive(), None);
        assert!(matches!(
            step.events(),
            [
                ExecutionEvent::PrimitiveStarted { .. },
                ExecutionEvent::PrimitiveCompleted { primitive_id: completed, .. },
                ExecutionEvent::PrimitiveStarted { .. },
                ExecutionEvent::PrimitiveFaulted { primitive_id: faulted, .. },
            ] if *completed == first && *faulted == failed
        ));
        let fault = executor.fault().unwrap();
        assert_eq!(fault.code.as_str(), "example.lifecycle.failure");
        assert_eq!(fault.source.as_str(), "primitive");
        assert_eq!(fault.primitive_id, Some(failed));
        assert_eq!(fault.execution_time, microseconds(3));
        assert!(
            fault
                .source()
                .unwrap()
                .downcast_ref::<std::io::Error>()
                .is_some()
        );
        assert_eq!(executor.state(), ExecutionState::Faulted);
        assert_eq!(executor.pending_count(), 1);
        assert!(executor.start().is_err());
        assert!(executor.tick(microseconds(1)).is_err());

        executor.reset().unwrap();
        assert!(executor.fault().is_none());
        assert_eq!(executor.pending_count(), 0);
        assert_eq!(executor.state(), ExecutionState::Idle);
        assert_eq!(executor.snapshot().commanded_position(), &position(1.0));
        assert_eq!(executor.snapshot().execution_time(), microseconds(3));
        assert_eq!(executor.enqueue(Instant).unwrap().value(), 3);
        executor.start().unwrap();
        assert_eq!(
            executor.tick(Duration::ZERO).unwrap().snapshot().state(),
            ExecutionState::Completed
        );
        let calls = failed_calls.borrow();
        assert_eq!(
            calls.iter().map(|(event, _)| *event).collect::<Vec<_>>(),
            expected_failed_calls
        );
        assert_eq!(calls.last(), Some(&("abort", microseconds(3))));
        if phase == Failure::Finalize {
            assert_eq!(calls.get(2), Some(&("finalize", microseconds(6))));
        }
    }
}

/**
 * Cancel paused execution explicitly and discard the queue without finalizing anything.
 */
#[test]
fn reset_aborts_paused_primitive_and_clears_pending_work() {
    let calls = RefCell::new(Vec::new());
    let mut executor = MotionExecutor::new(position(0.0)).unwrap();
    executor
        .enqueue(Observed {
            calls: &calls,
            failure: None,
            remaining: microseconds(10),
            target: Some(position(1.0)),
        })
        .unwrap();
    executor.enqueue(Instant).unwrap();
    executor.start().unwrap();
    executor.tick(microseconds(4)).unwrap();
    executor.pause().unwrap();
    executor.clear_pending();
    assert!(executor.snapshot().active_primitive().is_some());
    executor.enqueue(Instant).unwrap();
    executor.reset().unwrap();
    assert_eq!(executor.pending_count(), 0);
    assert_eq!(executor.snapshot().commanded_position(), &position(1.0));
    assert_eq!(
        calls.borrow().as_slice(),
        [
            ("initialize", microseconds(0)),
            ("tick", microseconds(0)),
            ("abort", microseconds(4)),
        ]
    );
}

/**
 * Yield on a pathological range of instantaneous completions and preserve the original budget.
 */
#[test]
fn excessive_zero_time_work_yields_unused_time() {
    let mut executor = MotionExecutor::new(position(0.0)).unwrap();
    for _ in 0..1_025 {
        executor.enqueue(Instant).unwrap();
    }
    executor.start().unwrap();
    let budget = microseconds(1_000);
    let partial = executor.tick(budget).unwrap();
    assert_eq!(partial.consumed_time(), Duration::ZERO);
    assert_eq!(partial.remaining_time(), budget);
    assert_eq!(partial.snapshot().pending_count(), 1);
    assert_eq!(partial.events().len(), 2_048);
    assert_eq!(partial.snapshot().state(), ExecutionState::Running);
    let final_step = executor.tick(partial.remaining_time()).unwrap();
    assert_eq!(final_step.snapshot().state(), ExecutionState::Completed);
    assert_eq!(final_step.remaining_time(), budget);
}

/**
 * Catch checked clock overflow without changing the last representable time.
 */
#[test]
fn overflow_preserves_the_last_representable_clock() {
    let calls = RefCell::new(Vec::new());
    let mut executor = MotionExecutor::new(position(0.0)).unwrap();
    for duration in [Duration::MAX, Duration::from_nanos(1)] {
        executor
            .enqueue(Observed {
                calls: &calls,
                failure: None,
                remaining: duration,
                target: None,
            })
            .unwrap();
    }
    executor.start().unwrap();
    assert_eq!(
        executor
            .tick(Duration::MAX)
            .unwrap()
            .snapshot()
            .execution_time(),
        Duration::MAX
    );
    let error = executor.tick(Duration::from_nanos(1)).unwrap_err();
    assert_eq!(
        error.fault().unwrap().code.as_str(),
        "boundless.execution.time_overflow"
    );
    assert_eq!(error.step().unwrap().consumed_time(), Duration::ZERO);
    assert_eq!(executor.snapshot().execution_time(), Duration::MAX);
}
