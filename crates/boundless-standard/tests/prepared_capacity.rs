use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::{Dwell, LinearMovement, PositionLimitValidator, TimedMovementPrimitive};

const TICK: Duration = Duration::from_millis(1);
const FULL: ExecutionCapacities = ExecutionCapacities {
    events: 5,
    proposals: 1,
    retirements: 2,
    transitions: 2,
    velocity: true,
};

/**
 * Queue a protected pair with independently owned movement resources.
 */
fn pair() -> MotionExecutor<'static> {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let point = |x| axes.position([x]).unwrap();
    let mut executor = MotionExecutor::new(point(0.)).unwrap();
    executor
        .enqueue_group([0., 1.].map(|x| {
            let line = LinearPath::new(point(x), point(x + 1.)).unwrap();
            TimedMovementPrimitive::new(TimedMovement::new(line, TICK).unwrap())
        }))
        .unwrap();
    executor
}

/**
 * Stop before the second activation, then resume at the exact logical boundary.
 */
#[test]
fn recoverable_limits_preserve_the_protected_suffix() {
    for (limits, reason) in [
        (
            ExecutionCapacities { events: 3, ..FULL },
            PreparedOutcome::EventCapacity,
        ),
        (
            ExecutionCapacities {
                retirements: 1,
                ..FULL
            },
            PreparedOutcome::RetirementCapacity,
        ),
        (
            ExecutionCapacities {
                transitions: 1,
                ..FULL
            },
            PreparedOutcome::TransitionLimit,
        ),
    ] {
        let mut executor = pair();
        executor.enqueue(Dwell::new(TICK).unwrap()).unwrap();
        executor.prepare(limits).unwrap();
        executor.start().unwrap();
        let step = executor.tick_prepared(3 * TICK).unwrap();
        assert_eq!(step.outcome(), reason);
        assert_eq!(step.events().len(), 2);
        assert_eq!(step.completion_position(1).unwrap().as_slice(), [1.]);
        assert_eq!(step.commanded_position().as_slice(), [1.]);
        assert_eq!(step.consumed_time(), TICK);
        let remaining = step.remaining_time();
        assert_eq!(remaining, 2 * TICK);
        executor.pause().unwrap();
        executor.clear_pending();
        assert_eq!(executor.pending_count(), 1);
        assert_eq!(
            executor.tick_prepared(remaining).unwrap().remaining_time(),
            remaining
        );
        executor.resume().unwrap();
        if reason == PreparedOutcome::RetirementCapacity {
            assert_eq!(
                executor.tick_prepared(remaining).unwrap().consumed_time(),
                Duration::ZERO
            );
            assert_eq!(executor.reclaim_retired(), 1);
        }
        let step = executor.tick_prepared(remaining).unwrap();
        assert_eq!(step.state(), ExecutionState::Completed);
        assert_eq!(step.execution_time(), 2 * TICK);
        assert_eq!(step.remaining_time(), TICK);
        assert_eq!(step.events().len(), 3);
        assert_eq!(step.commanded_position().as_slice(), [2.]);
        executor.reset().unwrap();
        assert_eq!(executor.state(), ExecutionState::Idle);
        assert_eq!(executor.pending_count(), 0);
    }
}

/**
 * Require the full terminal event set and never grow storage on exhaustion.
 */
#[test]
fn exact_and_zero_capacities() {
    for (limits, reason) in [
        (
            ExecutionCapacities { events: 0, ..FULL },
            PreparedOutcome::EventCapacity,
        ),
        (
            ExecutionCapacities {
                retirements: 0,
                ..FULL
            },
            PreparedOutcome::RetirementCapacity,
        ),
        (
            ExecutionCapacities {
                transitions: 0,
                ..FULL
            },
            PreparedOutcome::TransitionLimit,
        ),
    ] {
        let mut executor = pair();
        executor.prepare(limits).unwrap();
        executor.start().unwrap();
        for _ in 0..2 {
            let step = executor.tick_prepared(2 * TICK).unwrap();
            assert_eq!(step.outcome(), reason);
            assert_eq!(step.remaining_time(), 2 * TICK);
            assert_eq!(step.pending_count(), 2);
            assert!(step.events().is_empty());
        }
        executor.prepare(FULL).unwrap();
        let step = executor.tick_prepared(2 * TICK).unwrap();
        assert_eq!(step.events().len(), 5);
        assert_eq!(step.state(), ExecutionState::Completed);
        assert_eq!(step.completion_position(1).unwrap().as_slice(), [1.]);
        assert_eq!(step.completion_position(3).unwrap().as_slice(), [2.]);
    }
    let mut executor = pair();
    executor
        .prepare(ExecutionCapacities { events: 4, ..FULL })
        .unwrap();
    executor.start().unwrap();
    assert_eq!(
        executor.tick_prepared(2 * TICK).unwrap().outcome(),
        PreparedOutcome::EventCapacity
    );
    assert_eq!(
        executor.tick_prepared(TICK).unwrap().state(),
        ExecutionState::Completed
    );
}

struct Chain(Vec<Position>);

impl MotionPrimitive for Chain {
    /**
     * Label the application-owned validation fixture.
     */
    fn name(&self) -> &str {
        "chain"
    }
    /**
     * All waypoints have already been constructed.
     */
    fn supports_prepared(&self) -> bool {
        true
    }
    /**
     * Deliberately ignore rejection to exercise the latched submission error.
     */
    fn tick(
        &mut self,
        context: &mut ExecutionContext<'_>,
        available: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        let _ = context.command_positions_ref(&self.0);
        Ok(PrimitiveResult::completed(available))
    }
}

/**
 * An oversized chain faults before commitment. A fitting chain still checks
 * the rejected intermediate waypoint even though its final target is legal.
 */
#[test]
fn proposal_limits_do_not_truncate_validation() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let limits = AxisLimits::builder(axes.clone())
        .axis("X", AxisLimit::new(None, Some(3.)).unwrap())
        .build()
        .unwrap();
    for (proposals, middle, code) in [
        (0, 2., Some("boundless.execution.proposal_capacity")),
        (1, 2., Some("boundless.execution.proposal_capacity")),
        (2, 4., Some("boundless.axis.position_limit")),
        (2, 2., None),
    ] {
        let mut executor = MotionExecutor::builder()
            .initial_position(axes.position([0.]).unwrap())
            .validator(PositionLimitValidator::new(limits.clone()))
            .build()
            .unwrap();
        executor
            .enqueue(Chain(vec![
                axes.position([middle]).unwrap(),
                axes.position([1.]).unwrap(),
            ]))
            .unwrap();
        executor
            .prepare(ExecutionCapacities { proposals, ..FULL })
            .unwrap();
        executor.start().unwrap();
        let step = executor.tick_prepared(TICK).unwrap();
        assert_eq!(step.fault().map(|fault| fault.code.as_str()), code);
        if code.is_some() {
            assert_eq!(step.outcome(), PreparedOutcome::Faulted);
            assert_eq!(step.commanded_position().as_slice(), [0.]);
            assert_eq!(step.remaining_time(), TICK);
            assert!(step.commanded_velocity().is_none());
        } else {
            assert_eq!(step.commanded_position().as_slice(), [1.]);
            assert_eq!(step.consumed_time(), TICK);
        }
    }
}

/**
 * Reject impossible capacities, stale workspaces and activation-time planners.
 */
#[test]
fn preparation_checks_every_queued_capability() {
    let mut executor = pair();
    for limits in [
        ExecutionCapacities {
            events: usize::MAX,
            ..FULL
        },
        ExecutionCapacities {
            proposals: usize::MAX,
            ..FULL
        },
        ExecutionCapacities {
            retirements: usize::MAX,
            ..FULL
        },
    ] {
        assert_eq!(executor.prepare(limits), Err(PreparationError::Capacity));
    }
    executor.prepare(FULL).unwrap();
    let id = executor
        .enqueue(
            LinearMovement::builder()
                .axis("X", 3.)
                .timing(TICK)
                .build()
                .unwrap(),
        )
        .unwrap();
    assert_eq!(
        executor.prepare(FULL),
        Err(PreparationError::UnsupportedPrimitive(id))
    );
    executor.start().unwrap();
    assert!(matches!(
        executor.tick_prepared(TICK),
        Err(PreparationError::NotPrepared)
    ));
    assert_eq!(
        executor.tick(3 * TICK).unwrap().snapshot().state(),
        ExecutionState::Completed
    );
}

/**
 * Switch ownership modes and suppress previously enabled velocity even during pause.
 */
#[test]
fn reprepare_active_work_preserves_progress_and_respects_velocity_selection() {
    let mut executor = pair();
    executor.start().unwrap();
    let owned = executor.tick(TICK / 2).unwrap();
    assert!(owned.snapshot().commanded_velocity().is_some());
    executor.pause().unwrap();
    executor
        .prepare(ExecutionCapacities {
            velocity: false,
            ..FULL
        })
        .unwrap();
    let paused = executor.tick_prepared(TICK).unwrap();
    assert_eq!(paused.primitive_progress(), Some(0.5));
    assert!(paused.commanded_velocity().is_none());
    assert_eq!(paused.remaining_time(), TICK);
    executor.resume().unwrap();
    executor.prepare(FULL).unwrap();
    let running = executor.tick_prepared(TICK).unwrap();
    assert!(running.commanded_velocity().is_some());
    assert_eq!(running.commanded_position().as_slice(), [1.5]);
    assert_eq!(
        executor.tick(TICK / 2).unwrap().snapshot().state(),
        ExecutionState::Completed
    );
    assert_eq!(owned.snapshot().commanded_position().as_slice(), [0.5]);
}

struct Immediate;

impl MotionPrimitive for Immediate {
    /**
     * Identify an instantaneous, stationary operation.
     */
    fn name(&self) -> &str {
        "immediate"
    }

    /**
     * This fixture needs no proposal storage or external callbacks.
     */
    fn supports_prepared(&self) -> bool {
        true
    }

    /**
     * Complete without consuming any part of the caller's budget.
     */
    fn tick(
        &mut self,
        _: &mut ExecutionContext<'_>,
        _: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        Ok(PrimitiveResult::completed(Duration::ZERO))
    }
}

/**
 * Bound chains of instantaneous completions even when no time was supplied.
 */
#[test]
fn zero_time_work_stops_at_the_explicit_transition_limit() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    for budget in [Duration::ZERO, TICK] {
        let mut executor = MotionExecutor::new(axes.position([0.]).unwrap()).unwrap();
        executor
            .enqueue_group([Immediate, Immediate, Immediate])
            .unwrap();
        executor
            .prepare(ExecutionCapacities {
                events: 7,
                retirements: 3,
                proposals: 0,
                ..FULL
            })
            .unwrap();
        executor.start().unwrap();
        let prefix = executor.tick_prepared(budget).unwrap();
        assert_eq!(prefix.outcome(), PreparedOutcome::TransitionLimit);
        assert_eq!(prefix.events().len(), 4);
        assert_eq!(prefix.remaining_time(), budget);
        assert_eq!(prefix.pending_count(), 1);
        let last = executor.tick_prepared(budget).unwrap();
        assert_eq!(last.state(), ExecutionState::Completed);
        assert_eq!(last.events().len(), 3);
        assert_eq!(last.execution_time(), Duration::ZERO);
        assert_eq!(last.remaining_time(), budget);
    }
}
