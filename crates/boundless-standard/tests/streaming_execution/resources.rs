use std::{cell::Cell, time::Duration};

use boundless_sdk::prelude::*;
use boundless_standard::{FixedWindow, PositionLimitValidator, TrapezoidalProfileGenerator};

use super::fixtures::{CAPACITIES, Machine, TICK, tick, velocity};

#[derive(Default)]
struct ValidationProbe {
    preparations: Cell<usize>,
    proposals: Cell<usize>,
}

impl MotionValidator for &ValidationProbe {
    /**
     * Streaming ticks must use the prepared callback.
     */
    fn validate(
        &self,
        _context: &ValidationContext<'_>,
        _proposal: &ProposedMotion<'_>,
    ) -> Result<(), ValidationError> {
        panic!("expected prepared validation")
    }

    /**
     * Count initial preparation and any subsequent workspace rebuild.
     */
    fn prepare(&mut self) {
        self.preparations.set(self.preparations.get() + 1);
    }

    /**
     * Record each proposal that reaches this position in the validator chain.
     */
    fn validate_prepared(
        &mut self,
        _context: &ValidationContext<'_>,
        _proposal: &ProposedMotion<'_>,
    ) -> Result<(), ValidationError> {
        self.proposals.set(self.proposals.get() + 1);
        Ok(())
    }
}

/**
 * Preserve the accepted prefix when a replacement faults in the prepared validator.
 */
#[test]
fn validator_fault_on_replacement_preserves_position_time_and_diagnostic() {
    let machine = Machine::new(None);
    let limits = AxisLimits::builder(machine.axes.clone())
        .axis("X", AxisLimit::new(None, Some(10.0)).unwrap())
        .build()
        .unwrap();
    let before_limit_check = ValidationProbe::default();
    let after_limit_check = ValidationProbe::default();
    let executor = MotionExecutor::builder()
        .initial_position(machine.axes.position([0.0]).unwrap())
        .validator(&before_limit_check)
        .validator(PositionLimitValidator::new(limits))
        .validator(&after_limit_check)
        .build()
        .unwrap();
    let policy = FixedWindow { blocks: 1 };
    let mut stream = machine.stream(
        executor,
        &TrapezoidalProfileGenerator,
        &policy,
        4,
        CAPACITIES,
    );
    stream.push(machine.block(0.0, 10.0)).unwrap();
    assert!(stream.service().unwrap());
    let first_id = stream.primitive_id(0).unwrap();
    let boundary = stream.movement(0).unwrap().duration();
    assert_eq!(tick(&mut stream, TICK).active_primitive(), Some(first_id));

    stream.push(machine.block(10.0, 20.0)).unwrap();
    assert!(stream.service().unwrap());
    let rejected_id = stream.primitive_id(1).unwrap();
    let rejected_duration = stream.movement(1).unwrap().duration();
    let step = tick(&mut stream, boundary - TICK + rejected_duration);
    assert_eq!(step.outcome(), PreparedOutcome::Faulted);
    assert_eq!(step.state(), ExecutionState::Faulted);
    assert_eq!(step.execution_time(), boundary);
    assert_eq!(step.consumed_time(), boundary - TICK);
    assert_eq!(step.remaining_time(), rejected_duration);
    assert_eq!(step.commanded_position().as_slice(), [10.0]);
    assert_eq!(step.completion_position(0).unwrap().as_slice(), [10.0]);
    assert_eq!(
        step.events(),
        [
            PreparedEvent::PrimitiveCompleted {
                primitive_id: first_id,
                execution_time: boundary
            },
            PreparedEvent::PrimitiveStarted {
                primitive_id: rejected_id,
                execution_time: boundary
            },
            PreparedEvent::PrimitiveFaulted {
                primitive_id: rejected_id,
                execution_time: boundary
            },
        ]
    );
    let fault = step.fault().unwrap();
    assert_eq!(fault.primitive_id, Some(rejected_id));
    assert_eq!(fault.execution_time, boundary);
    assert_eq!(fault.code.as_str(), "boundless.axis.position_limit");
    let violation = fault.details.position_violation().unwrap();
    assert_eq!(violation.axis_name, "X");
    assert_eq!(violation.boundary, AxisLimitBoundary::Maximum);
    assert_eq!(violation.value, 20.0);
    assert_eq!(violation.bound, 10.0);
    assert_eq!(before_limit_check.preparations.get(), 1);
    assert_eq!(after_limit_check.preparations.get(), 1);
    assert_eq!(before_limit_check.proposals.get(), 3);
    assert_eq!(after_limit_check.proposals.get(), 2);
    assert!(matches!(
        stream.push(machine.block(20.0, 21.0)),
        Err(StreamingError::Preparation(PreparationError::InvalidState(
            ExecutionState::Faulted
        )))
    ));
}

/**
 * Yield before activating the next published entry and retry its exact remaining budget.
 */
#[test]
fn prepared_capacity_stops_preserve_published_work_and_time() {
    let machine = Machine::new(None);
    let policy = FixedWindow { blocks: 1 };
    for (capacities, expected) in [
        (
            ExecutionCapacities {
                events: 3,
                ..CAPACITIES
            },
            PreparedOutcome::EventCapacity,
        ),
        (
            ExecutionCapacities {
                retirements: 1,
                ..CAPACITIES
            },
            PreparedOutcome::RetirementCapacity,
        ),
        (
            ExecutionCapacities {
                transitions: 1,
                ..CAPACITIES
            },
            PreparedOutcome::TransitionLimit,
        ),
    ] {
        let mut stream = machine.stream(
            machine.executor(),
            &TrapezoidalProfileGenerator,
            &policy,
            4,
            capacities,
        );
        stream.push(machine.block(0.0, 10.0)).unwrap();
        stream.push(machine.block(10.0, 20.0)).unwrap();
        assert!(stream.service().unwrap());
        let first = stream.primitive_id(0).unwrap();
        let second = stream.primitive_id(1).unwrap();
        let boundary = stream.movement(0).unwrap().duration();
        let second_duration = stream.movement(1).unwrap().duration();
        let end = boundary + second_duration;
        let step = tick(&mut stream, end + TICK);
        assert_eq!(step.outcome(), expected);
        assert_eq!(step.state(), ExecutionState::Running);
        assert_eq!(step.execution_time(), boundary);
        assert_eq!(step.active_primitive(), None);
        assert_eq!(step.pending_count(), 1);
        assert_eq!(step.completion_position(1).unwrap().as_slice(), [10.0]);
        assert_eq!(
            step.events(),
            [
                PreparedEvent::PrimitiveStarted {
                    primitive_id: first,
                    execution_time: Duration::ZERO
                },
                PreparedEvent::PrimitiveCompleted {
                    primitive_id: first,
                    execution_time: boundary
                },
            ]
        );
        let remaining = step.remaining_time();
        assert_eq!(remaining, second_duration + TICK);
        if expected == PreparedOutcome::RetirementCapacity {
            let blocked = tick(&mut stream, remaining);
            assert_eq!(blocked.outcome(), expected);
            assert!(blocked.events().is_empty());
            assert_eq!(blocked.execution_time(), boundary);
            assert_eq!(blocked.remaining_time(), remaining);
            assert_eq!(stream.reclaim(), 1);
            assert_eq!(stream.primitive_id(0), Some(second));
            assert_eq!(stream.source_id(0), Some(1));
        }

        let step = tick(&mut stream, remaining);
        assert_eq!(step.outcome(), PreparedOutcome::Complete);
        assert_eq!(step.state(), ExecutionState::Completed);
        assert_eq!(step.commanded_position().as_slice(), [20.0]);
        assert_eq!(step.remaining_time(), TICK);
        assert_eq!(
            step.events(),
            [
                PreparedEvent::PrimitiveStarted {
                    primitive_id: second,
                    execution_time: boundary
                },
                PreparedEvent::PrimitiveCompleted {
                    primitive_id: second,
                    execution_time: end
                },
                PreparedEvent::ExecutionCompleted {
                    execution_time: end
                },
            ]
        );
    }
}

/**
 * Distinguish a drained queue, a synchronization barrier, and permanent completion.
 */
#[test]
fn starvation_barrier_and_finish_preserve_the_clock_and_source_order() {
    let machine = Machine::new(None);
    let policy = FixedWindow { blocks: 1 };
    let mut stream = machine.stream(
        machine.executor(),
        &TrapezoidalProfileGenerator,
        &policy,
        1,
        CAPACITIES,
    );
    assert_eq!(stream.state(), ExecutionState::Idle);
    assert!(stream.is_empty());
    assert_eq!(stream.push(machine.block(0.0, 10.0)).unwrap(), 0);
    assert!(stream.service().unwrap());
    assert_eq!(stream.remaining_capacity(), 0);
    assert!(matches!(
        stream.push(machine.block(10.0, 20.0)),
        Err(StreamingError::Full)
    ));

    stream.starve().unwrap();
    let first_duration = stream.movement(0).unwrap().duration();
    let step = tick(&mut stream, first_duration + TICK);
    assert_eq!(step.state(), ExecutionState::Completed);
    assert_eq!(step.remaining_time(), TICK);
    assert_eq!(step.commanded_position().as_slice(), [10.0]);
    assert_eq!(stream.reclaim(), 1);
    assert_eq!(stream.input_state(), StreamInput::Starved);
    assert!(!stream.is_complete());
    assert_eq!(stream.remaining_capacity(), 1);

    assert_eq!(stream.push(machine.block(10.0, 20.0)).unwrap(), 1);
    assert_eq!(stream.input_state(), StreamInput::Open);
    stream.synchronize().unwrap();
    assert_eq!(stream.input_state(), StreamInput::Synchronizing);
    assert!(matches!(
        stream.resume_input(),
        Err(StreamingError::InputClosed)
    ));
    assert!(matches!(
        stream.push(machine.block(20.0, 30.0)),
        Err(StreamingError::InputClosed)
    ));
    assert!(stream.service().unwrap());
    let middle = stream.movement(0).unwrap();
    assert_eq!(velocity(middle, Duration::ZERO), 0.0);
    assert_eq!(velocity(middle, middle.duration()), 0.0);
    let middle_duration = middle.duration();
    let step = tick(&mut stream, middle_duration);
    assert_eq!(step.execution_time(), first_duration + middle_duration);
    assert_eq!(step.commanded_position().as_slice(), [20.0]);
    assert_eq!(stream.reclaim(), 1);
    assert!(!stream.is_complete());

    stream.resume_input().unwrap();
    assert_eq!(stream.push(machine.block(20.0, 30.0)).unwrap(), 2);
    stream.finish().unwrap();
    assert_eq!(stream.input_state(), StreamInput::Finished);
    assert!(matches!(
        stream.push(machine.block(30.0, 40.0)),
        Err(StreamingError::InputClosed)
    ));
    assert!(stream.service().unwrap());
    assert!(!stream.is_complete());
    let last_duration = stream.movement(0).unwrap().duration();
    let step = tick(&mut stream, last_duration);
    assert_eq!(
        step.execution_time(),
        first_duration + middle_duration + last_duration
    );
    assert_eq!(step.commanded_position().as_slice(), [30.0]);
    assert_eq!(step.state(), ExecutionState::Completed);
    assert!(!stream.is_complete());
    assert_eq!(stream.reclaim(), 1);
    assert!(stream.is_complete());
    assert!(stream.is_empty());
    assert_eq!(stream.published(), 0);
}

/**
 * A failed publication reservation leaves the old stop and ID sequence intact.
 */
#[test]
fn allocation_failure_before_queue_swap_preserves_the_old_stop() {
    let machine = Machine::new(None);
    let mut stream = machine.stream(
        machine.executor(),
        &TrapezoidalProfileGenerator,
        &FixedWindow { blocks: 1 },
        4,
        CAPACITIES,
    );
    stream.push(machine.block(0.0, 10.0)).unwrap();
    stream.service().unwrap();
    let id = stream.primitive_id(0).unwrap();
    stream.push(machine.block(10.0, 20.0)).unwrap();
    assert!(stream.stage().unwrap());
    let result = super::heap::fail_next_reservation(|| stream.publish());
    assert!(matches!(result, Err(StreamingError::Capacity)));
    assert_eq!(stream.published(), 1);
    assert_eq!(stream.primitive_id(0), Some(id));
    let old = stream.movement(0).unwrap();
    assert_eq!(velocity(old, old.duration()), 0.0);
    assert!(stream.service().unwrap());
    assert_eq!(stream.primitive_id(0).unwrap().value(), id.value() + 1);
}
