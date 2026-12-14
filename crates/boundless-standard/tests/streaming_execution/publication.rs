use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::{
    AdaptiveWindow, FixedWindow, SCurveMotionLaw, TrapezoidalProfileGenerator,
};

use super::fixtures::{CAPACITIES, Machine, TICK, tick, velocity};

/**
 * Replace a braking tail while a jerk-limited movement is active, then run
 * through the retained and replacement movements in the same prepared tick.
 */
#[test]
fn replacement_retains_active_motion_and_runs_to_rest_without_heap_traffic() {
    let machine = Machine::new(Some(64.0));
    let policy = FixedWindow { blocks: 1 };
    let mut stream = machine.stream(machine.executor(), &SCurveMotionLaw, &policy, 4, CAPACITIES);
    assert_eq!(stream.push(machine.block(0.0, 10.0)).unwrap(), 0);
    assert_eq!(stream.push(machine.block(10.0, 20.0)).unwrap(), 1);
    assert!(stream.service().unwrap());

    let first_id = stream.primitive_id(0).unwrap();
    let old_tail_id = stream.primitive_id(1).unwrap();
    let first = stream.movement(0).unwrap();
    let first_duration = first.duration();
    let first_exit = velocity(first, first_duration);
    let active_sample = first.sample_at(2 * TICK).unwrap();
    assert!(first_exit > 0.0);
    let old_tail = stream.movement(1).unwrap();
    assert_eq!(velocity(old_tail, old_tail.duration()), 0.0);

    let step = tick(&mut stream, TICK);
    assert_eq!(step.active_primitive(), Some(first_id));
    assert_eq!(step.primitive_elapsed_time(), Some(TICK));
    assert_eq!(
        step.events(),
        [PreparedEvent::PrimitiveStarted {
            primitive_id: first_id,
            execution_time: Duration::ZERO,
        }]
    );

    assert_eq!(stream.push(machine.block(20.0, 30.0)).unwrap(), 2);
    assert!(stream.stage().unwrap());
    assert_eq!(stream.published(), 2);
    assert_eq!(stream.primitive_id(1), Some(old_tail_id));
    stream.publish().unwrap();
    assert_eq!(stream.published(), 3);
    assert_eq!(stream.primitive_id(0), Some(first_id));
    assert_eq!(stream.movement(0).unwrap().duration(), first_duration);
    assert_eq!(
        [0, 1, 2].map(|index| stream.source_id(index)),
        [Some(0), Some(1), Some(2)]
    );
    let second_id = stream.primitive_id(1).unwrap();
    let third_id = stream.primitive_id(2).unwrap();
    assert_ne!(second_id, old_tail_id);
    let second = stream.movement(1).unwrap();
    let third = stream.movement(2).unwrap();
    let second_end = first_duration + second.duration();
    let end = second_end + third.duration();
    let second_exit = velocity(second, second.duration());
    assert!(second_exit > 0.0);
    let continuity = Tolerance::new(0.0, 64.0 * Scalar::EPSILON).unwrap();
    assert!(continuity.matches(first_exit, velocity(second, Duration::ZERO)));
    assert!(continuity.matches(second_exit, velocity(third, Duration::ZERO)));
    assert_eq!(velocity(third, third.duration()), 0.0);

    let step = tick(&mut stream, TICK);
    assert_eq!(step.active_primitive(), Some(first_id));
    assert_eq!(step.primitive_elapsed_time(), Some(2 * TICK));
    assert!(step.events().is_empty());
    assert_eq!(step.commanded_position(), active_sample.position());
    assert_eq!(
        step.commanded_velocity().unwrap().axis_velocities(),
        active_sample
            .commanded_velocity()
            .unwrap()
            .axis_velocities(),
    );

    let step = tick(&mut stream, end - 2 * TICK + TICK);
    assert_eq!(step.outcome(), PreparedOutcome::Complete);
    assert_eq!(step.state(), ExecutionState::Completed);
    assert_eq!(step.execution_time(), end);
    assert_eq!(step.remaining_time(), TICK);
    assert_eq!(
        step.events(),
        [
            PreparedEvent::PrimitiveCompleted {
                primitive_id: first_id,
                execution_time: first_duration
            },
            PreparedEvent::PrimitiveStarted {
                primitive_id: second_id,
                execution_time: first_duration
            },
            PreparedEvent::PrimitiveCompleted {
                primitive_id: second_id,
                execution_time: second_end
            },
            PreparedEvent::PrimitiveStarted {
                primitive_id: third_id,
                execution_time: second_end
            },
            PreparedEvent::PrimitiveCompleted {
                primitive_id: third_id,
                execution_time: end
            },
            PreparedEvent::ExecutionCompleted {
                execution_time: end
            },
        ]
    );
    for (index, position) in [(0, 10.0), (2, 20.0), (4, 30.0)] {
        assert_eq!(
            step.completion_position(index).unwrap().as_slice(),
            [position]
        );
    }
    assert_eq!(step.commanded_position().as_slice(), [30.0]);
    assert_eq!(stream.reclaim(), 3);
}

/**
 * Append through a committed stop with its pending identity and profile intact.
 */
#[test]
fn replacement_retains_pending_committed_identity() {
    let machine = Machine::new(None);
    let policy = AdaptiveWindow {
        target_horizon: Duration::from_secs(60),
        commit_horizon: Duration::from_secs(30),
    };
    let mut stream = machine.stream(
        machine.executor(),
        &TrapezoidalProfileGenerator,
        &policy,
        4,
        CAPACITIES,
    );
    stream.push(machine.block(0.0, 10.0)).unwrap();
    stream.push(machine.block(10.0, 20.0)).unwrap();
    assert!(stream.service().unwrap());
    let first_duration = stream.movement(0).unwrap().duration();
    let committed_id = stream.primitive_id(1).unwrap();
    let committed_duration = stream.movement(1).unwrap().duration();

    let step = tick(&mut stream, first_duration);
    assert_eq!(step.state(), ExecutionState::Running);
    assert_eq!(step.active_primitive(), None);
    assert_eq!(step.commanded_position().as_slice(), [10.0]);
    assert_eq!(stream.reclaim(), 1);

    assert_eq!(stream.push(machine.block(20.0, 30.0)).unwrap(), 2);
    assert!(stream.service().unwrap());
    assert_eq!(stream.source_id(0), Some(1));
    assert_eq!(stream.primitive_id(0), Some(committed_id));
    let committed = stream.movement(0).unwrap();
    assert_eq!(committed.duration(), committed_duration);
    assert_eq!(velocity(committed, committed_duration), 0.0);
    assert_eq!(velocity(stream.movement(1).unwrap(), Duration::ZERO), 0.0);

    let step = tick(&mut stream, committed_duration);
    assert_eq!(
        step.events(),
        [
            PreparedEvent::PrimitiveStarted {
                primitive_id: committed_id,
                execution_time: first_duration
            },
            PreparedEvent::PrimitiveCompleted {
                primitive_id: committed_id,
                execution_time: first_duration + committed_duration
            },
        ]
    );
    assert_eq!(step.commanded_position().as_slice(), [20.0]);
}

/**
 * Reject a candidate that was staged before the executor claimed its first move.
 */
#[test]
fn activation_makes_staged_replacement_stale_and_preserves_original_stop() {
    let machine = Machine::new(None);
    let policy = FixedWindow { blocks: 1 };
    let mut stream = machine.stream(
        machine.executor(),
        &TrapezoidalProfileGenerator,
        &policy,
        4,
        CAPACITIES,
    );
    stream.push(machine.block(0.0, 10.0)).unwrap();
    assert!(stream.service().unwrap());
    let id = stream.primitive_id(0).unwrap();
    let duration = stream.movement(0).unwrap().duration();

    stream.push(machine.block(10.0, 20.0)).unwrap();
    assert!(stream.stage().unwrap());
    assert_eq!(tick(&mut stream, TICK).active_primitive(), Some(id));
    assert!(matches!(stream.publish(), Err(StreamingError::Stale)));
    assert_eq!(stream.published(), 1);
    assert_eq!(stream.primitive_id(0), Some(id));
    assert_eq!(stream.stats().publications, 1);
    assert_eq!(velocity(stream.movement(0).unwrap(), duration), 0.0);

    let step = tick(&mut stream, duration);
    assert_eq!(
        step.events(),
        [
            PreparedEvent::PrimitiveCompleted {
                primitive_id: id,
                execution_time: duration
            },
            PreparedEvent::ExecutionCompleted {
                execution_time: duration
            },
        ]
    );
    assert_eq!(step.commanded_position().as_slice(), [10.0]);
    assert_eq!(step.remaining_time(), TICK);

    assert!(stream.service().unwrap());
    assert_eq!(stream.source_id(0), Some(1));
    assert_eq!(velocity(stream.movement(0).unwrap(), Duration::ZERO), 0.0);
}
