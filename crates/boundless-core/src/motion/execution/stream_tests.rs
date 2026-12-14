use std::{rc::Rc, time::Duration};

use crate::{
    AxisSpace, ExecutionCapacities, ExecutionState, LinearPath, MotionExecutor, MotionProfile,
    PreparationError, PreparedEvent, PreparedOutcome, ProfileError, ProfileSample, StreamingError,
    TimedMovement,
};

use super::stream_primitive::StreamPrimitive;

const MOVEMENT_TIME: Duration = Duration::from_millis(2);
const CAPACITIES: ExecutionCapacities = ExecutionCapacities {
    events: 7,
    proposals: 1,
    retirements: 2,
    transitions: 3,
    velocity: true,
};

struct RestToRest;

impl MotionProfile for RestToRest {
    /**
     * Use the same short duration for each test movement.
     */
    fn duration(&self) -> Duration {
        MOVEMENT_TIME
    }

    /**
     * Sample cubic progress with exactly zero velocity at both ends.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        if elapsed > MOVEMENT_TIME {
            return Err(ProfileError::ElapsedOutOfRange {
                elapsed,
                duration: MOVEMENT_TIME,
            });
        }
        let fraction = elapsed.as_secs_f64() / MOVEMENT_TIME.as_secs_f64();
        let progress = fraction * fraction * (3. - 2. * fraction);
        let velocity = 6. * fraction * (1. - fraction) / MOVEMENT_TIME.as_secs_f64();
        Ok(ProfileSample::new(progress, Some(velocity), None, None))
    }
}

/**
 * Compose a timed affine movement in the test stream's axis space.
 */
fn movement(axes: &AxisSpace, start: f64, target: f64) -> Rc<TimedMovement> {
    let path = LinearPath::new(
        axes.position([start]).unwrap(),
        axes.position([target]).unwrap(),
    )
    .unwrap();
    Rc::new(TimedMovement::with_profile(path, RestToRest).unwrap())
}

/**
 * Require preparation even on an empty queue, before allocating identities.
 */
#[test]
fn replacement_requires_preparation() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let mut executor = MotionExecutor::new(axes.position([0.]).unwrap()).unwrap();
    let next = movement(&axes, 0., 1.);
    assert!(matches!(
        executor.stream_replace(None, 0, 0, vec![next.clone()]),
        Err(StreamingError::Preparation(PreparationError::NotPrepared))
    ));
    assert_eq!(executor.pending_count(), 0);
    executor.prepare(CAPACITIES).unwrap();
    let (ids, _) = executor.stream_replace(None, 0, 0, vec![next]).unwrap();
    assert_eq!(ids[0].value(), 0);
}

/**
 * Replace the future suffix while retaining an active movement and a queued
 * successor, then cross the splice without repreparing or losing events.
 */
#[test]
fn stale_replacements_preserve_the_prepared_prefix_and_next_identity() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let mut executor = MotionExecutor::new(axes.position([0.]).unwrap()).unwrap();
    executor.prepare(CAPACITIES).unwrap();
    let middle = movement(&axes, 1., 2.);
    let old_tail = movement(&axes, 2., 3.);
    let middle_owner = Rc::downgrade(&middle);
    let old_tail_owner = Rc::downgrade(&old_tail);
    let (ids, _) = executor
        .stream_replace(None, 0, 0, vec![movement(&axes, 0., 1.), middle, old_tail])
        .unwrap();
    executor.start().unwrap();
    let half = MOVEMENT_TIME / 2;
    let prefix = executor.tick_prepared(half).unwrap();
    assert_eq!(prefix.active_primitive(), Some(ids[0]));
    assert_eq!(prefix.active_primitive_name(), Some(StreamPrimitive::NAME));
    for (active, pending, retain) in [(None, 2, 1), (Some(ids[0]), 1, 1), (Some(ids[0]), 2, 3)] {
        assert!(matches!(
            executor.stream_replace(active, pending, retain, vec![movement(&axes, 2., 5.)]),
            Err(StreamingError::Stale)
        ));
        assert_eq!(executor.stream_active(), Some(ids[0]));
        assert_eq!(executor.pending_count(), 2);
        assert_eq!(executor.stream_position().as_slice(), [0.5]);
        assert_eq!(executor.stream_time(), half);
        assert!(old_tail_owner.upgrade().is_some());
    }

    let (replacements, _) = executor
        .stream_replace(Some(ids[0]), 2, 1, vec![movement(&axes, 2., 5.)])
        .unwrap();
    assert_eq!(replacements.len(), 1);
    let replacement = replacements[0];
    assert_eq!(replacement.value(), ids[2].value() + 1);
    assert!(old_tail_owner.upgrade().is_none());
    let boundary = executor.tick_prepared(half).unwrap();
    assert_eq!(boundary.active_primitive(), None);
    assert_eq!(
        boundary.events(),
        &[PreparedEvent::PrimitiveCompleted {
            primitive_id: ids[0],
            execution_time: MOVEMENT_TIME,
        }]
    );

    let step = executor.tick_prepared(2 * MOVEMENT_TIME).unwrap();
    assert_eq!(step.outcome(), PreparedOutcome::RetirementCapacity);
    assert_eq!(step.consumed_time(), MOVEMENT_TIME);
    assert_eq!(step.remaining_time(), MOVEMENT_TIME);
    assert_eq!(
        step.events(),
        &[
            PreparedEvent::PrimitiveStarted {
                primitive_id: ids[1],
                execution_time: MOVEMENT_TIME,
            },
            PreparedEvent::PrimitiveCompleted {
                primitive_id: ids[1],
                execution_time: 2 * MOVEMENT_TIME,
            },
        ]
    );
    assert_eq!(step.completion_position(1).unwrap().as_slice(), [2.]);
    let remaining = step.remaining_time();
    assert!(middle_owner.upgrade().is_some());
    assert_eq!(executor.reclaim_retired(), 2);
    assert!(middle_owner.upgrade().is_none());

    let end = executor.tick_prepared(remaining).unwrap();
    assert_eq!(end.state(), ExecutionState::Completed);
    assert_eq!(end.commanded_position().as_slice(), [5.]);
    assert_eq!(end.execution_time(), 3 * MOVEMENT_TIME);
    assert_eq!(end.remaining_time(), Duration::ZERO);
    assert_eq!(
        end.events(),
        &[
            PreparedEvent::PrimitiveStarted {
                primitive_id: replacement,
                execution_time: 2 * MOVEMENT_TIME,
            },
            PreparedEvent::PrimitiveCompleted {
                primitive_id: replacement,
                execution_time: 3 * MOVEMENT_TIME,
            },
            PreparedEvent::ExecutionCompleted {
                execution_time: 3 * MOVEMENT_TIME,
            },
        ]
    );
}

/**
 * Refuse to cut a started legacy group, including between its active members.
 */
#[test]
fn replacement_preserves_protected_group_at_exact_boundary() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let mut executor = MotionExecutor::new(axes.position([0.]).unwrap()).unwrap();
    let ids = executor
        .enqueue_group([
            StreamPrimitive::new(movement(&axes, 0., 1.)),
            StreamPrimitive::new(movement(&axes, 1., 2.)),
        ])
        .unwrap();
    executor.prepare(CAPACITIES).unwrap();
    executor.start().unwrap();
    assert_eq!(
        executor
            .tick_prepared(MOVEMENT_TIME)
            .unwrap()
            .active_primitive(),
        None
    );
    assert!(matches!(
        executor.stream_replace(None, 1, 0, vec![movement(&axes, 1., 3.)]),
        Err(StreamingError::Stale)
    ));
    executor.clear_pending();
    assert_eq!(executor.pending_count(), 1);
    let end = executor.tick_prepared(MOVEMENT_TIME / 2).unwrap();
    assert_eq!(end.active_primitive(), Some(ids[1]));
    assert_eq!(end.active_primitive_name(), Some(StreamPrimitive::NAME));
    assert_eq!(end.commanded_position().as_slice(), [1.5]);
}
