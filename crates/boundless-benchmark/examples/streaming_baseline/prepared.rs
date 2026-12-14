//! Prepared executor measurements with one interior tick and one boundary probe per movement.

use std::hint::black_box;
use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::TimedMovementPrimitive;
use serde_json::json;

use super::fixture::Case;
use super::{Mode, Observation, Result, emit, heap, latency};

const WARMUP_MOVEMENTS: usize = 32;
const CAPACITIES: ExecutionCapacities = ExecutionCapacities {
    events: 5,
    proposals: 1,
    retirements: 2,
    transitions: 2,
    velocity: true,
};

/**
 * Observe borrowed results inside the operation, preserving the returned view for verification.
 */
fn tick<'step>(
    executor: &'step mut MotionExecutor<'_>,
    budget: Duration,
) -> std::result::Result<PreparedStep<'step>, PreparationError> {
    let step = executor.tick_prepared(black_box(budget))?;
    black_box(step.commanded_position().as_slice());
    black_box(step.commanded_velocity());
    black_box(step.events());
    Ok(step)
}

/**
 * Ensure a measured tick ran normally and preserved exact budget accounting.
 */
fn check(step: &PreparedStep<'_>, budget: Duration, consumed: Duration) {
    assert_eq!(step.outcome(), PreparedOutcome::Complete);
    assert_eq!(step.consumed_time(), consumed);
    assert_eq!(step.remaining_time(), budget - consumed);
    assert!(step.fault().is_none());
}

/**
 * Record a timed sample after warmup or verify a zero-activity heap probe.
 */
fn record(observation: Observation, sample: bool, timings: &mut Vec<u64>) {
    match observation {
        Observation::Timing(ns) if sample => timings.push(ns),
        Observation::Timing(_) => (),
        Observation::Allocations(heap) => assert!(
            heap == heap::Heap::default(),
            "prepared tick performed heap activity"
        ),
    }
}

/**
 * Measure queue setup, preparation and representative ticks through real motion.
 */
pub(super) fn run(case: Case, mode: Mode, plan: &MotionPlan) -> Result<()> {
    let (built, publication) = mode.measure(|| -> Result<_> {
        let mut executor = MotionExecutor::new(plan.movements()[0].start().clone())?;
        let ids = TimedMovementPrimitive::enqueue_plan(&mut executor, plan)?;
        Ok((executor, ids))
    });
    let (mut executor, ids) = built?;
    let (prepared, reservation) = mode.measure(|| executor.prepare(CAPACITIES));
    prepared?;
    executor.start()?;
    let (activation, activation_observation) = mode.measure(|| tick(&mut executor, Duration::ZERO));
    let activation = activation?;
    check(&activation, Duration::ZERO, Duration::ZERO);
    assert_eq!(
        activation.events(),
        &[PreparedEvent::PrimitiveStarted {
            primitive_id: ids[0],
            execution_time: Duration::ZERO,
        }]
    );
    let shortest = plan
        .movements()
        .iter()
        .map(TimedMovement::duration)
        .min()
        .unwrap();
    let cycle = (shortest / 8).min(Duration::from_millis(1));
    assert!(cycle >= Duration::from_nanos(2));
    let tail = cycle / 2;
    let warmup = WARMUP_MOVEMENTS.min(ids.len() / 4);
    let mut steady = Vec::new();
    let mut crossing = Vec::new();
    if mode == Mode::Timing {
        steady.reserve_exact(ids.len());
        crossing.reserve_exact(ids.len());
    }
    let mut elapsed = Duration::ZERO;
    let mut reclaimed = 0;
    let mut terminal = None;
    for (index, &end) in plan.end_times().iter().enumerate() {
        let sample = index >= warmup;
        let (step, observation) = mode.measure(|| tick(&mut executor, cycle));
        let step = step?;
        check(&step, cycle, cycle);
        elapsed += cycle;
        assert_eq!(step.execution_time(), elapsed);
        assert_eq!(step.state(), ExecutionState::Running);
        assert_eq!(step.active_primitive(), Some(ids[index]));
        assert!(step.events().is_empty());
        assert!(step.commanded_velocity().is_some());
        record(observation, sample, &mut steady);

        let skip = end - elapsed - tail;
        let step = tick(&mut executor, skip)?;
        check(&step, skip, skip);
        assert!(step.events().is_empty());
        let (step, observation) = mode.measure(|| tick(&mut executor, cycle));
        let step = step?;
        assert_eq!(
            step.completion_position(0),
            Some(plan.movements()[index].target())
        );
        let completion = PreparedEvent::PrimitiveCompleted {
            primitive_id: ids[index],
            execution_time: end,
        };
        if let Some(&next_id) = ids.get(index + 1) {
            check(&step, cycle, cycle);
            elapsed = end + cycle - tail;
            assert_eq!(step.execution_time(), elapsed);
            assert_eq!(step.active_primitive(), Some(next_id));
            assert_eq!(
                step.events(),
                &[
                    completion,
                    PreparedEvent::PrimitiveStarted {
                        primitive_id: next_id,
                        execution_time: end
                    }
                ]
            );
            record(observation, sample, &mut crossing);
        } else {
            check(&step, cycle, tail);
            assert_eq!(step.state(), ExecutionState::Completed);
            assert_eq!(step.execution_time(), plan.duration());
            assert_eq!(
                step.events(),
                &[
                    completion,
                    PreparedEvent::ExecutionCompleted {
                        execution_time: end
                    }
                ]
            );
            terminal = Some(observation.report());
            record(observation, false, &mut crossing);
        }
        reclaimed += executor.reclaim_retired();
    }
    assert_eq!(reclaimed, case.blocks);
    let measurement = match mode {
        Mode::Timing => {
            json!({"steady": latency(&mut steady), "boundary": latency(&mut crossing), "warmup_movements": warmup})
        }
        Mode::Allocations => {
            assert!(
                matches!(activation_observation, Observation::Allocations(heap) if heap == heap::Heap::default())
            );
            json!({"steady_verified_ticks": ids.len(), "boundary_verified_ticks": ids.len() - 1,
                "allocations": 0, "reallocations": 0, "deallocations": 0})
        }
    };
    emit(
        json!({"schema": 1, "case": case, "variant": "batch", "phase": "prepared",
        "mode": if mode == Mode::Timing { "timing" } else { "allocations" },
        "cycle_ns": cycle.as_nanos(), "trajectory_ns": plan.duration().as_nanos(),
        "enqueue_and_executor": publication.report(), "prepare": reservation.report(),
        "activation": activation_observation.report(), "terminal_tick": terminal,
        "measurement": measurement}),
    )
}
