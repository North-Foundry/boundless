//! Semantic equivalence between owned observations and prepared borrowed steps.

use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::{
    CircularBlendingStrategy, ForwardBackwardLookAhead, PositionLimitValidator,
    TimedMovementPrimitive, TrapezoidalProfileGenerator,
};

#[derive(Clone, Debug, PartialEq)]
struct Boundary {
    kind: u8,
    id: Option<PrimitiveId>,
    source: Option<SegmentSource>,
    time: Duration,
    position: Option<Position>,
}

#[derive(Clone, Debug, PartialEq)]
struct Run {
    ids: Vec<PrimitiveId>,
    events: Vec<Boundary>,
    position: Position,
    state: ExecutionState,
    execution_time: Duration,
    consumed_time: Duration,
    remaining_time: Duration,
}

/**
 * Plan a Cartesian corner with two straight portions joined by a fillet.
 */
fn blend_plan() -> Result<(AxisSpace, MotionPlan), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("X").linear("Y").build()?;
    let points = [[0.0, 0.0], [100.0, 0.0], [100.0, 100.0]];
    let blocks = points
        .windows(2)
        .map(|pair| {
            let path = LinearPath::new(
                axes.position(pair[0]).unwrap(),
                axes.position(pair[1]).unwrap(),
            )
            .unwrap();
            MotionBlock::new(path, FeedRate::millimeters_per_second(40.0).unwrap())
                .with_path_control(PathControl::Blend {
                    tolerance: PathTolerance::new(0.1).unwrap(),
                })
        })
        .collect::<Vec<_>>();
    let geometry = PathPlanner::plan(&blocks, &CircularBlendingStrategy)?;
    let limit = AxisKinematicLimit::default()
        .with_velocity(40.0)?
        .with_acceleration(200.0)?
        .with_deceleration(200.0)?;
    let limits = AxisKinematicLimits::new(axes.clone(), [limit, limit])?;
    let plan = MotionPlanner::new().plan_geometry(
        &geometry,
        &limits,
        &TrapezoidalProfileGenerator,
        &ForwardBackwardLookAhead,
    )?;
    Ok((axes, plan))
}

/**
 * Resolve an enqueue identity to its programmed source for comparison.
 */
fn event(
    kind: u8,
    id: Option<PrimitiveId>,
    time: Duration,
    position: Option<Position>,
    ids: &[PrimitiveId],
    plan: &MotionPlan,
) -> Boundary {
    let source = id
        .and_then(|id| ids.iter().position(|candidate| *candidate == id))
        .and_then(|index| plan.source(index));
    Boundary {
        kind,
        id,
        source,
        time,
        position,
    }
}

/**
 * Collect owned boundary records across the requested logical partitions.
 */
fn ordinary_run(
    axes: &AxisSpace,
    plan: &MotionPlan,
    budgets: &[Duration],
) -> Result<Run, Box<dyn std::error::Error>> {
    let mut executor = MotionExecutor::new(axes.position([0.0, 0.0])?)?;
    let ids = TimedMovementPrimitive::enqueue_plan(&mut executor, plan)?;
    executor.start()?;
    let mut events = Vec::new();
    let mut consumed_time = Duration::ZERO;
    let mut remaining_time = Duration::ZERO;
    for &budget in budgets {
        let step = executor.tick(budget)?;
        consumed_time += step.consumed_time();
        remaining_time += step.remaining_time();
        for item in step.events() {
            events.push(match item {
                ExecutionEvent::PrimitiveStarted {
                    primitive_id,
                    execution_time,
                    ..
                } => event(0, Some(*primitive_id), *execution_time, None, &ids, plan),
                ExecutionEvent::PrimitiveCompleted {
                    primitive_id,
                    execution_time,
                    position,
                } => event(
                    1,
                    Some(*primitive_id),
                    *execution_time,
                    Some(position.clone()),
                    &ids,
                    plan,
                ),
                ExecutionEvent::PrimitiveFaulted {
                    primitive_id,
                    execution_time,
                } => event(2, Some(*primitive_id), *execution_time, None, &ids, plan),
                ExecutionEvent::ExecutionCompleted { execution_time } => {
                    event(3, None, *execution_time, None, &ids, plan)
                }
            });
        }
    }
    let snapshot = executor.snapshot();
    Ok(Run {
        ids,
        events,
        position: snapshot.commanded_position().clone(),
        state: snapshot.state(),
        execution_time: snapshot.execution_time(),
        consumed_time,
        remaining_time,
    })
}

/**
 * Copy borrowed observations for comparison outside interpolation.
 */
fn prepared_run(
    axes: &AxisSpace,
    plan: &MotionPlan,
    budgets: &[Duration],
) -> Result<Run, Box<dyn std::error::Error>> {
    let mut executor = MotionExecutor::new(axes.position([0.0, 0.0])?)?;
    let ids = TimedMovementPrimitive::enqueue_plan(&mut executor, plan)?;
    executor.prepare(ExecutionCapacities {
        events: 8,
        proposals: 1,
        retirements: plan.movements().len(),
        transitions: plan.movements().len(),
        velocity: true,
    })?;
    executor.start()?;
    let mut events = Vec::new();
    let mut consumed_time = Duration::ZERO;
    let mut remaining_time = Duration::ZERO;
    let mut final_position = axes.position([0.0, 0.0])?;
    let mut final_state = ExecutionState::Idle;
    let mut execution_time = Duration::ZERO;
    for &budget in budgets {
        let step = executor.tick_prepared(budget)?;
        consumed_time += step.consumed_time();
        remaining_time += step.remaining_time();
        final_position.clone_from(step.commanded_position());
        final_state = step.state();
        execution_time = step.execution_time();
        for (index, item) in step.events().iter().copied().enumerate() {
            events.push(match item {
                PreparedEvent::PrimitiveStarted {
                    primitive_id,
                    execution_time,
                } => event(0, Some(primitive_id), execution_time, None, &ids, plan),
                PreparedEvent::PrimitiveCompleted {
                    primitive_id,
                    execution_time,
                } => event(
                    1,
                    Some(primitive_id),
                    execution_time,
                    step.completion_position(index).cloned(),
                    &ids,
                    plan,
                ),
                PreparedEvent::PrimitiveFaulted {
                    primitive_id,
                    execution_time,
                } => event(2, Some(primitive_id), execution_time, None, &ids, plan),
                PreparedEvent::ExecutionCompleted { execution_time } => {
                    event(3, None, execution_time, None, &ids, plan)
                }
            });
        }
    }
    Ok(Run {
        ids,
        events,
        position: final_position,
        state: final_state,
        execution_time,
        consumed_time,
        remaining_time,
    })
}

/**
 * Cover large, periodic, mixed and exact movement-boundary budgets.
 */
fn partitions(plan: &MotionPlan) -> Vec<Vec<Duration>> {
    let one_large = vec![plan.duration()];
    let mut one_millisecond = Vec::new();
    let mut remaining = plan.duration();
    while !remaining.is_zero() {
        let budget = remaining.min(Duration::from_millis(1));
        one_millisecond.push(budget);
        remaining -= budget;
    }
    let mut variable = Vec::new();
    let mut remaining = plan.duration();
    let choices = [
        Duration::from_millis(7),
        Duration::from_millis(1),
        Duration::from_millis(19),
        Duration::from_millis(3),
    ];
    let mut index = 0;
    while !remaining.is_zero() {
        let budget = remaining.min(choices[index % choices.len()]);
        variable.push(budget);
        remaining -= budget;
        index += 1;
    }
    let mut exact_boundaries = Vec::new();
    let mut previous = Duration::ZERO;
    for &end in plan.end_times() {
        exact_boundaries.push(end - previous);
        previous = end;
    }
    vec![one_large, one_millisecond, variable, exact_boundaries]
}

/**
 * Compare source identities and accepted state for every partition.
 */
#[test]
fn prepared_and_ordinary_execution_match_across_tick_partitions()
-> Result<(), Box<dyn std::error::Error>> {
    let (axes, plan) = blend_plan()?;
    let ids = plan.movements().len();
    assert!(
        ids >= 3,
        "the fixture must contain line, arc, and line movements"
    );
    for budgets in partitions(&plan) {
        let ordinary = ordinary_run(&axes, &plan, &budgets)?;
        let prepared = prepared_run(&axes, &plan, &budgets)?;
        assert_eq!(ordinary.position, prepared.position);
        assert_eq!(ordinary.state, prepared.state);
        assert_eq!(ordinary.execution_time, prepared.execution_time);
        assert_eq!(ordinary.consumed_time, prepared.consumed_time);
        assert_eq!(ordinary.remaining_time, prepared.remaining_time);
        assert_eq!(ordinary.ids, prepared.ids);
        assert_eq!(ordinary.events, prepared.events);
        assert_eq!(prepared.state, ExecutionState::Completed);
        for event in &prepared.events {
            let expected_source = event
                .id
                .and_then(|id| prepared.ids.iter().position(|candidate| *candidate == id))
                .and_then(|index| plan.source(index));
            assert_eq!(event.source, expected_source);
        }
    }
    Ok(())
}

/**
 * Compare active diagnostics and the last committed state on rejection.
 */
#[test]
fn commanded_velocity_progress_and_fault_attribution_match()
-> Result<(), Box<dyn std::error::Error>> {
    let (axes, plan) = blend_plan()?;
    let budget = plan.end_times()[0] / 2;

    let mut ordinary = MotionExecutor::new(axes.position([0.0, 0.0])?)?;
    let ids = TimedMovementPrimitive::enqueue_plan(&mut ordinary, &plan)?;
    ordinary.start()?;
    let ordinary_step = ordinary.tick(budget)?;
    let ordinary_snapshot = ordinary_step.snapshot();

    let mut prepared = MotionExecutor::new(axes.position([0.0, 0.0])?)?;
    TimedMovementPrimitive::enqueue_plan(&mut prepared, &plan)?;
    prepared.prepare(ExecutionCapacities {
        events: 8,
        proposals: 1,
        retirements: plan.movements().len(),
        transitions: plan.movements().len(),
        velocity: true,
    })?;
    prepared.start()?;
    let prepared_step = prepared.tick_prepared(budget)?;
    assert_eq!(
        ordinary_snapshot.commanded_position(),
        prepared_step.commanded_position()
    );
    assert_eq!(
        ordinary_snapshot.commanded_velocity(),
        prepared_step.commanded_velocity()
    );
    assert_eq!(
        ordinary_snapshot.primitive_progress(),
        prepared_step.primitive_progress()
    );
    assert_eq!(
        ordinary_snapshot.active_primitive(),
        prepared_step.active_primitive()
    );
    assert_eq!(
        ordinary_snapshot.primitive_elapsed_time(),
        prepared_step.primitive_elapsed_time()
    );
    assert_eq!(ordinary_step.consumed_time(), prepared_step.consumed_time());
    assert_eq!(
        ordinary_step.remaining_time(),
        prepared_step.remaining_time()
    );
    assert_eq!(prepared_step.active_primitive(), ids.first().copied());

    let limit = AxisLimits::builder(axes.clone())
        .axis("X", AxisLimit::new(None, Some(0.0))?)
        .build()?;
    let mut ordinary = MotionExecutor::builder()
        .initial_position(axes.position([0.0, 0.0])?)
        .validator(PositionLimitValidator::new(limit.clone()))
        .build()?;
    let fault_ids = TimedMovementPrimitive::enqueue_plan(&mut ordinary, &plan)?;
    ordinary.start()?;
    let ordinary_error = ordinary.tick(plan.duration()).unwrap_err();
    let ordinary_fault_step = ordinary_error.step().unwrap();

    let mut prepared = MotionExecutor::builder()
        .initial_position(axes.position([0.0, 0.0])?)
        .validator(PositionLimitValidator::new(limit))
        .build()?;
    TimedMovementPrimitive::enqueue_plan(&mut prepared, &plan)?;
    prepared.prepare(ExecutionCapacities {
        events: 8,
        proposals: 1,
        retirements: plan.movements().len(),
        transitions: plan.movements().len(),
        velocity: false,
    })?;
    prepared.start()?;
    let prepared_fault_step = prepared.tick_prepared(plan.duration())?;
    assert_eq!(prepared_fault_step.outcome(), PreparedOutcome::Faulted);
    assert_eq!(
        ordinary_fault_step.snapshot().state(),
        prepared_fault_step.state()
    );
    assert_eq!(
        ordinary_fault_step.snapshot().commanded_position(),
        prepared_fault_step.commanded_position()
    );
    assert_eq!(
        ordinary_fault_step.snapshot().execution_time(),
        prepared_fault_step.execution_time()
    );
    assert_eq!(
        ordinary_fault_step.consumed_time(),
        prepared_fault_step.consumed_time()
    );
    assert_eq!(
        ordinary_fault_step.remaining_time(),
        prepared_fault_step.remaining_time()
    );
    assert_eq!(
        ordinary_error.fault().unwrap().code.as_str(),
        prepared_fault_step.fault().unwrap().code.as_str()
    );
    assert!(matches!(
        prepared_fault_step.events().last(),
        Some(PreparedEvent::PrimitiveFaulted { primitive_id, .. }) if *primitive_id == fault_ids[0]
    ));
    assert_eq!(plan.source(0), Some(SegmentSource::Block(0)));
    Ok(())
}
