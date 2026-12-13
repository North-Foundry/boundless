use super::support::*;
use boundless_sdk::prelude::*;
use boundless_standard::TimedMovementPrimitive;
use std::time::Duration;

/**
 * Execute a jerk-limited movement with ticks that land on analytical phase
 * boundaries and compare every committed state with direct plan sampling.
 */
#[test]
fn phase_boundary_ticks_preserve_position_velocity_and_logical_time() -> TestResult {
    let names = vec!["X".to_owned()];
    let axes = make_axes(&names)?;
    let limits = limits(&axes, &names, &[(100.0, 200.0, 200.0, 1_000.0)])?;
    let blocks = blocks(&axes, &[vec![0.0], vec![100.0]], &[100.0])?;
    let plan = plan(&blocks, &limits)?;
    let movement = &plan.movements()[0];
    let phase_edges = [
        Duration::from_millis(200),
        Duration::from_millis(500),
        Duration::from_millis(700),
        Duration::from_secs(1),
        Duration::from_millis(1_200),
        Duration::from_millis(1_500),
        movement.duration(),
    ];
    let mut executor = MotionExecutor::new(axes.position([0.0])?)?;
    TimedMovementPrimitive::enqueue_plan(&mut executor, &plan)?;
    executor.start()?;
    let mut previous = Duration::ZERO;
    for edge in phase_edges {
        let step = executor.tick(edge - previous)?;
        let expected = movement.sample_at(edge)?;
        assert_eq!(step.consumed_time(), edge - previous);
        assert_eq!(step.snapshot().execution_time(), edge);
        assert!(
            (step.snapshot().commanded_position().as_slice()[0]
                - expected.position().as_slice()[0])
                .abs()
                <= roundoff(100.0)
        );
        if edge < movement.duration() {
            let actual = step.snapshot().commanded_velocity().unwrap();
            let expected = expected.commanded_velocity().unwrap();
            assert!(
                (actual.axis_velocities()[0].unwrap() - expected.axis_velocities()[0].unwrap())
                    .abs()
                    <= roundoff(100.0)
            );
        }
        previous = edge;
    }
    assert_eq!(
        executor.snapshot().commanded_position().as_slice(),
        &[100.0]
    );
    assert_eq!(executor.snapshot().execution_time(), movement.duration());
    assert_eq!(executor.snapshot().state(), ExecutionState::Completed);
    Ok(())
}

/**
 * Compare one large tick with deterministic partitions over a multi-block
 * protected plan, including movement transitions and the final commanded state.
 */
#[test]
fn tick_partitions_match_single_tick_across_movement_boundaries() -> TestResult {
    let names = vec!["X".to_owned()];
    let axes = make_axes(&names)?;
    let limits = limits(&axes, &names, &[(100.0, 200.0, 200.0, 1_000.0)])?;
    let blocks = blocks(
        &axes,
        &[vec![0.0], vec![100.0], vec![200.0], vec![300.0]],
        &[100.0, 50.0, 80.0],
    )?;
    let plan = plan(&blocks, &limits)?;
    let mut whole = MotionExecutor::new(axes.position([0.0])?)?;
    let mut split = MotionExecutor::new(axes.position([0.0])?)?;
    TimedMovementPrimitive::enqueue_plan(&mut whole, &plan)?;
    TimedMovementPrimitive::enqueue_plan(&mut split, &plan)?;
    whole.start()?;
    split.start()?;

    let expected_duration = plan.duration();
    let whole_step = whole.tick(expected_duration)?;
    assert_eq!(whole_step.snapshot().state(), ExecutionState::Completed);
    assert_eq!(
        whole_step.snapshot().commanded_position().as_slice(),
        &[300.0]
    );
    let final_velocity = plan
        .movements()
        .last()
        .unwrap()
        .commanded_velocity_at(plan.movements().last().unwrap().duration())?
        .unwrap();
    assert_eq!(final_velocity.axis_velocities()[0], Some(0.0));

    let mut remaining = expected_duration;
    let mut state = 0x1234_5678_9abc_def0_u64;
    while !remaining.is_zero() {
        state = state
            .wrapping_mul(6_364_136_223_846_793_005)
            .wrapping_add(1);
        let quantum = Duration::from_micros(1 + state % 37_000);
        let budget = quantum.min(remaining);
        split.tick(budget)?;
        // Once started, the remaining group must survive queue clearing.
        split.clear_pending();
        remaining -= budget;
    }
    assert_eq!(split.snapshot().state(), ExecutionState::Completed);
    assert_eq!(split.snapshot().commanded_position().as_slice(), &[300.0]);
    assert_eq!(split.snapshot().execution_time(), expected_duration);
    assert_eq!(
        whole_step.snapshot().commanded_position(),
        split.snapshot().commanded_position()
    );
    Ok(())
}

/**
 * Pause and resume a running S-curve without losing logical elapsed time or
 * changing the committed position during the paused interval.
 */
#[test]
fn pause_and_resume_preserve_jerk_limited_execution_progress() -> TestResult {
    let names = vec!["X".to_owned()];
    let axes = make_axes(&names)?;
    let limits = limits(&axes, &names, &[(100.0, 200.0, 200.0, 1_000.0)])?;
    let blocks = blocks(&axes, &[vec![0.0], vec![100.0]], &[100.0])?;
    let plan = plan(&blocks, &limits)?;
    let mut executor = MotionExecutor::new(axes.position([0.0])?)?;
    TimedMovementPrimitive::enqueue_plan(&mut executor, &plan)?;
    executor.start()?;
    let before = executor.tick(Duration::from_millis(350))?;
    let position = before.snapshot().commanded_position().clone();
    let time = before.snapshot().execution_time();
    executor.pause()?;
    let paused = executor.tick(Duration::from_secs(2))?;
    assert_eq!(paused.consumed_time(), Duration::ZERO);
    assert_eq!(paused.snapshot().execution_time(), time);
    assert_eq!(paused.snapshot().commanded_position(), &position);
    executor.resume()?;
    let resumed = executor.tick(Duration::from_millis(100))?;
    assert_eq!(
        resumed.snapshot().execution_time(),
        time + Duration::from_millis(100)
    );
    assert!(resumed.snapshot().commanded_position().as_slice()[0] > position.as_slice()[0]);
    Ok(())
}
