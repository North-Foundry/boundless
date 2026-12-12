use super::*;

/**
 * Remove a not-yet-started group atomically, including an empty group, while
 * retaining monotonic enqueue identities across the clear.
 */
#[test]
fn clear_before_activation_removes_whole_group_and_empty_group_is_inert() -> TestResult {
    let (axes, plan) = curved_plan()?;
    let (mut executor, identifiers) = curved_executor(&axes, &plan)?;
    assert_eq!(
        identifiers.iter().map(|id| id.value()).collect::<Vec<_>>(),
        (0..plan.movements().len() as u64).collect::<Vec<_>>()
    );
    assert!(
        executor
            .enqueue_group(std::iter::empty::<Dwell>())?
            .is_empty()
    );
    assert_eq!(executor.pending_count(), identifiers.len());
    executor.clear_pending();
    assert_eq!(executor.pending_count(), 0);

    let replacement = executor.enqueue(TimedMovementPrimitive::borrowed(&plan.movements()[0]))?;
    assert_eq!(replacement.value(), identifiers.len() as u64);
    Ok(())
}

/**
 * Clear immediately after activation and during the line, curve, and
 * penultimate segment; only the started group's necessary suffix survives.
 */
#[test]
fn clear_after_activation_and_during_each_curved_group_phase() -> TestResult {
    let (axes, plan) = curved_plan()?;
    assert!(plan.movements().len() >= 3);

    for (elapsed, active_index) in [
        (Duration::ZERO, 0),
        (Duration::from_nanos(1), 0),
        (plan.end_times()[0] + Duration::from_nanos(1), 1),
        (plan.end_times()[1] + Duration::from_nanos(1), 2),
    ] {
        let (mut executor, identifiers) = curved_executor(&axes, &plan)?;
        executor.enqueue(TimedMovementPrimitive::borrowed(&plan.movements()[0]))?;
        executor.start()?;
        if elapsed.is_zero() {
            // Activate the first primitive without consuming movement time.
            let activated = executor.tick(Duration::ZERO)?;
            assert_eq!(
                activated.snapshot().active_primitive(),
                Some(identifiers[0])
            );
        } else {
            let step = executor.tick(elapsed)?;
            let started = step
                .events()
                .iter()
                .filter_map(|event| match event {
                    ExecutionEvent::PrimitiveStarted { primitive_id, .. } => Some(*primitive_id),
                    _ => None,
                })
                .next_back();
            assert_eq!(started, Some(identifiers[active_index]));
        }
        executor.clear_pending();
        assert_eq!(
            executor.pending_count(),
            plan.movements().len() - active_index - 1
        );
        let continuation = executor.tick(Duration::from_nanos(1))?;
        assert!(continuation.events().iter().all(|event| match event {
            ExecutionEvent::PrimitiveStarted { primitive_id, .. } => {
                identifiers.contains(primitive_id)
            }
            _ => true,
        }));
    }
    Ok(())
}

/**
 * Preserve only the active group's suffix when independent primitives and a
 * later group surround it in the FIFO.
 */
#[test]
fn active_group_clear_preserves_its_suffix_and_discards_other_groups() -> TestResult {
    let (axes, plan) = curved_plan()?;
    let mut executor = MotionExecutor::new(axes.position([0.0, 0.0])?)?;
    executor.enqueue(Dwell::new(Duration::from_nanos(1))?)?;
    let group = TimedMovementPrimitive::enqueue_plan(&mut executor, &plan)?;
    executor.start()?;
    let pre_group = executor.tick(Duration::from_nanos(1))?;
    assert!(matches!(
        pre_group.events().last(),
        Some(ExecutionEvent::PrimitiveCompleted { .. })
    ));
    let first = executor.tick(Duration::ZERO)?;
    assert_eq!(first.snapshot().active_primitive(), Some(group[0]));
    executor.enqueue(Dwell::new(Duration::from_nanos(1))?)?;
    let later_group = executor.enqueue_group([
        Dwell::new(Duration::from_nanos(1))?,
        Dwell::new(Duration::from_nanos(1))?,
    ])?;
    executor.clear_pending();
    assert_eq!(executor.pending_count(), group.len() - 1);
    assert!(
        later_group
            .iter()
            .all(|identifier| identifier.value() > group.last().unwrap().value())
    );
    let completed = executor.tick(plan.duration())?;
    let started = completed
        .events()
        .iter()
        .filter_map(|event| match event {
            ExecutionEvent::PrimitiveStarted { primitive_id, .. } => Some(*primitive_id),
            _ => None,
        })
        .collect::<Vec<_>>();
    assert_eq!(started, group[1..]);
    assert_eq!(executor.pending_count(), 0);
    Ok(())
}

/**
 * Exercise repeated pause/resume with a protected suffix, then verify reset
 * retains logical time and monotonically advances the next primitive ID.
 */
#[test]
fn repeated_pause_resume_and_reset_preserve_group_identity_contract() -> TestResult {
    let (axes, plan) = curved_plan()?;
    let (mut executor, identifiers) = curved_executor(&axes, &plan)?;
    executor.start()?;
    let first = executor.tick(Duration::from_millis(10))?;
    let active = first.snapshot().active_primitive().unwrap();
    let mut elapsed = first.snapshot().primitive_elapsed_time().unwrap();
    executor.pause()?;
    executor.clear_pending();
    for cycle in 0..2 {
        let paused = executor.tick(Duration::from_secs(1))?;
        assert_eq!(paused.consumed_time(), Duration::ZERO);
        assert_eq!(paused.snapshot().active_primitive(), Some(active));
        assert_eq!(paused.snapshot().primitive_elapsed_time(), Some(elapsed));
        executor.resume()?;
        let resumed = executor.tick(Duration::from_millis(1))?;
        assert_eq!(resumed.consumed_time(), Duration::from_millis(1));
        elapsed += Duration::from_millis(1);
        assert_eq!(resumed.snapshot().primitive_elapsed_time(), Some(elapsed));
        assert_eq!(
            resumed.snapshot().execution_time(),
            Duration::from_millis(10 + cycle + 1)
        );
        executor.pause()?;
    }
    executor.reset()?;
    assert_eq!(
        executor.snapshot().execution_time(),
        Duration::from_millis(12)
    );
    assert_eq!(executor.pending_count(), 0);
    let next = executor.enqueue(Dwell::new(Duration::from_nanos(1))?)?;
    assert_eq!(next.value(), identifiers.last().unwrap().value() + 1);
    Ok(())
}

/**
 * Pause on either exact join and inside the arc. Pending suffix protection
 * must outlive the completed primitive even when the next is still inactive.
 */
#[test]
fn paused_curve_and_boundary_clears_preserve_exact_remaining_time() -> TestResult {
    let (axes, plan) = curved_plan()?;
    for (time, inside, pending) in [
        (plan.end_times()[0], false, 2),
        (
            plan.end_times()[0] + plan.movements()[1].duration() / 2,
            true,
            1,
        ),
        (plan.end_times()[1], false, 1),
    ] {
        let (mut executor, ids) = curved_executor(&axes, &plan)?;
        executor.start()?;
        let step = executor.tick(time)?;
        assert_eq!(step.snapshot().active_primitive(), inside.then_some(ids[1]));
        executor.pause()?;
        executor.enqueue(Dwell::new(Duration::from_secs(1))?)?;
        executor.clear_pending();
        assert_eq!(executor.pending_count(), pending);
        let frozen = executor.tick(Duration::MAX)?;
        assert_eq!(frozen.snapshot().execution_time(), time);
        assert_eq!(
            frozen.snapshot().active_primitive(),
            step.snapshot().active_primitive()
        );
        assert_eq!(
            frozen.snapshot().commanded_position(),
            step.snapshot().commanded_position()
        );
        executor.resume()?;
        let end = executor.tick(plan.duration() - time)?;
        assert_eq!(end.snapshot().state(), ExecutionState::Completed);
        assert_eq!(
            end.snapshot().commanded_position(),
            plan.movements()[2].target()
        );
        executor.reset()?;
        executor.reset()?;
        assert_eq!(executor.state(), ExecutionState::Idle);
        assert_eq!(executor.snapshot().execution_time(), plan.duration());
    }
    Ok(())
}
