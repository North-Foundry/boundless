use super::*;

/**
 * Reject the curve after its incoming line, then verify diagnostic attribution,
 * exact rollback, retained fault, reset, and restart with a fresh identity.
 */
#[test]
fn curved_group_validator_fault_is_attributed_and_resettable() -> TestResult {
    let (axes, plan) = curved_plan()?;
    let limits = AxisLimits::builder(axes.clone())
        .axis("Y", AxisLimit::new(None, Some(0.01))?)
        .build()?;
    let mut executor = MotionExecutor::builder()
        .initial_position(axes.position([0.0, 0.0])?)
        .validator(PositionLimitValidator::new(limits))
        .build()?;
    let identifiers = TimedMovementPrimitive::enqueue_plan(&mut executor, &plan)?;
    executor.start()?;
    let error = executor.tick(plan.duration()).unwrap_err();
    let fault = error.fault().expect("execution failure retains its fault");
    let step = error
        .step()
        .expect("execution failure retains its partial step");
    assert_eq!(fault.code.as_str(), "boundless.axis.position_limit");
    assert_eq!(fault.source.as_str(), "validator");
    assert_eq!(fault.primitive_id, Some(identifiers[1]));
    assert!(fault.execution_time >= plan.end_times()[0]);
    let violation = fault
        .details
        .position_violation()
        .expect("typed limit details");
    assert_eq!(violation.axis_name, "Y");
    assert!(violation.value > violation.bound);
    assert_eq!(
        step.snapshot().commanded_position(),
        plan.movements()[0].target()
    );
    assert_eq!(step.snapshot().execution_time(), plan.end_times()[0]);
    assert_eq!(step.consumed_time(), plan.end_times()[0]);
    assert_eq!(step.remaining_time(), plan.duration() - plan.end_times()[0]);
    assert_eq!(step.snapshot().pending_count(), plan.movements().len() - 2);
    executor.clear_pending();
    assert_eq!(executor.pending_count(), plan.movements().len() - 2);
    assert_eq!(executor.fault().unwrap().primitive_id, Some(identifiers[1]));

    executor.reset()?;
    assert_eq!(executor.state(), ExecutionState::Idle);
    assert!(executor.fault().is_none());
    assert_eq!(
        executor.snapshot().commanded_position(),
        plan.movements()[0].target()
    );
    assert_eq!(executor.snapshot().execution_time(), plan.end_times()[0]);
    let restarted = executor.enqueue(Dwell::new(Duration::from_nanos(1))?)?;
    assert_eq!(restarted.value(), identifiers.last().unwrap().value() + 1);
    executor.start()?;
    let resumed = executor.tick(Duration::from_nanos(1))?;
    assert_eq!(resumed.snapshot().state(), ExecutionState::Completed);
    assert_eq!(
        resumed.snapshot().execution_time(),
        plan.end_times()[0] + Duration::from_nanos(1)
    );
    Ok(())
}

/**
 * Reject the first group's endpoint before it can commit, retaining the
 * original position, zero logical time, faulting identity, and group suffix.
 */
#[test]
fn validator_rejection_before_first_group_boundary_rolls_back_motion() -> TestResult {
    let (axes, plan) = curved_plan()?;
    let first_target_x = plan.movements()[0].target().as_slice()[0];
    let limits = AxisLimits::builder(axes.clone())
        .axis("X", AxisLimit::new(None, Some(first_target_x / 2.0))?)
        .build()?;
    let mut executor = MotionExecutor::builder()
        .initial_position(axes.position([0.0, 0.0])?)
        .validator(PositionLimitValidator::new(limits))
        .build()?;
    let identifiers = TimedMovementPrimitive::enqueue_plan(&mut executor, &plan)?;
    executor.start()?;
    let error = executor.tick(plan.duration()).unwrap_err();
    let fault = error.fault().unwrap();
    let step = error.step().unwrap();
    assert_eq!(fault.primitive_id, Some(identifiers[0]));
    assert_eq!(fault.execution_time, Duration::ZERO);
    assert_eq!(fault.details.position_violation().unwrap().axis_name, "X");
    assert_eq!(step.consumed_time(), Duration::ZERO);
    assert_eq!(step.remaining_time(), plan.duration());
    assert_eq!(
        step.snapshot().commanded_position(),
        &axes.position([0.0, 0.0])?
    );
    assert_eq!(step.snapshot().pending_count(), identifiers.len() - 1);
    Ok(())
}

/**
 * Fault a protected group on an interior geometry sample and retain the
 * primitive diagnostic, committed state, and pending continuation until reset.
 */
#[test]
fn geometry_sampling_fault_inside_group_keeps_diagnostic_and_continuation() -> TestResult {
    let axes = AxisSpace::builder().linear("X").build()?;
    let movement = TimedMovement::new(
        FailsBetweenEndpoints { axes: axes.clone() },
        Duration::from_secs(2),
    )?;
    let mut executor = MotionExecutor::new(axes.position([0.0])?)?;
    let identifiers = executor.enqueue_group([
        TimedMovementPrimitive::new(movement),
        TimedMovementPrimitive::new(TimedMovement::new(
            LinearPath::new(axes.position([0.0])?, axes.position([1.0])?)?,
            Duration::from_secs(1),
        )?),
    ])?;
    executor.start()?;
    let error = executor.tick(Duration::from_secs(1)).unwrap_err();
    let fault = error.fault().unwrap();
    assert_eq!(fault.code.as_str(), "boundless.motion.interpolation_failed");
    assert_eq!(fault.source.as_str(), "interpolator");
    assert_eq!(fault.primitive_id, Some(identifiers[0]));
    assert_eq!(fault.execution_time, Duration::ZERO);
    assert!(fault.cause().is_some());
    assert_eq!(error.step().unwrap().consumed_time(), Duration::ZERO);
    assert_eq!(
        error.step().unwrap().remaining_time(),
        Duration::from_secs(1)
    );
    assert_eq!(
        executor.snapshot().commanded_position(),
        &axes.position([0.0])?
    );
    assert_eq!(executor.pending_count(), 1);
    executor.clear_pending();
    assert_eq!(executor.pending_count(), 1);
    executor.reset()?;
    assert_eq!(executor.pending_count(), 0);
    assert!(executor.fault().is_none());
    Ok(())
}

/**
 * A validator rejecting the final line must preserve both completed
 * primitives and their logical time in the partial step.
 */
#[test]
fn rejection_after_two_committed_movements_keeps_both_events() -> TestResult {
    let (axes, plan) = curved_plan()?;
    let limits = AxisLimits::builder(axes.clone())
        .axis("Y", AxisLimit::new(None, Some(50.0))?)
        .build()?;
    let mut executor = MotionExecutor::builder()
        .initial_position(axes.position([0.0, 0.0])?)
        .validator(PositionLimitValidator::new(limits))
        .build()?;
    let ids = TimedMovementPrimitive::enqueue_plan(&mut executor, &plan)?;
    executor.start()?;
    let failure = executor.tick(plan.duration()).unwrap_err();
    let partial = failure.step().unwrap();
    let completed: Vec<_> = partial
        .events()
        .iter()
        .filter_map(|event| match event {
            ExecutionEvent::PrimitiveCompleted { primitive_id, .. } => Some(*primitive_id),
            _ => None,
        })
        .collect();
    assert_eq!(completed, ids[..2]);
    assert_eq!(failure.fault().unwrap().primitive_id, Some(ids[2]));
    assert_eq!(partial.consumed_time(), plan.end_times()[1]);
    assert_eq!(partial.remaining_time(), plan.movements()[2].duration());
    assert_eq!(
        partial.snapshot().commanded_position(),
        plan.movements()[1].target()
    );
    Ok(())
}
