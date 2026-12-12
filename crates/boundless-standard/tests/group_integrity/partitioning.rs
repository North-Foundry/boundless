use super::*;

/**
 * Compare one large tick with deterministic partitions for the same curved
 * coordinated plan, including final state, time, and ordered boundary events.
 */
#[test]
fn coordinated_curve_execution_is_partition_invariant() -> TestResult {
    let (axes, plan) = curved_plan()?;
    let mut reference = curved_executor(&axes, &plan)?.0;
    reference.start()?;
    let whole = reference.tick(Duration::MAX)?;
    assert_eq!(whole.consumed_time(), plan.duration());
    assert_eq!(whole.remaining_time(), Duration::MAX - plan.duration());

    let mut partitions = vec![Duration::from_nanos(1), Duration::from_millis(37)];
    let mut seed = 0x9e37_79b9_u64;
    let mut sum = partitions.iter().copied().sum::<Duration>();
    while sum < plan.duration() {
        seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1);
        let left = plan.duration() - sum;
        let next = Duration::from_nanos((seed % 50_000_000 + 1).min(left.as_nanos() as u64));
        partitions.push(next);
        sum += next;
    }
    let mut partitioned = curved_executor(&axes, &plan)?.0;
    partitioned.start()?;
    let mut partition_events = Vec::new();
    for budget in partitions {
        let step = partitioned.tick(budget)?;
        assert_eq!(step.consumed_time(), budget);
        partition_events.extend(step.events().iter().filter_map(|event| match event {
            ExecutionEvent::PrimitiveStarted {
                primitive_id,
                execution_time,
                ..
            } => Some((0_u8, *primitive_id, *execution_time)),
            ExecutionEvent::PrimitiveCompleted {
                primitive_id,
                execution_time,
                ..
            } => Some((1_u8, *primitive_id, *execution_time)),
            ExecutionEvent::PrimitiveFaulted { .. } | ExecutionEvent::ExecutionCompleted { .. } => {
                None
            }
        }));
    }
    let whole_events = whole
        .events()
        .iter()
        .filter_map(|event| match event {
            ExecutionEvent::PrimitiveStarted {
                primitive_id,
                execution_time,
                ..
            } => Some((0_u8, *primitive_id, *execution_time)),
            ExecutionEvent::PrimitiveCompleted {
                primitive_id,
                execution_time,
                ..
            } => Some((1_u8, *primitive_id, *execution_time)),
            ExecutionEvent::PrimitiveFaulted { .. } | ExecutionEvent::ExecutionCompleted { .. } => {
                None
            }
        })
        .collect::<Vec<_>>();
    assert_eq!(partition_events, whole_events);
    assert_eq!(
        partitioned.snapshot().commanded_position(),
        whole.snapshot().commanded_position()
    );
    assert_eq!(
        partitioned.snapshot().execution_time(),
        whole.snapshot().execution_time()
    );
    assert_eq!(partitioned.snapshot().state(), whole.snapshot().state());
    assert_eq!(
        partitioned.snapshot().active_primitive(),
        whole.snapshot().active_primitive()
    );
    Ok(())
}

/**
 * Carry time through consecutive groups and an independent primitive, and
 * verify zero-budget activation does not advance logical time.
 */
#[test]
fn one_tick_crosses_groups_and_zero_budget_is_time_neutral() -> TestResult {
    let axes = AxisSpace::builder().linear("X").build()?;
    let mut executor = MotionExecutor::new(axes.position([0.0])?)?;
    let first = executor.enqueue_group([
        Dwell::new(Duration::from_millis(2))?,
        Dwell::new(Duration::from_millis(3))?,
    ])?;
    let independent = executor.enqueue(Dwell::new(Duration::from_millis(1))?)?;
    let last = executor.enqueue_group([
        Dwell::new(Duration::from_millis(4))?,
        Dwell::new(Duration::from_millis(5))?,
    ])?;
    executor.start()?;
    let activated = executor.tick(Duration::ZERO)?;
    assert_eq!(activated.consumed_time(), Duration::ZERO);
    assert_eq!(activated.snapshot().execution_time(), Duration::ZERO);
    assert_eq!(activated.snapshot().active_primitive(), Some(first[0]));
    let step = executor.tick(Duration::from_millis(20))?;
    assert_eq!(step.consumed_time(), Duration::from_millis(15));
    assert_eq!(step.remaining_time(), Duration::from_millis(5));
    assert_eq!(step.snapshot().execution_time(), Duration::from_millis(15));
    assert_eq!(step.snapshot().state(), ExecutionState::Completed);
    let started = step
        .events()
        .iter()
        .filter_map(|event| match event {
            ExecutionEvent::PrimitiveStarted { primitive_id, .. } => Some(*primitive_id),
            _ => None,
        })
        .collect::<Vec<_>>();
    assert_eq!(started, [first[1], independent, last[0], last[1]]);
    Ok(())
}

/**
 * Allow the largest Duration as a single tick while faulting a later proposal
 * that would make cumulative logical execution time unrepresentable.
 */
#[test]
fn cumulative_duration_overflow_faults_without_advancing_time() -> TestResult {
    let axes = AxisSpace::builder().linear("X").build()?;
    let mut executor = MotionExecutor::new(axes.position([0.0])?)?;
    executor.enqueue_group([
        Dwell::new(Duration::MAX)?,
        Dwell::new(Duration::from_nanos(1))?,
    ])?;
    executor.start()?;
    let maximum = executor.tick(Duration::MAX)?;
    assert_eq!(maximum.consumed_time(), Duration::MAX);
    assert_eq!(maximum.snapshot().execution_time(), Duration::MAX);
    assert_eq!(maximum.snapshot().state(), ExecutionState::Running);
    let failure = executor.tick(Duration::from_nanos(1)).unwrap_err();
    assert_eq!(
        failure.fault().unwrap().code.as_str(),
        "boundless.execution.time_overflow"
    );
    assert_eq!(failure.step().unwrap().consumed_time(), Duration::ZERO);
    assert_eq!(
        failure.step().unwrap().snapshot().execution_time(),
        Duration::MAX
    );
    assert_eq!(
        failure.step().unwrap().remaining_time(),
        Duration::from_nanos(1)
    );
    Ok(())
}
