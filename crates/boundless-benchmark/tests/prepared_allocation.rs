//! Allocation checks for the public prepared execution path.
//!
//! The fixtures, plans, queue storage, and executor workspace are constructed
//! before measurement. Each measured operation includes `tick_prepared` and
//! every prepared-step observation used by the test. The benchmark allocator
//! observes allocations on the current thread only; application callbacks are
//! trusted by contract and are tested here only when they are first-party.

#[path = "prepared_allocation/fixtures.rs"]
mod prepared_allocation;

use std::{hint::black_box, time::Duration};

use boundless_benchmark::measurement::allocations::{AllocationCounters, measure_operation};
use boundless_sdk::prelude::*;
use boundless_standard::{
    ConstantVelocityProfile, SCurveProfile, TimedMovementPrimitive, TrapezoidalVelocityProfile,
};
use prepared_allocation::{
    capacities, linear_movement, planned_blend, prepare_executor, sample_and_observe,
};

const SECOND: Duration = Duration::from_secs(1);

/**
 * Check all six heap counters independently of elapsed time.
 */
fn assert_cycle_is_heap_free(delta: AllocationCounters) {
    assert_eq!(delta.allocation_count, 0, "{delta:?}");
    assert_eq!(delta.reallocation_count, 0, "{delta:?}");
    assert_eq!(delta.deallocation_count, 0, "{delta:?}");
    assert_eq!(delta.allocated_bytes, 0, "{delta:?}");
    assert_eq!(delta.reallocated_bytes, 0, "{delta:?}");
    assert_eq!(delta.deallocated_bytes, 0, "{delta:?}");
}

/**
 * Measure the complete public tick and borrowed observations on this thread.
 */
fn prepared_tick_is_heap_free(
    executor: &mut MotionExecutor<'_>,
    budget: Duration,
) -> PreparedOutcome {
    let (outcome, delta) = measure_operation(|| sample_and_observe(executor, budget));
    assert_cycle_is_heap_free(delta);
    outcome
}

/**
 * Reserve a single queued movement before enabling measurement.
 */
fn single_movement_executor(
    movement: TimedMovement,
    capacities: ExecutionCapacities,
) -> Result<MotionExecutor<'static>, Box<dyn std::error::Error>> {
    let position = movement.start().clone();
    let mut executor = MotionExecutor::new(position)?;
    executor.enqueue(TimedMovementPrimitive::new(movement))?;
    executor.prepare(capacities)?;
    executor.start()?;
    Ok(executor)
}

/**
 * Exercise activation through exact completion across five axis counts.
 */
#[test]
fn uniform_linear_steady_state_activation_and_final_completion_allocate_nothing() {
    for dimensions in [1, 3, 6, 12, 32] {
        let movement = linear_movement(
            dimensions,
            SECOND,
            ConstantVelocityProfile::new(SECOND).unwrap(),
        );
        let mut executor = single_movement_executor(movement, capacities(16, 1, 2, true)).unwrap();

        assert_eq!(
            prepared_tick_is_heap_free(&mut executor, Duration::from_millis(1)),
            PreparedOutcome::Complete
        );
        assert_eq!(
            prepared_tick_is_heap_free(&mut executor, Duration::from_millis(500)),
            PreparedOutcome::Complete
        );
        assert_eq!(
            prepared_tick_is_heap_free(&mut executor, Duration::from_millis(499)),
            PreparedOutcome::Complete
        );
        assert_eq!(executor.state(), ExecutionState::Completed);
        assert_eq!(executor.reclaim_retired(), 1);
    }
}

/**
 * Exercise acceleration, cruise and phase crossings with both profiled laws.
 */
#[test]
fn trapezoidal_and_s_curve_steady_state_and_phase_samples_allocate_nothing() {
    let trapezoid = TrapezoidalVelocityProfile::new(0.5, 2.0, 2.0).unwrap();
    let duration = trapezoid.duration();
    let movement = linear_movement(3, duration, trapezoid);
    let mut executor = single_movement_executor(movement, capacities(16, 1, 2, true)).unwrap();
    let partitions = [
        duration / 8,
        duration / 4,
        duration / 4,
        duration - duration / 2 - duration / 4,
    ];
    for budget in partitions {
        assert_eq!(
            prepared_tick_is_heap_free(&mut executor, budget),
            PreparedOutcome::Complete
        );
    }

    let constraints =
        ProgressConstraints::new(Some(1.0), Some(2.0), Some(2.0), Some(20.0)).unwrap();
    let s_curve = SCurveProfile::with_boundaries(&constraints, 0.0, 0.0).unwrap();
    let duration = s_curve.duration();
    let movement = linear_movement(6, duration, s_curve);
    let mut executor = single_movement_executor(movement, capacities(16, 1, 2, true)).unwrap();
    let partitions = [
        duration / 8,
        duration / 4,
        duration / 4,
        duration - duration / 2 - duration / 4,
    ];
    for budget in partitions {
        assert_eq!(
            prepared_tick_is_heap_free(&mut executor, budget),
            PreparedOutcome::Complete
        );
    }
}

/**
 * Check reusable circular sampling and a complete circular execution.
 */
#[test]
fn circular_movement_and_direct_sampling_observations_allocate_nothing() {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .build()
        .unwrap();
    let start = axes.position([0.0, 0.0]).unwrap();
    let corner = axes.position([10.0, 0.0]).unwrap();
    let end = axes.position([10.0, 10.0]).unwrap();
    let arc = CircularPath::fillet(&start, &corner, &end, 0.1, 2.0).unwrap();
    let movement =
        TimedMovement::with_profile(arc, ConstantVelocityProfile::new(SECOND).unwrap()).unwrap();
    let mut buffer = MovementBuffer::new(&axes).unwrap();

    let (_, delta) = measure_operation(|| {
        let sample = movement
            .sample_into(Duration::from_millis(500), &mut buffer, true)
            .unwrap();
        black_box(sample.progress());
        black_box(buffer.position().as_slice());
        black_box(
            buffer
                .commanded_velocity()
                .map(|velocity| velocity.axis_velocities()),
        );
    });
    assert_cycle_is_heap_free(delta);

    let mut executor = single_movement_executor(movement, capacities(8, 1, 1, true)).unwrap();
    assert_eq!(
        prepared_tick_is_heap_free(&mut executor, Duration::from_millis(500)),
        PreparedOutcome::Complete
    );
    assert_eq!(
        prepared_tick_is_heap_free(&mut executor, Duration::from_millis(500)),
        PreparedOutcome::Complete
    );
}

/**
 * Cross both protected fillet boundaries separately and together.
 */
#[test]
fn blended_plan_boundaries_group_transition_and_multi_transition_tick_allocate_nothing() {
    let (axes, plan) = planned_blend();
    let mut executor = prepare_executor(&axes, &plan, capacities(12, 1, 3, true));

    let first_boundary = plan.end_times()[0];
    assert_eq!(
        prepared_tick_is_heap_free(&mut executor, first_boundary + Duration::from_nanos(1)),
        PreparedOutcome::Complete
    );
    executor.clear_pending();
    assert_eq!(
        executor.pending_count(),
        plan.movements().len() - 2,
        "started protected plan suffix remains queued"
    );

    let second_budget = plan.end_times()[1] - first_boundary;
    assert_eq!(
        prepared_tick_is_heap_free(&mut executor, second_budget + Duration::from_nanos(1)),
        PreparedOutcome::Complete
    );

    let (axes, plan) = planned_blend();
    let mut executor = prepare_executor(&axes, &plan, capacities(12, 1, 3, true));
    assert_eq!(
        prepared_tick_is_heap_free(&mut executor, plan.duration()),
        PreparedOutcome::Complete
    );
    assert_eq!(executor.state(), ExecutionState::Completed);
}

/**
 * Check invalid, suspended and capacity-limited paths before resuming.
 */
#[test]
fn idle_paused_and_recoverable_capacity_paths_allocate_nothing() {
    let movement = linear_movement(1, SECOND, ConstantVelocityProfile::new(SECOND).unwrap());
    let mut idle = MotionExecutor::new(movement.start().clone()).unwrap();
    idle.enqueue(TimedMovementPrimitive::new(movement)).unwrap();
    idle.prepare(capacities(4, 1, 1, false)).unwrap();
    let (result, delta) = measure_operation(|| idle.tick_prepared(SECOND));
    assert!(matches!(
        result,
        Err(PreparationError::InvalidState(ExecutionState::Idle))
    ));
    assert_cycle_is_heap_free(delta);

    let movement = linear_movement(1, SECOND, ConstantVelocityProfile::new(SECOND).unwrap());
    let mut executor = single_movement_executor(movement, capacities(8, 1, 1, false)).unwrap();
    executor.pause().unwrap();
    assert_eq!(
        prepared_tick_is_heap_free(&mut executor, SECOND),
        PreparedOutcome::Complete
    );
    executor.resume().unwrap();
    assert_eq!(
        prepared_tick_is_heap_free(&mut executor, Duration::ZERO),
        PreparedOutcome::Complete
    );

    let movement = linear_movement(1, SECOND, ConstantVelocityProfile::new(SECOND).unwrap());
    let mut executor = MotionExecutor::new(movement.start().clone()).unwrap();
    executor
        .enqueue(TimedMovementPrimitive::new(movement))
        .unwrap();
    executor.prepare(capacities(0, 1, 1, false)).unwrap();
    executor.start().unwrap();
    let outcome = prepared_tick_is_heap_free(&mut executor, Duration::from_millis(1));
    assert_eq!(outcome, PreparedOutcome::EventCapacity);

    executor.prepare(capacities(4, 1, 1, false)).unwrap();
    assert_eq!(
        prepared_tick_is_heap_free(&mut executor, Duration::from_millis(1)),
        PreparedOutcome::Complete
    );
}

/**
 * Reject the command without charging time or releasing retired objects.
 */
#[test]
fn standard_validator_fault_is_heap_free_and_preserves_committed_time() {
    let movement = linear_movement(1, SECOND, ConstantVelocityProfile::new(SECOND).unwrap());
    let axes = movement.axis_space().clone();
    let limits = AxisLimits::builder(axes.clone())
        .axis("A0", AxisLimit::new(None, Some(0.0)).unwrap())
        .build()
        .unwrap();
    let mut executor = MotionExecutor::builder()
        .initial_position(movement.start().clone())
        .validator(boundless_standard::PositionLimitValidator::new(limits))
        .build()
        .unwrap();
    executor
        .enqueue(TimedMovementPrimitive::new(movement))
        .unwrap();
    executor.prepare(capacities(4, 1, 1, false)).unwrap();
    executor.start().unwrap();

    let (observation, delta) = measure_operation(|| {
        let step = executor.tick_prepared(SECOND).unwrap();
        (
            step.outcome(),
            step.execution_time(),
            step.consumed_time(),
            step.remaining_time(),
            step.commanded_position().as_slice()[0],
        )
    });
    assert_cycle_is_heap_free(delta);
    assert_eq!(observation.0, PreparedOutcome::Faulted);
    assert_eq!(observation.1, Duration::ZERO);
    assert_eq!(observation.2, Duration::ZERO);
    assert_eq!(observation.3, SECOND);
    assert_eq!(observation.4, 0.0);
    assert_eq!(executor.state(), ExecutionState::Faulted);
    assert_eq!(executor.reclaim_retired(), 1);
}

/**
 * Count destruction separately from a successful terminal observation.
 */
#[test]
fn reclamation_runs_outside_the_cycle_and_reports_released_primitives() {
    let movement = linear_movement(3, SECOND, ConstantVelocityProfile::new(SECOND).unwrap());
    let mut executor = single_movement_executor(movement, capacities(4, 1, 1, true)).unwrap();
    assert_eq!(
        prepared_tick_is_heap_free(&mut executor, SECOND),
        PreparedOutcome::Complete
    );

    let (reclaimed, delta) = measure_operation(|| executor.reclaim_retired());
    assert_eq!(reclaimed, 1);
    assert_eq!(
        delta.allocation_count, 0,
        "reclamation must not allocate: {delta:?}"
    );
    assert_eq!(delta.reallocation_count, 0, "{delta:?}");
    assert!(
        delta.deallocation_count > 0,
        "retired primitive storage should be released: {delta:?}"
    );
    assert!(delta.deallocated_bytes > 0, "{delta:?}");
}

/**
 * Check zero and insufficient resources without implicit storage growth.
 */
#[test]
fn event_retirement_transition_and_proposal_limits_are_bounded_and_heap_free() {
    let make_executor = |events, proposals, retirements, transitions| {
        let movement = linear_movement(1, SECOND, ConstantVelocityProfile::new(SECOND).unwrap());
        let mut executor = MotionExecutor::new(movement.start().clone()).unwrap();
        executor
            .enqueue(TimedMovementPrimitive::new(movement))
            .unwrap();
        executor
            .prepare(ExecutionCapacities {
                events,
                proposals,
                retirements,
                transitions,
                velocity: false,
            })
            .unwrap();
        executor.start().unwrap();
        executor
    };

    for (event_capacity, retirement_capacity, transition_capacity, expected) in [
        (1, 1, 1, PreparedOutcome::EventCapacity),
        (3, 0, 1, PreparedOutcome::RetirementCapacity),
        (3, 1, 0, PreparedOutcome::TransitionLimit),
    ] {
        let mut executor =
            make_executor(event_capacity, 1, retirement_capacity, transition_capacity);
        assert_eq!(prepared_tick_is_heap_free(&mut executor, SECOND), expected);
        assert_eq!(executor.state(), ExecutionState::Running);
    }

    let mut exact = make_executor(3, 1, 1, 1);
    assert_eq!(
        prepared_tick_is_heap_free(&mut exact, SECOND),
        PreparedOutcome::Complete
    );
    assert_eq!(exact.state(), ExecutionState::Completed);
    let (result, delta) = measure_operation(|| exact.tick_prepared(Duration::ZERO));
    assert!(matches!(
        result,
        Err(PreparationError::InvalidState(ExecutionState::Completed))
    ));
    assert_cycle_is_heap_free(delta);

    let mut executor = make_executor(3, 0, 1, 1);
    assert_eq!(
        prepared_tick_is_heap_free(&mut executor, SECOND),
        PreparedOutcome::Faulted
    );
    assert_eq!(executor.state(), ExecutionState::Faulted);
}

/**
 * Cross a measured jerk change and exercise independent groups followed by a dwell.
 */
#[test]
fn phase_linear_and_group_boundaries_and_dwell_use_reserved_storage() {
    let limits = ProgressConstraints::new(Some(0.5), Some(1.), Some(1.), Some(10.)).unwrap();
    let profile = SCurveProfile::with_boundaries(&limits, 0., 0.).unwrap();
    let before = Duration::from_micros(99_500);
    let cycle = Duration::from_millis(1);
    assert!(profile.sample(before).unwrap().jerk().unwrap() > 0.);
    assert_eq!(profile.sample(before + cycle).unwrap().jerk(), Some(0.));
    let movement = linear_movement(3, profile.duration(), profile);
    let mut executor = single_movement_executor(movement, capacities(3, 1, 1, true)).unwrap();
    for budget in [before, cycle] {
        assert_eq!(
            prepared_tick_is_heap_free(&mut executor, budget),
            PreparedOutcome::Complete
        );
    }

    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let point = |x| axes.position([x]).unwrap();
    let line = |x| {
        let path = LinearPath::new(point(x), point(x + 1.)).unwrap();
        TimedMovementPrimitive::new(TimedMovement::new(path, SECOND).unwrap())
    };
    let mut executor = MotionExecutor::new(point(0.)).unwrap();
    executor.enqueue_group([line(0.), line(1.)]).unwrap();
    executor.enqueue_group([line(2.), line(3.)]).unwrap();
    executor
        .enqueue(boundless_standard::Dwell::new(SECOND).unwrap())
        .unwrap();
    executor.prepare(capacities(11, 1, 5, true)).unwrap();
    executor.start().unwrap();
    for budget in [SECOND + cycle, SECOND, 2 * SECOND] {
        assert_eq!(
            prepared_tick_is_heap_free(&mut executor, budget),
            PreparedOutcome::Complete
        );
    }
    assert_eq!(
        executor
            .snapshot()
            .commanded_velocity()
            .unwrap()
            .axis_velocities(),
        &[Some(0.)]
    );
    assert_eq!(
        prepared_tick_is_heap_free(&mut executor, SECOND - cycle),
        PreparedOutcome::Complete
    );
    assert_eq!(executor.state(), ExecutionState::Completed);
    assert_eq!(executor.reclaim_retired(), 5);
}

/**
 * Isolate first activation from logical advancement and observe its start record.
 */
#[test]
fn zero_budget_activation_reports_the_start_without_heap_activity() {
    let movement = linear_movement(3, SECOND, ConstantVelocityProfile::new(SECOND).unwrap());
    let mut executor = single_movement_executor(movement, capacities(3, 1, 1, true)).unwrap();
    let (step, delta) = measure_operation(|| {
        let step = executor.tick_prepared(Duration::ZERO).unwrap();
        black_box(step.events());
        black_box(step.active_primitive_name());
        black_box(step.commanded_position().as_slice());
        black_box(step.commanded_velocity());
        step
    });
    assert_cycle_is_heap_free(delta);
    assert_eq!(step.outcome(), PreparedOutcome::Complete);
    assert!(
        matches!(step.events(), [PreparedEvent::PrimitiveStarted { primitive_id, execution_time }]
        if Some(*primitive_id) == step.active_primitive() && execution_time.is_zero())
    );
    assert_eq!(step.execution_time(), Duration::ZERO);
    assert_eq!(step.commanded_position().as_slice(), [0.; 3]);
}

/**
 * Fail activation after an accepted movement without losing the completed prefix.
 */
#[test]
fn discontinuous_successor_preserves_prefix_and_fault_without_heap_activity() {
    let make = || linear_movement(1, SECOND, ConstantVelocityProfile::new(SECOND).unwrap());
    let mut executor = MotionExecutor::new(make().start().clone()).unwrap();
    let ids = executor
        .enqueue_group([
            TimedMovementPrimitive::new(make()),
            TimedMovementPrimitive::new(make()),
        ])
        .unwrap();
    executor.prepare(capacities(5, 1, 2, true)).unwrap();
    executor.start().unwrap();
    let (step, delta) = measure_operation(|| {
        let step = executor.tick_prepared(2 * SECOND).unwrap();
        black_box(step.events());
        black_box(step.fault().unwrap().code.as_str());
        black_box(step.completion_position(1));
        step
    });
    assert_cycle_is_heap_free(delta);
    assert_eq!(step.outcome(), PreparedOutcome::Faulted);
    assert_eq!(
        step.fault().unwrap().code.as_str(),
        "boundless.motion.discontinuous_path"
    );
    assert_eq!(step.fault().unwrap().primitive_id, Some(ids[1]));
    assert_eq!(step.events().len(), 4);
    assert_eq!(step.commanded_position().as_slice(), [1.]);
    assert_eq!(step.completion_position(1), Some(step.commanded_position()));
    assert_eq!(step.consumed_time(), SECOND);
    assert_eq!(step.remaining_time(), SECOND);
    assert_eq!(executor.reclaim_retired(), 2);
}

struct IncompletePath(AxisSpace);

impl Path for IncompletePath {
    /**
     * Use a single linear axis for the incomplete sample.
     */
    fn axis_space(&self) -> &AxisSpace {
        &self.0
    }

    /**
     * Supply valid endpoints and deliberately omit the interior coordinate.
     */
    fn sample(&self, progress: Scalar, output: &mut [Scalar]) -> Result<(), MotionError> {
        if progress == 0. || progress == 1. {
            output[0] = progress;
        }
        Ok(())
    }
}

/**
 * Move the concrete interpolation failure into prepared storage without formatting.
 */
#[test]
fn failed_sampling_retains_the_original_cause_without_heap_activity() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let movement = TimedMovement::new(IncompletePath(axes), SECOND).unwrap();
    let mut executor = single_movement_executor(movement, capacities(3, 1, 1, true)).unwrap();
    assert_eq!(
        prepared_tick_is_heap_free(&mut executor, SECOND / 2),
        PreparedOutcome::Faulted
    );
    let cause = executor.fault().unwrap().cause().unwrap();
    assert_eq!(
        cause.downcast_ref::<MotionError>(),
        Some(&MotionError::NonFiniteCoordinate { index: 0 })
    );
    assert_eq!(executor.snapshot().commanded_position().as_slice(), [0.]);
}

/**
 * Reject either boundary on mixed units without growing or dropping strings.
 * Longest name and longest symbol deliberately belong to different axes.
 */
#[test]
fn prepared_limit_faults_match_owned_checks_for_every_axis_and_boundary() {
    let axes = AxisSpace::builder()
        .linear("X")
        .rotary("Turntable")
        .generic("AuxiliaryCoordinate", "µ")
        .generic("B", "application-specific-units")
        .build()
        .unwrap();
    let limits = AxisLimits::new(
        axes.clone(),
        [AxisLimit::new(Some(-2.0), Some(3.0)).unwrap(); 4],
    )
    .unwrap();
    for index in 0..axes.dimension() {
        for value in [-2.5, 4.0] {
            let start = axes.position([0.0; 4]).unwrap();
            let mut coordinates = [0.0; 4];
            coordinates[index] = value;
            let target = axes.position(coordinates).unwrap();
            let expected = limits.check_position(&target).unwrap_err();
            let path = LinearPath::new(start.clone(), target).unwrap();
            let movement = TimedMovement::new(path, SECOND).unwrap();
            let mut executor = MotionExecutor::builder()
                .initial_position(start)
                .validator(boundless_standard::PositionLimitValidator::new(
                    limits.clone(),
                ))
                .build()
                .unwrap();
            let id = executor
                .enqueue(TimedMovementPrimitive::new(movement))
                .unwrap();
            executor.prepare(capacities(4, 1, 1, true)).unwrap();
            executor.start().unwrap();
            assert_eq!(
                prepared_tick_is_heap_free(&mut executor, SECOND / 2),
                PreparedOutcome::Complete
            );
            assert_eq!(
                prepared_tick_is_heap_free(&mut executor, SECOND / 2),
                PreparedOutcome::Faulted
            );
            let fault = executor.fault().unwrap();
            assert_eq!(fault.primitive_id, Some(id));
            assert_eq!(fault.execution_time, SECOND / 2);
            assert_eq!(
                fault
                    .cause()
                    .unwrap()
                    .downcast_ref::<AxisLimitsCheckError>(),
                Some(&expected)
            );
            let AxisLimitsCheckError::Violation(violation) = expected else {
                panic!("expected a coordinate violation");
            };
            assert_eq!(fault.details.position_violation(), Some(&violation));
        }
    }
}
