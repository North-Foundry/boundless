//! Regressions for releasing custom path units outside reusable sampling and execution cycles.

use std::{hint::black_box, time::Duration};

use boundless_benchmark::measurement::allocations::{AllocationCounters, measure_operation};
use boundless_sdk::prelude::*;
use boundless_standard::{Dwell, TimedMovementPrimitive};

const SECOND: Duration = Duration::from_secs(1);

struct CustomUnitMetric;

impl PathMetric for CustomUnitMetric {
    /**
     * Measure the line in a heap-owning application-defined unit.
     */
    fn linear_length(
        &self,
        _start: &Position,
        _target: &Position,
    ) -> Result<PathLength, MetricError> {
        PathLength::new(
            10.0,
            AxisUnit::custom("application-specific-distance-unit").unwrap(),
        )
    }
}

/**
 * Plan a one-axis line with the custom unit retained in its velocity diagnostic.
 */
fn custom_unit_movement(axes: &AxisSpace) -> TimedMovement {
    MotionPlanner::with_metric(CustomUnitMetric)
        .plan_linear(
            axes.position([0.0]).unwrap(),
            axes.position([10.0]).unwrap(),
            SECOND,
        )
        .unwrap()
}

/**
 * Plan a one-axis millimeter line using the public default metric.
 */
fn millimeter_movement(axes: &AxisSpace) -> TimedMovement {
    MotionPlanner::new()
        .plan_linear(
            axes.position([0.0]).unwrap(),
            axes.position([10.0]).unwrap(),
            SECOND,
        )
        .unwrap()
}

/**
 * Require that a measured reusable operation made no allocator requests.
 */
fn assert_heap_free(delta: AllocationCounters) {
    assert_eq!(delta.allocation_count, 0, "{delta:?}");
    assert_eq!(delta.reallocation_count, 0, "{delta:?}");
    assert_eq!(delta.deallocation_count, 0, "{delta:?}");
    assert_eq!(delta.allocated_bytes, 0, "{delta:?}");
    assert_eq!(delta.reallocated_bytes, 0, "{delta:?}");
    assert_eq!(delta.deallocated_bytes, 0, "{delta:?}");
}

/**
 * Sample a custom-unit line, release its movement, then replace its buffer value.
 * The final custom-unit owner must be freed by that next sample when no explicit
 * cleanup is requested, reproducing the cycle deallocation regression.
 */
#[test]
fn direct_sampling_reproduces_final_custom_unit_free_without_clear() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let mut buffer = MovementBuffer::new(&axes).unwrap();
    let custom = custom_unit_movement(&axes);

    custom
        .sample_into(Duration::from_millis(500), &mut buffer, true)
        .unwrap();
    assert_eq!(
        buffer
            .commanded_velocity()
            .unwrap()
            .path_velocity()
            .unwrap()
            .unit()
            .symbol(),
        Some("application-specific-distance-unit")
    );
    drop(custom);

    let millimeters = millimeter_movement(&axes);
    let (_, delta) = measure_operation(|| {
        millimeters
            .sample_into(Duration::from_millis(500), &mut buffer, true)
            .unwrap();
        black_box(buffer.position().as_slice());
        black_box(buffer.commanded_velocity());
    });

    assert_eq!(delta.allocation_count, 0, "{delta:?}");
    assert_eq!(delta.reallocation_count, 0, "{delta:?}");
    assert!(delta.deallocation_count > 0, "{delta:?}");
    assert_eq!(delta.allocated_bytes, 0, "{delta:?}");
    assert_eq!(delta.reallocated_bytes, 0, "{delta:?}");
    assert!(delta.deallocated_bytes > 0, "{delta:?}");
    assert_eq!(
        buffer
            .commanded_velocity()
            .unwrap()
            .path_velocity()
            .unwrap()
            .unit(),
        &AxisUnit::Millimeters
    );
}

/**
 * Clear a dropped movement's retained custom unit outside sampling, then prove
 * that the same buffer can sample a millimeter line with zero heap activity.
 */
#[test]
fn clear_velocity_releases_custom_unit_before_reusing_buffer() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let mut buffer = MovementBuffer::new(&axes).unwrap();
    let custom = custom_unit_movement(&axes);

    custom
        .sample_into(Duration::from_millis(500), &mut buffer, true)
        .unwrap();
    drop(custom);

    let (_, cleanup) = measure_operation(|| buffer.clear_velocity());
    assert_eq!(cleanup.allocation_count, 0, "{cleanup:?}");
    assert_eq!(cleanup.reallocation_count, 0, "{cleanup:?}");
    assert!(cleanup.deallocation_count > 0, "{cleanup:?}");
    assert_eq!(cleanup.allocated_bytes, 0, "{cleanup:?}");
    assert_eq!(cleanup.reallocated_bytes, 0, "{cleanup:?}");
    assert!(cleanup.deallocated_bytes > 0, "{cleanup:?}");
    assert!(buffer.commanded_velocity().is_none());

    let millimeters = millimeter_movement(&axes);
    let (_, sample) = measure_operation(|| {
        millimeters
            .sample_into(Duration::from_millis(500), &mut buffer, true)
            .unwrap();
        black_box(buffer.position().as_slice());
        black_box(buffer.commanded_velocity());
    });
    assert_heap_free(sample);
    assert_eq!(buffer.position().as_slice(), &[5.0]);
    assert_eq!(
        buffer
            .commanded_velocity()
            .unwrap()
            .path_velocity()
            .unwrap()
            .unit(),
        &AxisUnit::Millimeters
    );
}

/**
 * Measure one prepared tick while observing borrowed state and ordered events.
 */
fn prepared_tick_is_heap_free(
    executor: &mut MotionExecutor<'_>,
    budget: Duration,
) -> PreparedOutcome {
    let (outcome, delta) = measure_operation(|| {
        let step = executor.tick_prepared(budget).unwrap();
        black_box(step.commanded_position().as_slice());
        black_box(step.commanded_velocity());
        black_box(step.events());
        step.outcome()
    });
    assert_heap_free(delta);
    outcome
}

/**
 * Retire and reclaim a custom-unit movement at a dwell boundary, then continue
 * through a second movement while preserving positions, events and logical time.
 */
#[test]
fn prepared_custom_unit_retirement_reclaim_and_following_movement() {
    let axes = AxisSpace::builder().linear("X").build().unwrap();
    let point = axes.position([0.0]).unwrap();
    let custom = custom_unit_movement(&axes);
    let custom_target = custom.target().clone();
    let millimeters = MotionPlanner::new()
        .plan_linear(
            axes.position([10.0]).unwrap(),
            axes.position([20.0]).unwrap(),
            SECOND,
        )
        .unwrap();
    let millimeter_target = millimeters.target().clone();
    let mut executor = MotionExecutor::new(point).unwrap();
    executor
        .enqueue(TimedMovementPrimitive::new(custom))
        .unwrap();
    executor
        .enqueue(Dwell::new(Duration::from_millis(10)).unwrap())
        .unwrap();
    executor
        .enqueue(TimedMovementPrimitive::new(millimeters))
        .unwrap();
    executor
        .prepare(ExecutionCapacities {
            events: 8,
            proposals: 1,
            retirements: 3,
            transitions: 3,
            velocity: true,
        })
        .unwrap();
    executor.start().unwrap();

    assert_eq!(
        prepared_tick_is_heap_free(&mut executor, SECOND),
        PreparedOutcome::Complete
    );
    let (reclaimed, cleanup) = measure_operation(|| executor.reclaim_retired());
    assert_eq!(reclaimed, 1);
    assert!(cleanup.deallocation_count > 0, "{cleanup:?}");
    assert!(cleanup.deallocated_bytes > 0, "{cleanup:?}");
    assert_eq!(executor.snapshot().commanded_position(), &custom_target);

    assert_eq!(
        prepared_tick_is_heap_free(&mut executor, Duration::from_millis(10)),
        PreparedOutcome::Complete
    );
    assert_eq!(executor.reclaim_retired(), 1);
    assert_eq!(executor.snapshot().commanded_position(), &custom_target);

    assert_eq!(
        prepared_tick_is_heap_free(&mut executor, SECOND / 2),
        PreparedOutcome::Complete
    );
    assert_eq!(executor.snapshot().commanded_position().as_slice(), &[15.0]);
    assert_eq!(
        prepared_tick_is_heap_free(&mut executor, SECOND / 2),
        PreparedOutcome::Complete
    );
    assert_eq!(executor.state(), ExecutionState::Completed);
    assert_eq!(executor.snapshot().commanded_position(), &millimeter_target);
    assert_eq!(
        executor.snapshot().execution_time(),
        2 * SECOND + Duration::from_millis(10)
    );
    assert_eq!(executor.reclaim_retired(), 1);
}
