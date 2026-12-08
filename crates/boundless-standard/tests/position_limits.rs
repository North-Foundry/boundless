use std::time::Duration;

use boundless_core::{
    AxisLimit, AxisLimitBoundary, AxisLimits, AxisSpace, ExecutionError, MotionExecutor,
};
use boundless_standard::{primitives::LinearMovement, validation::PositionLimitValidator};

/**
 * Build a one-dimensional millimeter coordinate space for position-limit tests.
 */
fn linear_space() -> AxisSpace {
    AxisSpace::builder().linear("X").build().unwrap()
}

/**
 * Reject an initial commanded position outside its configured inclusive bounds.
 */
#[test]
fn executor_rejects_an_invalid_initial_position() {
    let space = linear_space();
    let limits = AxisLimits::builder(space.clone())
        .axis("X", AxisLimit::new(None, Some(1.0)).unwrap())
        .build()
        .unwrap();
    let result = MotionExecutor::builder()
        .initial_position(space.position([2.0]).unwrap())
        .validator(PositionLimitValidator::new(limits))
        .build();

    let Err(ExecutionError::InvalidInitialPosition(error)) = result else {
        panic!("initial position should fail mandatory validation");
    };
    let fault = error.fault();
    assert_eq!(fault.primitive_id, None);
    assert_eq!(fault.code.as_str(), "boundless.axis.position_limit");
    assert_eq!(fault.source.as_str(), "validator");
    assert_eq!(fault.execution_time, Duration::ZERO);
    assert_eq!(
        fault.details.position_violation().unwrap().boundary,
        AxisLimitBoundary::Maximum
    );
    assert!(fault.cause().is_some());
}

/**
 * Reject a real linear movement beyond a bound without committing its target or time.
 */
#[test]
fn executor_rejects_out_of_bounds_motion_without_committing_it() {
    let space = linear_space();
    let initial = space.position([0.0]).unwrap();
    let limits = AxisLimits::builder(space.clone())
        .axis("X", AxisLimit::new(Some(-1.0), Some(3.0)).unwrap())
        .build()
        .unwrap();
    let mut executor = MotionExecutor::builder()
        .initial_position(initial.clone())
        .validator(PositionLimitValidator::new(limits))
        .build()
        .unwrap();
    executor
        .enqueue(
            LinearMovement::builder()
                .axis("X", 4.0)
                .timing(Duration::from_secs(1))
                .build()
                .unwrap(),
        )
        .unwrap();
    executor.start().unwrap();

    let error = executor.tick(Duration::from_secs(1)).unwrap_err();
    let fault = error.fault().unwrap();
    assert_eq!(fault.code.as_str(), "boundless.axis.position_limit");
    assert_eq!(fault.source.as_str(), "validator");
    assert_eq!(fault.execution_time, Duration::ZERO);
    let violation = fault.details.position_violation().unwrap();
    assert_eq!(violation.boundary, AxisLimitBoundary::Maximum);
    assert_eq!(violation.value, 4.0);
    assert!(fault.cause().is_some());
    assert_eq!(executor.snapshot().commanded_position(), &initial);
    assert_eq!(executor.snapshot().execution_time(), Duration::ZERO);
}
