use std::time::Duration;

use super::*;
use crate::{
    AxisLimit, AxisLimitBoundary, AxisLimits, AxisSpace, FaultDetails, MotionFault, PrimitiveId,
};

struct RejectingValidator;

impl MotionValidator for RejectingValidator {
    /**
     * Return an application fault with a chained cause for conversion tests.
     */
    fn validate(
        &self,
        _context: &ValidationContext<'_>,
        _proposed: &ProposedMotion<'_>,
    ) -> Result<(), ValidationError> {
        Err(ValidationError::new(
            MotionFault::new(
                "test.validation.rejected",
                "test.validator",
                "rejected for test",
                None,
                Duration::ZERO,
                FaultDetails::new().with_metadata("rule", "example"),
            )
            .with_cause(std::io::Error::other("cause")),
        ))
    }
}

/**
 * Build a one-dimensional millimeter coordinate space for validation tests.
 */
fn linear_space() -> AxisSpace {
    AxisSpace::builder().linear("X").build().unwrap()
}

/**
 * Verify the proposal borrows its positions and exposes all ordered segments.
 */
#[test]
fn proposal_borrows_ordered_waypoints_and_stationary_hold_endpoint() {
    let space = linear_space();
    let start = space.position([0.0]).unwrap();
    let first = space.position([2.0]).unwrap();
    let final_target = space.position([5.0]).unwrap();
    let waypoints = [first, final_target];
    let proposal = ProposedMotion::new(&start, &waypoints, Duration::from_secs(3));
    let segments: Vec<_> = proposal.segments().collect();
    assert_eq!(segments.len(), 2);
    assert_eq!(segments[0].start_position().as_slice(), [0.0]);
    assert_eq!(segments[0].target_position().as_slice(), [2.0]);
    assert_eq!(segments[1].target_position().as_slice(), [5.0]);
    assert_eq!(proposal.target_position().as_slice(), [5.0]);

    let hold = ProposedMotion::new(&start, &[], Duration::from_secs(3));
    assert!(hold.segments().next().is_none());
    assert_eq!(hold.target_position(), &start);
}

/**
 * Verify ordered pipeline execution and cloneable cause-preserving faults.
 */
#[test]
fn pipeline_preserves_fault_metadata_and_cause_when_attaching_context() {
    let space = linear_space();
    let start = space.position([0.0]).unwrap();
    let target = space.position([1.0]).unwrap();
    let context = ValidationContext::new(&start, Duration::from_secs(4), Some(PrimitiveId::new(8)));
    let proposal = ProposedMotion::new(
        &start,
        std::slice::from_ref(&target),
        Duration::from_secs(1),
    );
    let mut pipeline = ValidationPipeline::new();
    pipeline.push(RejectingValidator);
    let error = pipeline.validate(&context, &proposal).unwrap_err();
    let clone = error.clone();
    let fault = clone.into_fault(Some(PrimitiveId::new(8)), Duration::from_secs(4));
    assert_eq!(fault.code.as_str(), "test.validation.rejected");
    assert_eq!(fault.execution_time, Duration::from_secs(4));
    assert_eq!(fault.primitive_id, Some(PrimitiveId::new(8)));
    assert_eq!(fault.details.metadata().get("rule").unwrap(), "example");
    assert_eq!(fault.cause().unwrap().to_string(), "cause");
}

/**
 * Verify the built-in validator checks both initial and proposed positions.
 */
#[test]
fn position_limit_validator_checks_initial_and_waypoint_bounds() {
    let space = linear_space();
    let limits = AxisLimits::builder(space.clone())
        .axis("X", AxisLimit::new(Some(-1.0), Some(3.0)).unwrap())
        .build()
        .unwrap();
    let validator = PositionLimitValidator::new(limits);
    let initial = space.position([0.0]).unwrap();
    assert!(validator.validate_initial(&initial).is_ok());
    let outside = space.position([4.0]).unwrap();
    let proposal = ProposedMotion::new(
        &initial,
        std::slice::from_ref(&outside),
        Duration::from_secs(1),
    );
    let context = ValidationContext::new(&initial, Duration::ZERO, None);
    let error = validator.validate(&context, &proposal).unwrap_err();
    assert_eq!(error.fault().code.as_str(), "boundless.axis.position_limit");
    let violation = error.fault().details.position_violation().unwrap();
    assert_eq!(violation.boundary, AxisLimitBoundary::Maximum);
    assert_eq!(violation.value, 4.0);
}

struct RecordValidation<'calls> {
    calls: &'calls std::cell::RefCell<Vec<u8>>,
    order: u8,
}

impl MotionValidator for RecordValidation<'_> {
    /**
     * Record validation order for either a move or a stationary proposal.
     */
    fn validate(
        &self,
        _context: &ValidationContext<'_>,
        _proposed: &ProposedMotion<'_>,
    ) -> Result<(), ValidationError> {
        self.calls.borrow_mut().push(self.order);
        Ok(())
    }
}

/**
 * Invoke validators in registration order and stop before any rule after a rejection.
 */
#[test]
fn pipeline_short_circuits_in_registration_order() {
    let calls = std::cell::RefCell::new(Vec::new());
    let mut pipeline = ValidationPipeline::new();
    for order in [1, 2] {
        pipeline.push(RecordValidation {
            calls: &calls,
            order,
        });
    }
    pipeline.push(RejectingValidator);
    pipeline.push(RecordValidation {
        calls: &calls,
        order: 3,
    });

    let position = linear_space().position([0.0]).unwrap();
    let context = ValidationContext::new(&position, Duration::ZERO, None);
    let hold = ProposedMotion::new(&position, &[], Duration::from_secs(1));
    assert!(pipeline.validate(&context, &hold).is_err());
    assert_eq!(*calls.borrow(), [1, 2]);
}

/**
 * Reject an initial position outside mandatory position limits before publishing an executor.
 */
#[test]
fn executor_refuses_an_invalid_initial_position() {
    use crate::{ExecutionError, MotionExecutor};

    let space = linear_space();
    let limits = AxisLimits::builder(space.clone())
        .axis("X", AxisLimit::new(None, Some(1.0)).unwrap())
        .build()
        .unwrap();
    let executor = MotionExecutor::builder()
        .initial_position(space.position([2.0]).unwrap())
        .validator(PositionLimitValidator::new(limits))
        .build();
    let Err(ExecutionError::InvalidInitialPosition(error)) = executor else {
        panic!("initial position should fail mandatory validation");
    };
    assert_eq!(error.fault().primitive_id, None);
    assert_eq!(error.fault().code.as_str(), "boundless.axis.position_limit");
    assert_eq!(error.fault().execution_time, Duration::ZERO);
}
