use std::{cell::RefCell, time::Duration};

use boundless_sdk::prelude::*;
use boundless_standard::{Dwell, LinearMovement, TimedMovementPrimitive};

#[path = "../examples/adaptive_contour_movement.rs"]
mod adaptive_contour_movement;
#[path = "../examples/adaptive_movement.rs"]
mod adaptive_movement;

use adaptive_contour_movement::AdaptiveContourMovement;
use adaptive_movement::AdaptiveMovement;

struct ObserveContour<'records> {
    records: &'records RefCell<Vec<(PrimitiveId, Vec<Position>)>>,
    rejected_corner: Option<Position>,
}

impl MotionValidator for ObserveContour<'_> {
    /**
     * Inspect represented segment endpoints and optionally reject a crossed corner.
     */
    fn validate(
        &self,
        context: &ValidationContext<'_>,
        motion: &ProposedMotion<'_>,
    ) -> Result<(), ValidationError> {
        if let Some(identifier) = context.primitive_id() {
            let endpoints = motion
                .segments()
                .map(|segment| segment.target_position().clone())
                .collect();
            self.records.borrow_mut().push((identifier, endpoints));
        }
        if self
            .rejected_corner
            .as_ref()
            .is_some_and(|corner| motion.waypoints().contains(corner))
        {
            return Err(ValidationError::new(MotionFault::new(
                "example.contour.rejected_corner",
                "example.validator",
                "represented corner is forbidden",
                context.primitive_id(),
                context.execution_time(),
                FaultDetails::new().with_metadata("waypoint", "corner"),
            )));
        }
        Ok(())
    }
}

/**
 * Execute native and external primitives in one FIFO and observe a multisegment reversal.
 */
#[test]
fn heterogeneous_queue_keeps_the_contour_active_during_reversal()
-> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("U")
        .linear("V")
        .build()?;
    let records = RefCell::new(Vec::new());
    let mut executor = MotionExecutor::builder()
        .initial_position(axes.position([0.0, 0.0, 0.0, 0.0])?)
        .validator(ObserveContour {
            records: &records,
            rejected_corner: None,
        })
        .build()?;
    let linear = executor.enqueue(
        LinearMovement::builder()
            .target(AxisTarget::new("X", 1.0))
            .timing(Duration::from_secs(1))
            .build()?,
    )?;
    let adaptive = executor.enqueue(AdaptiveMovement::new(
        axes.position([1.0, 0.0, 0.0, 0.0])?,
        axes.position([9.0, 0.0, 0.0, 0.0])?,
    )?)?;
    let dwell = executor.enqueue(Dwell::new(Duration::from_millis(500))?)?;
    let contour = executor.enqueue(AdaptiveContourMovement::new(&axes, 9.0)?)?;
    let timed_path = LinearPath::new(
        axes.position([11.0, 2.0, 2.0, 2.0])?,
        axes.position([12.0, 2.0, 2.0, 2.0])?,
    )?;
    let timed = executor.enqueue(TimedMovementPrimitive::new(TimedMovement::new(
        timed_path,
        Duration::from_secs(1),
    )?))?;

    executor.start()?;
    let mut completed = Vec::new();
    for second in 1..=12 {
        let step = executor.tick(Duration::from_secs(1))?;
        completed.extend(step.events().iter().filter_map(|event| {
            if let ExecutionEvent::PrimitiveCompleted {
                primitive_id,
                execution_time,
                ..
            } = event
            {
                Some((*primitive_id, execution_time.as_millis()))
            } else {
                None
            }
        }));
        if (7..=10).contains(&second) {
            assert_eq!(step.snapshot().active_primitive(), Some(contour));
            assert_eq!(step.snapshot().pending_count(), 1);
        }
        if step.snapshot().state() == ExecutionState::Completed {
            break;
        }
    }

    assert_eq!(
        completed,
        [
            (linear, 1000),
            (adaptive, 5500),
            (dwell, 6000),
            (contour, 10750),
            (timed, 11750)
        ]
    );
    assert_eq!(
        executor.snapshot().commanded_position().as_slice(),
        &[12.0, 2.0, 2.0, 2.0]
    );
    let reverse = [
        axes.position([11.0, 2.0, 0.0, 0.0])?,
        axes.position([11.0, 0.0, 0.0, 0.0])?,
        axes.position([10.0, 0.0, 0.0, 0.0])?,
    ];
    assert!(
        records
            .borrow()
            .iter()
            .any(|(identifier, endpoints)| *identifier == contour && endpoints == &reverse)
    );
    Ok(())
}

/**
 * Reject a contour corner even though the same tick's final target would be allowed.
 */
#[test]
fn custom_validator_can_reject_an_intermediate_contour_corner()
-> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("U")
        .linear("V")
        .build()?;
    let start = axes.position([0.0; 4])?;
    let records = RefCell::new(Vec::new());
    let mut executor = MotionExecutor::builder()
        .initial_position(start.clone())
        .validator(ObserveContour {
            records: &records,
            rejected_corner: Some(axes.position([2.0, 0.0, 0.0, 0.0])?),
        })
        .build()?;
    let contour = executor.enqueue(AdaptiveContourMovement::new(&axes, 0.0)?)?;
    executor.start()?;
    let error = executor
        .tick(Duration::from_secs(1))
        .expect_err("corner must be rejected");
    let fault = error.fault().expect("dynamic motion fault");
    assert_eq!(fault.code.as_str(), "example.contour.rejected_corner");
    assert_eq!(fault.source.as_str(), "example.validator");
    assert_eq!(fault.primitive_id, Some(contour));
    assert_eq!(fault.details.metadata()["waypoint"], "corner");
    assert_eq!(executor.snapshot().commanded_position(), &start);
    assert_eq!(executor.snapshot().execution_time(), Duration::ZERO);
    let records = records.borrow();
    assert_eq!(
        records[0].1.last().unwrap().as_slice(),
        &[2.0, 2.0, 2.0, 0.0]
    );
    Ok(())
}
