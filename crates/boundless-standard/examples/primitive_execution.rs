use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::{Dwell, LinearMovement, TimedMovementPrimitive};

/**
 * Execute a feed move, dwell, and timed path with one caller-supplied budget.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("slide").build()?;
    let mut executor = MotionExecutor::new(axes.position([0.0])?)?;
    let linear = executor.enqueue(
        LinearMovement::builder()
            .target(AxisTarget::new("slide", 4.0))
            .timing(FeedRate::millimeters_per_second(4.0)?)
            .build()?,
    )?;
    let dwell = executor.enqueue(Dwell::new(Duration::from_millis(250))?)?;
    let timed_path = LinearPath::new(axes.position([4.0])?, axes.position([6.0])?)?;
    let timed = executor.enqueue(TimedMovementPrimitive::new(TimedMovement::new(
        timed_path,
        Duration::from_millis(500),
    )?))?;

    executor.start()?;
    let step = executor.tick(Duration::from_secs(2))?;
    let mut completed = Vec::new();
    for event in step.events() {
        if let ExecutionEvent::PrimitiveCompleted {
            primitive_id,
            execution_time,
            position,
        } = event
        {
            completed.push((*primitive_id, execution_time.as_millis()));
            println!(
                "Primitive {} completed at {} ms with {:?}",
                primitive_id.value(),
                execution_time.as_millis(),
                position.as_slice()
            );
        }
    }
    assert_eq!(completed, [(linear, 1000), (dwell, 1250), (timed, 1750)]);
    assert_eq!(step.snapshot().state(), ExecutionState::Completed);
    assert_eq!(
        step.snapshot().commanded_position().coordinate("slide")?,
        6.0
    );
    assert_eq!(step.remaining_time(), Duration::from_millis(250));
    Ok(())
}
