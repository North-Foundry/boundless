use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::LinearMovement;

/**
 * Pause a movement while retaining its position and logical execution time.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("slide").build()?;
    let mut executor = MotionExecutor::new(axes.position([0.0])?)?;
    executor.enqueue(
        LinearMovement::builder()
            .target(AxisTarget::new("slide", 10.0))
            .timing(Duration::from_secs(2))
            .build()?,
    )?;
    executor.start()?;
    let halfway = executor.tick(Duration::from_secs(1))?;
    assert_eq!(
        halfway
            .snapshot()
            .commanded_position()
            .coordinate("slide")?,
        5.0
    );
    executor.pause()?;

    let paused = executor.tick(Duration::from_secs(10))?;
    assert_eq!(paused.snapshot().execution_time(), Duration::from_secs(1));
    assert_eq!(paused.remaining_time(), Duration::from_secs(10));
    assert_eq!(
        paused.snapshot().active_primitive(),
        halfway.snapshot().active_primitive()
    );
    assert_eq!(
        paused.snapshot().commanded_position(),
        halfway.snapshot().commanded_position()
    );
    executor.resume()?;
    let completed = executor.tick(Duration::from_secs(1))?;
    assert_eq!(
        completed.snapshot().execution_time(),
        Duration::from_secs(2)
    );
    assert_eq!(
        completed
            .snapshot()
            .commanded_position()
            .coordinate("slide")?,
        10.0
    );
    println!("Paused at 5 mm and completed at 10 mm after 2 seconds of logical time");
    Ok(())
}
