use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::LinearMovement;

/**
 * Resolve absolute and incremental partial targets in a six-axis mixed-unit space.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .linear("U")
        .linear("V")
        .rotary("swivel")
        .build()?;
    let mut executor = MotionExecutor::new(axes.position([2.0, 0.0, 0.0, 4.0, 0.0, 90.0])?)?;
    executor.enqueue(
        LinearMovement::builder()
            .target(AxisTarget::new("X", 10.0))
            .target(AxisTarget::new("U", 16.0))
            .target(AxisTarget::new("swivel", 120.0))
            .timing(Duration::from_secs(1))
            .build()?,
    )?;
    executor.enqueue(
        LinearMovement::builder()
            .distance_mode(DistanceMode::Incremental)
            .target(AxisTarget::new("X", -3.0))
            .target(AxisTarget::new("V", 5.0))
            .timing(Duration::from_secs(1))
            .build()?,
    )?;
    executor.start()?;
    let step = executor.tick(Duration::from_secs(2))?;
    let target = step.snapshot().commanded_position().as_slice();
    assert_eq!(target, &[7.0, 0.0, 0.0, 16.0, 5.0, 120.0]);
    println!("Final commanded position {target:?}");
    Ok(())
}
