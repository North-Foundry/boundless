use std::time::Duration;

use boundless_core::{AxisLimit, AxisLimits, AxisSpace, MotionExecutor};
use boundless_standard::{Dwell, LinearMovement, PositionLimitValidator};

/**
 * Execute standard types through core alone, without the SDK or simulator.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("slide").build()?;
    let limits = AxisLimits::builder(axes.clone())
        .axis("slide", AxisLimit::new(Some(0.0), Some(10.0))?)
        .build()?;
    let mut executor = MotionExecutor::builder()
        .initial_position(axes.position([0.0])?)
        .validator(PositionLimitValidator::new(limits))
        .build()?;
    executor.enqueue(
        LinearMovement::builder()
            .axis("slide", 4.0)
            .timing(Duration::from_secs(1))
            .build()?,
    )?;
    executor.enqueue(Dwell::new(Duration::from_millis(250))?)?;
    executor.start()?;
    let step = executor.tick(Duration::from_millis(1_250))?;
    assert_eq!(
        step.snapshot().commanded_position().coordinate("slide")?,
        4.0
    );
    println!("Boundless standard crate completed both primitives.");
    Ok(())
}
