use std::time::Duration;

use boundless_sdk::{
    Dwell, EuclideanMetric, LinearMovement, MotionExecutor, PathCursor, PathMetric,
    TimedMovementPrimitive,
};
use boundless_standard::primitives::Dwell as StandardDwell;

/**
 * Verify canonical standard paths and SDK compatibility paths name the same public types.
 */
#[test]
fn sdk_facade_preserves_standard_crate_paths() -> Result<(), Box<dyn std::error::Error>> {
    let axes = boundless_sdk::AxisSpace::builder()
        .linear("slide")
        .build()?;
    let initial = axes.position([0.0])?;
    let mut executor = MotionExecutor::new(initial)?;
    executor.enqueue(
        LinearMovement::builder()
            .axis("slide", 1.0)
            .timing(Duration::from_secs(1))
            .build()?,
    )?;
    executor.start()?;
    let step = executor.tick(Duration::from_secs(1))?;
    assert_eq!(
        step.snapshot().commanded_position().coordinate("slide")?,
        1.0
    );
    assert_eq!(
        Dwell::new(Duration::from_secs(1))?.duration(),
        StandardDwell::new(Duration::from_secs(1))?.duration()
    );
    assert_eq!(
        EuclideanMetric
            .linear_length(&axes.position([0.0])?, &axes.position([2.0])?)?
            .value(),
        2.0
    );
    let cursor = PathCursor::new(
        boundless_sdk::LinearPath::new(axes.position([0.0])?, axes.position([1.0])?)?,
        EuclideanMetric,
    )?;
    assert_eq!(cursor.position()?.coordinate("slide")?, 0.0);
    assert_eq!(
        TimedMovementPrimitive::new(boundless_sdk::TimedMovement::new(
            boundless_sdk::LinearPath::new(axes.position([0.0])?, axes.position([1.0])?)?,
            Duration::from_secs(1),
        )?)
        .movement()
        .duration(),
        Duration::from_secs(1),
    );
    Ok(())
}
