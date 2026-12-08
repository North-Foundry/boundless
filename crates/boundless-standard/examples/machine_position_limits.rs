use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::{LinearMovement, PositionLimitValidator};

/**
 * Apply inclusive machine position limits to every proposal made by the executor.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axes = AxisSpace::builder().linear("Z").build()?;
    let limits = AxisLimits::builder(axes.clone())
        .axis("Z", AxisLimit::new(Some(-400.0), Some(0.0))?)
        .build()?;
    let mut executor = MotionExecutor::builder()
        .initial_position(axes.position([0.0])?)
        .validator(PositionLimitValidator::new(limits))
        .build()?;
    executor.enqueue(
        LinearMovement::builder()
            .target(AxisTarget::new("Z", -405.0))
            .timing(Duration::from_secs(2))
            .build()?,
    )?;
    executor.start()?;
    let valid = executor.tick(Duration::from_secs(1))?;
    assert_eq!(
        valid.snapshot().commanded_position().coordinate("Z")?,
        -202.5
    );
    let rejected = executor
        .tick(Duration::from_secs(1))
        .expect_err("requested Z exceeds its minimum");
    let fault = rejected.fault().expect("active validator fault");
    assert_eq!(fault.code.as_str(), "boundless.axis.position_limit");
    let violation = fault
        .details
        .position_violation()
        .expect("typed axis limit details");
    assert_eq!(violation.axis_name, "Z");
    assert_eq!(violation.boundary, AxisLimitBoundary::Minimum);
    assert_eq!(violation.bound, -400.0);
    assert_eq!(violation.value, -405.0);
    assert_eq!(
        executor.snapshot().commanded_position(),
        valid.snapshot().commanded_position()
    );
    println!(
        "{} rejected Z={} {} and preserved Z=-202.5 mm",
        fault.code, violation.value, violation.unit
    );
    Ok(())
}
