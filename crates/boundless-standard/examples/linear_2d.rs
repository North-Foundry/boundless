mod sampling;
use std::time::Duration;

use boundless_sdk::prelude::*;

/**
 * Sample a synchronized two-axis linear move and print its coordinates.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axis_space = AxisSpace::builder().linear("X").linear("Y").build()?;
    let start = axis_space.position([0.0, 0.0])?;
    let planner = MotionPlanner::new();
    let target = axis_space.position([10.0, 10.0])?;
    let movements = [planner.plan_linear(start, target, Duration::from_secs(2))?];
    sampling::print_samples(&movements, Duration::from_millis(10))?;
    Ok(())
}
