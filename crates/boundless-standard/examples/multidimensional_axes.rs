mod sampling;
use std::time::Duration;

use boundless_sdk::prelude::*;

/**
 * Sample interpolation over linear, rotary, and application-defined axes.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axis_space = AxisSpace::builder()
        .linear("Carriage")
        .linear("Lift")
        .linear("Reach")
        .rotary("Swivel")
        .generic("Flow", "ml/min")
        .build()?;
    let start = axis_space.position([0.0, 0.0, 0.0, 0.0, 0.0])?;
    let planner = MotionPlanner::new();
    let target = axis_space.position([10.0, -20.0, 30.0, 90.0, 12.0])?;
    let movements = [planner.plan_linear(start, target, Duration::from_secs(1))?];
    sampling::print_samples(&movements, Duration::from_millis(100))?;
    Ok(())
}
