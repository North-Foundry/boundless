mod sampling;
use std::time::Duration;

use boundless_sdk::prelude::*;

/**
 * Sample a coordinated rotary move programmed in degrees per minute.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axis_space = AxisSpace::builder().rotary("A").rotary("C").build()?;
    let start = axis_space.position([0.0, 0.0])?;
    let planner = MotionPlanner::new();
    let target = axis_space.position([90.0, -180.0])?;
    let movements = [planner.plan_linear(start, target, FeedRate::degrees_per_minute(120.0)?)?];
    sampling::print_samples(&movements, Duration::from_millis(10))?;
    Ok(())
}
