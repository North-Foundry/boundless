mod sampling;
use std::time::Duration;

use boundless_sdk::prelude::*;

/**
 * Run duration- and feed-programmed moves while preserving endpoint continuity.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axis_space = AxisSpace::builder().linear("X").linear("Y").build()?;
    let start = axis_space.position([0.0, 0.0])?;
    let planner = MotionPlanner::new();
    let target_0 = axis_space.position([10.0, 0.0])?;
    let target_1 = axis_space.position([10.0, 20.0])?;
    let target_2 = axis_space.position([25.0, 20.0])?;
    let target_3 = axis_space.position([25.0, 20.0])?;
    let movements = [
        planner.plan_linear(start, target_0.clone(), Duration::from_secs(1))?,
        planner.plan_linear(
            target_0,
            target_1.clone(),
            FeedRate::millimeters_per_minute(600.0)?,
        )?,
        planner.plan_linear(
            target_1,
            target_2.clone(),
            FeedRate::millimeters_per_second(5.0)?,
        )?,
        planner.plan_linear(target_2, target_3, Duration::from_millis(250))?,
    ];
    sampling::print_samples(&movements, Duration::from_millis(10))?;
    Ok(())
}
