mod sampling;
use std::time::Duration;

use boundless_sdk::prelude::*;

/**
 * Sample linear movements programmed with distinct feed rates.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axis_space = AxisSpace::builder().linear("X").linear("Y").build()?;
    let start = axis_space.position([0.0, 0.0])?;
    let planner = MotionPlanner::new();
    let target_0 = axis_space.position([30.0, 40.0])?;
    let target_1 = axis_space.position([30.0, 60.0])?;
    let movements = [
        planner.plan_linear(
            start,
            target_0.clone(),
            FeedRate::millimeters_per_minute(600.0)?,
        )?,
        planner.plan_linear(target_0, target_1, FeedRate::millimeters_per_second(5.0)?)?,
    ];
    sampling::print_samples(&movements, Duration::from_millis(10))?;
    Ok(())
}
