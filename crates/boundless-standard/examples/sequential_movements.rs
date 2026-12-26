mod sampling;
use std::time::Duration;

use boundless_sdk::prelude::*;

/**
 * Sample consecutive absolute moves with a four-millisecond sampling cycle.
 *
 * The five-, eleven-, and eighteen-millisecond movement boundaries all fall between
 * ordinary four-millisecond cycle samples.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axis_space = AxisSpace::builder().linear("X").linear("Y").build()?;
    let start = axis_space.position([0.0, 0.0])?;
    let planner = MotionPlanner::new();
    let target_0 = axis_space.position([10.0, 0.0])?;
    let target_1 = axis_space.position([10.0, -6.0])?;
    let target_2 = axis_space.position([-4.0, -6.0])?;
    let movements = [
        planner.plan_linear(start, target_0.clone(), Duration::from_millis(5))?,
        planner.plan_linear(target_0, target_1.clone(), Duration::from_millis(6))?,
        planner.plan_linear(target_1, target_2, Duration::from_millis(7))?,
    ];
    sampling::print_samples(&movements, Duration::from_millis(4))?;
    Ok(())
}
