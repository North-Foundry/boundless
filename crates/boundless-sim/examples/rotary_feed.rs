use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_sim::Simulation;

/**
 * Simulate a coordinated rotary move programmed in degrees per minute.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axis_space = AxisSpace::builder().rotary("A").rotary("C").build()?;
    let mut simulation = Simulation::builder()
        .axis_space(axis_space)
        .initial_position([0.0, 0.0])
        .cycle_time(Duration::from_millis(10))
        .build()?;

    simulation.move_linear([90.0, -180.0], FeedRate::degrees_per_minute(120.0)?)?;

    let trace = simulation.run()?;
    trace.export_csv("output/rotary_feed.csv")?;
    Ok(())
}
