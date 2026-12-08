use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_sim::Simulation;

/**
 * Simulate linear movements programmed with distinct feed rates.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axis_space = AxisSpace::builder().linear("X").linear("Y").build()?;
    let mut simulation = Simulation::builder()
        .axis_space(axis_space)
        .initial_position([0.0, 0.0])
        .cycle_time(Duration::from_millis(10))
        .build()?;

    simulation.move_linear([30.0, 40.0], FeedRate::millimeters_per_minute(600.0)?)?;
    simulation.move_linear([30.0, 60.0], FeedRate::millimeters_per_second(5.0)?)?;

    let trace = simulation.run()?;
    trace.export_csv("output/feed_programming.csv")?;
    Ok(())
}
