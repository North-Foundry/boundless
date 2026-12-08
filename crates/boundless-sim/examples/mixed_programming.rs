use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_sim::Simulation;

/**
 * Run duration- and feed-programmed moves while preserving endpoint continuity.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axis_space = AxisSpace::builder().linear("X").linear("Y").build()?;
    let mut simulation = Simulation::builder()
        .axis_space(axis_space)
        .initial_position([0.0, 0.0])
        .cycle_time(Duration::from_millis(10))
        .build()?;

    simulation.move_linear([10.0, 0.0], Duration::from_secs(1))?;
    simulation.move_linear([10.0, 20.0], FeedRate::millimeters_per_minute(600.0)?)?;
    simulation.move_linear([25.0, 20.0], FeedRate::millimeters_per_second(5.0)?)?;
    simulation.move_linear([25.0, 20.0], Duration::from_millis(250))?;

    let trace = simulation.run()?;
    trace.export_csv("output/mixed_programming.csv")?;
    Ok(())
}
