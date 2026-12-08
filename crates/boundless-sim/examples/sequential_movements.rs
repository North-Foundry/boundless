use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_sim::Simulation;

/**
 * Simulate consecutive absolute moves with a four-millisecond sampling cycle.
 *
 * The five-, eleven-, and eighteen-millisecond movement boundaries all fall between
 * ordinary four-millisecond cycle samples.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axis_space = AxisSpace::builder().linear("X").linear("Y").build()?;
    let mut simulation = Simulation::builder()
        .axis_space(axis_space)
        .initial_position([0.0, 0.0])
        .cycle_time(Duration::from_millis(4))
        .build()?;

    simulation.move_linear([10.0, 0.0], Duration::from_millis(5))?;
    simulation.move_linear([10.0, -6.0], Duration::from_millis(6))?;
    simulation.move_linear([-4.0, -6.0], Duration::from_millis(7))?;

    let trace = simulation.run()?;
    trace.export_csv("output/sequential_movements.csv")?;

    Ok(())
}
