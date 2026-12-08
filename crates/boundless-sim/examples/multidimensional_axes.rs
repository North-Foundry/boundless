use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_sim::Simulation;

/**
 * Simulate interpolation over linear, rotary, and application-defined axes.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axis_space = AxisSpace::builder()
        .linear("Carriage")
        .linear("Lift")
        .linear("Reach")
        .rotary("Swivel")
        .generic("Flow", "ml/min")
        .build()?;
    let mut simulation = Simulation::builder()
        .axis_space(axis_space)
        .initial_position([0.0, 0.0, 0.0, 0.0, 0.0])
        .cycle_time(Duration::from_millis(100))
        .build()?;

    simulation.move_linear([10.0, -20.0, 30.0, 90.0, 12.0], Duration::from_secs(1))?;

    let trace = simulation.run()?;
    trace.export_csv("output/multidimensional_axes.csv")?;

    Ok(())
}
