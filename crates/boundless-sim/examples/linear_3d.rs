use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_sim::Simulation;

/**
 * Simulate a synchronized three-axis linear move and export its trace.
 */
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let axis_space = AxisSpace::builder()
        .linear("X")
        .linear("Y")
        .linear("Z")
        .build()?;
    let mut simulation = Simulation::builder()
        .axis_space(axis_space)
        .initial_position([0.0, 0.0, 0.0])
        .cycle_time(Duration::from_millis(1))
        .build()?;

    simulation.move_linear([10.0, 20.0, 30.0], Duration::from_secs(2))?;

    let trace = simulation.run()?;
    trace.export_csv("output/linear_3d.csv")?;

    Ok(())
}
