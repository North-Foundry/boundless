use crate::arguments::SimulationArguments;
use boundless_sdk::prelude::*;
use boundless_sim::{ExportError, ExportPaths, Simulation, Trace};
use std::error::Error;

/**
 * Simulation output and the paths produced by the SDK exporter.
 */
pub struct SimulationResult {
    pub trace: Trace,
    pub paths: ExportPaths,
}

/**
 * Build and run the simulator, validate output conflicts, and export files.
 */
pub fn execute(arguments: SimulationArguments) -> Result<SimulationResult, Box<dyn Error>> {
    let mut axis_builder = AxisSpace::builder();
    for name in &arguments.axes {
        axis_builder = axis_builder.linear(name.as_str());
    }
    let axis_space = axis_builder.build()?;
    let mut simulation = Simulation::builder()
        .axis_space(axis_space)
        .initial_position(arguments.initial_position)
        .cycle_time(arguments.cycle_time)
        .build()?;
    for movement in arguments.movements {
        simulation.move_linear(movement.target, movement.timing)?;
    }
    let trace = simulation.run()?;
    let paths: ExportPaths = trace
        .export_csv_with_overwrite(&arguments.output, arguments.overwrite)
        .map_err(|error| -> Box<dyn Error> {
            match error {
                ExportError::AlreadyExists(path) => std::io::Error::new(
                    std::io::ErrorKind::AlreadyExists,
                    format!(
                        "output `{}` already exists; pass --overwrite to replace it",
                        path.display()
                    ),
                )
                .into(),
                other => Box::new(other),
            }
        })?;
    Ok(SimulationResult { trace, paths })
}
