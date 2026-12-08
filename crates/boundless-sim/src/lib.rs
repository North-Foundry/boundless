//! Deterministic virtual execution and commanded position traces.
#![forbid(unsafe_code)]

mod error;
mod export;
mod generic_simulation;
mod simulation;
mod simulation_builder;
mod trace;
mod virtual_clock;

pub use error::SimulationError;
pub use export::{ExportError, ExportPaths};
pub use generic_simulation::{GenericSimulationError, RunOutcome, drive_executor};
pub use simulation::Simulation;
pub use simulation_builder::SimulationBuilder;
pub use trace::{Trace, TraceMetadata, TraceMovement, TraceSample};
