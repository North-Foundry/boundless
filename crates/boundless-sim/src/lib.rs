//! Deterministic virtual execution and commanded position traces.
#![forbid(unsafe_code)]

mod error;
mod export;
mod simulation;
mod simulation_builder;
mod trace;
mod virtual_clock;

pub use error::SimulationError;
pub use export::{ExportError, ExportPaths};
pub use simulation::Simulation;
pub use simulation_builder::SimulationBuilder;
pub use trace::{Trace, TraceMetadata, TraceMovement, TraceSample};
