//! Built-in Boundless workloads.

mod axes;
mod common;
mod execution;
mod geometry;
mod mathematics;
mod planning;
mod profiles;
mod simulation;

use crate::registry::{BenchmarkRegistry, RegistryError};

/**
 * Register every workload implementation shipped with this worker.
 */
pub fn register_all(registry: &mut BenchmarkRegistry) -> Result<(), RegistryError> {
    mathematics::register(registry)?;
    axes::register(registry)?;
    geometry::register(registry)?;
    profiles::register(registry)?;
    planning::register(registry)?;
    execution::register(registry)?;
    simulation::register(registry)?;
    Ok(())
}
