//! Focused planning and executor workloads for the performance consolidation.

mod execution;
mod junction;
mod planning;

use crate::registry::{BenchmarkRegistry, RegistryError};

/**
 * Register the isolated construction, projection, look-ahead, and execution workloads.
 */
pub fn register(registry: &mut BenchmarkRegistry) -> Result<(), RegistryError> {
    planning::register(registry)?;
    junction::register(registry)?;
    execution::register(registry)?;
    Ok(())
}
