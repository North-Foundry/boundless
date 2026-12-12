//! Batched look-ahead planning and execution workloads.

mod execution;
mod generation;
mod planning;
mod support;

/**
 * Register sequence planning, nonzero profile generation, and planned FIFO
 * execution workloads.
 */
pub fn register(
    registry: &mut crate::registry::BenchmarkRegistry,
) -> Result<(), crate::registry::RegistryError> {
    planning::register(registry)?;
    generation::register(registry)?;
    execution::register(registry)?;
    Ok(())
}
