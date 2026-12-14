//! Batched look-ahead planning and execution workloads.

mod execution;
mod generation;
mod law;
mod planning;
mod profile_cases;
mod reachability;
mod sampling;
mod streaming;
mod support;

/**
 * Register sequence planning, nonzero profile generation, and planned FIFO
 * execution workloads.
 */
pub fn register(
    registry: &mut crate::registry::BenchmarkRegistry,
) -> Result<(), crate::registry::RegistryError> {
    planning::register(registry)?;
    registry.register(streaming::StreamingWorkload)?;
    generation::register(registry)?;
    profile_cases::register(registry)?;
    reachability::register(registry)?;
    sampling::register(registry)?;
    execution::register(registry)?;
    Ok(())
}
