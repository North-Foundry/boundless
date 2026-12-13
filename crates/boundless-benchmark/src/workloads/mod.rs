//! Built-in Boundless workloads.

mod axes;
mod common;
mod consolidation;
mod contour;
mod execution;
mod geometry;
mod kinematics;
mod kinematics_inverse;
mod kinematics_prepared;
mod kinematics_trajectory;
mod least_squares;
mod least_squares_setup;
mod mathematics;
mod motion_sequence;
mod planning;
mod prepared_execution;
mod profiles;
mod simulation;
mod solver_choice;

use crate::registry::{BenchmarkRegistry, RegistryError};

/**
 * Register every workload implementation shipped with this worker.
 */
pub fn register_all(registry: &mut BenchmarkRegistry) -> Result<(), RegistryError> {
    mathematics::register(registry)?;
    least_squares::register(registry)?;
    least_squares_setup::register(registry)?;
    axes::register(registry)?;
    geometry::register(registry)?;
    contour::register(registry)?;
    consolidation::register(registry)?;
    kinematics::register(registry)?;
    kinematics_inverse::register(registry)?;
    kinematics_prepared::register(registry)?;
    kinematics_trajectory::register(registry)?;
    profiles::register(registry)?;
    planning::register(registry)?;
    motion_sequence::register(registry)?;
    execution::register(registry)?;
    prepared_execution::register(registry)?;
    simulation::register(registry)?;
    Ok(())
}
