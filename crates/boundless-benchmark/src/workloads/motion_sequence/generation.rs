//! Nonzero boundary profile generation workload.

use std::hint::black_box;
use std::sync::OnceLock;
use std::time::Duration;

use boundless_sdk::{MotionLaw, ProgressConstraints};
use boundless_standard::TrapezoidalProfileGenerator;

use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, PreparedWorkload,
    WorkloadDescriptor, WorkloadSettings,
};

/// Nonzero-boundary profile generation workload.
pub(super) struct MotionSequenceGenerationWorkload;

impl BenchmarkWorkload for MotionSequenceGenerationWorkload {
    /**
     * Describe the versioned workload and accepted parameters.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "planning.motion_sequence_generation",
                1,
                "Nonzero motion profile generation",
                "Generates one unit-distance trapezoidal profile per operation with nonzero entry and exit speeds.",
                BenchmarkCategory::Planning,
                Vec::new(),
            )
        })
    }

    /**
     * Validate inputs and construct fixtures outside measurement.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let constraints = ProgressConstraints::new(Some(60.0), Some(1_000.0), Some(1_000.0), None)
            .map_err(|error| BenchmarkError::new(error.to_string()))?;
        Ok(Box::new(PreparedNonzeroGeneration {
            law: TrapezoidalProfileGenerator,
            constraints,
        }))
    }
}

/**
 * Register the isolated nonzero-boundary profile generation workload.
 */
pub(super) fn register(
    registry: &mut crate::registry::BenchmarkRegistry,
) -> Result<(), crate::registry::RegistryError> {
    registry.register(MotionSequenceGenerationWorkload)?;
    Ok(())
}

struct PreparedNonzeroGeneration {
    law: TrapezoidalProfileGenerator,
    constraints: ProgressConstraints,
}

impl PreparedWorkload for PreparedNonzeroGeneration {
    /**
     * Perform one measured operation on the prepared fixture.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let profile = self
            .law
            .generate_between(&self.constraints, 20.0, 15.0)
            .map_err(|error| BenchmarkError::new(error.to_string()))?;
        black_box(profile.duration());
        Ok(())
    }

    /**
     * Check the workload invariants outside the measured interval.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        let profile = self
            .law
            .generate_between(&self.constraints, 20.0, 15.0)
            .map_err(|error| BenchmarkError::new(error.to_string()))?;
        let start = profile
            .sample(Duration::ZERO)
            .map_err(|error| BenchmarkError::new(error.to_string()))?;
        let end = profile
            .sample(profile.duration())
            .map_err(|error| BenchmarkError::new(error.to_string()))?;
        if profile.duration().is_zero()
            || start.velocity() != Some(20.0)
            || end.velocity() != Some(15.0)
        {
            return Err(BenchmarkError::new(
                "generated profile lost its nonzero boundary velocities",
            ));
        }
        Ok(())
    }
}
