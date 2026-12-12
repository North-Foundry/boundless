//! Constrained single and batch planning workloads.

use std::hint::black_box;
use std::sync::OnceLock;

use boundless_standard::{ExactStopLookAhead, ForwardBackwardLookAhead};

use super::support::{SequenceFixture, planning_error};
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, ParameterKind,
    ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadSettings,
};
use crate::workloads::common;

/// Single-movement baseline and look-ahead batch planning workload.
pub(super) struct MotionSequencePlanningWorkload;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum PlanningMode {
    Baseline,
    ExactStop,
    ForwardBackward,
}

impl BenchmarkWorkload for MotionSequencePlanningWorkload {
    /**
     * Describe the versioned workload and accepted parameters.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "planning.motion_sequence",
                1,
                "Motion sequence planning",
                "Measures plan_linear_constrained or batch exact-stop and forward/backward planning.",
                BenchmarkCategory::Planning,
                sequence_parameters(),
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
        let mode = planning_mode(common::text(parameters, "mode", ""))?;
        let fixture = SequenceFixture::new(parameters)?;
        if mode == PlanningMode::Baseline && fixture.blocks.len() != 1 {
            return Err(BenchmarkError::new(
                "the single-movement baseline requires one segment",
            ));
        }
        Ok(Box::new(PreparedSequencePlanning { mode, fixture }))
    }
}

struct PreparedSequencePlanning {
    mode: PlanningMode,
    fixture: SequenceFixture,
}

impl PreparedWorkload for PreparedSequencePlanning {
    /**
     * Perform one measured operation on the prepared fixture.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        match self.mode {
            PlanningMode::Baseline => {
                black_box(self.fixture.baseline()?);
            }
            PlanningMode::ExactStop => {
                let plan = self.fixture.plan(&ExactStopLookAhead)?;
                black_box(plan.duration());
            }
            PlanningMode::ForwardBackward => {
                let plan = self.fixture.plan(&ForwardBackwardLookAhead)?;
                black_box(plan.duration());
            }
        }
        Ok(())
    }

    /**
     * Check the workload invariants outside the measured interval.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        if self.mode == PlanningMode::Baseline {
            let movement = self.fixture.baseline()?;
            if movement.duration().is_zero() {
                return Err(BenchmarkError::new("baseline movement has zero duration"));
            }
            return Ok(());
        }

        let strategy: &dyn boundless_sdk::LookAheadStrategy = match self.mode {
            PlanningMode::ExactStop => &ExactStopLookAhead,
            PlanningMode::ForwardBackward => &ForwardBackwardLookAhead,
            PlanningMode::Baseline => unreachable!(),
        };
        let plan = self.fixture.plan(strategy)?;
        if plan.movements().len() != self.fixture.blocks.len()
            || plan.boundary_velocities().len() != self.fixture.blocks.len() + 1
            || plan.duration().is_zero()
            || plan.end_times().len() != self.fixture.blocks.len()
            || plan.boundary_velocities().first() != Some(&0.0)
            || plan.boundary_velocities().last() != Some(&0.0)
        {
            return Err(BenchmarkError::new(
                "motion sequence plan shape or endpoints are invalid",
            ));
        }
        if self.mode == PlanningMode::ExactStop
            && plan
                .boundary_velocities()
                .iter()
                .any(|velocity| *velocity != 0.0)
        {
            return Err(BenchmarkError::new("exact-stop plan has a moving boundary"));
        }
        if self.mode == PlanningMode::ForwardBackward
            && self.fixture.blocks.len() > 1
            && plan.boundary_velocities()[1..plan.boundary_velocities().len() - 1]
                .iter()
                .all(|velocity| *velocity == 0.0)
        {
            return Err(BenchmarkError::new(
                "forward/backward plan has no nonzero interior boundary",
            ));
        }
        Ok(())
    }
}

/**
 * Declare shared inputs for the linear baseline and batch strategy variants.
 */
fn sequence_parameters() -> Vec<ParameterSpec> {
    vec![
        ParameterSpec::required("segment_count", ParameterKind::Integer),
        ParameterSpec::required("axis_count", ParameterKind::Integer),
        ParameterSpec::required("mode", ParameterKind::Text),
    ]
}

/**
 * Parse the stable planning-mode identifier from the workload definition.
 */
fn planning_mode(value: &str) -> Result<PlanningMode, BenchmarkError> {
    match value {
        "baseline" => Ok(PlanningMode::Baseline),
        "exact_stop" => Ok(PlanningMode::ExactStop),
        "forward_backward" => Ok(PlanningMode::ForwardBackward),
        other => Err(BenchmarkError::new(format!(
            "unsupported planning mode {other:?}"
        ))),
    }
}

/**
 * Register the constrained baseline and batch planning workload.
 */
pub(super) fn register(
    registry: &mut crate::registry::BenchmarkRegistry,
) -> Result<(), crate::registry::RegistryError> {
    registry.register(MotionSequencePlanningWorkload)?;
    Ok(())
}

impl SequenceFixture {
    /**
     * Run the original constrained single-movement planning API.
     */
    fn baseline(&self) -> Result<boundless_sdk::TimedMovement, BenchmarkError> {
        self.planner
            .plan_linear_constrained(
                self.start.clone(),
                self.first_target.clone(),
                self.feed,
                &self.limits,
                &self.law,
            )
            .map_err(planning_error)
    }
}
