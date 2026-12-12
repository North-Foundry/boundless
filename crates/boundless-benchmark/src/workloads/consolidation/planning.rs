//! Isolated public affine and look-ahead planning workloads.

use std::cell::RefCell;
use std::hint::black_box;
use std::sync::OnceLock;

use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, FeedRate, LinearPath, LookAheadStrategy, MotionBlock,
    MotionLaw, MotionPlanner, Path, PlanningError, PlanningSegment, Position, Scalar,
};
use boundless_standard::{ForwardBackwardLookAhead, TrapezoidalProfileGenerator};

use super::super::common;
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, ParameterKind,
    ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadSettings,
};

/// Construct one affine path from coordinates prepared before timing.
pub struct AffineConstructionWorkload;
/// Project configured per-axis limits onto one affine path.
pub struct AffineProjectionWorkload;
/// Measure strategy planning against captured public segment constraints.
pub struct LookAheadWorkload;
/// Compare sequence planning with optional planner decision diagnostics.
pub struct PlanningDiagnosticsWorkload;

impl BenchmarkWorkload for AffineConstructionWorkload {
    /**
     * Return the benchmark workload descriptor.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            descriptor(
                "planning.affine_construction",
                "Affine path construction",
                "Constructs a LinearPath from prebuilt endpoints.",
                parameters(),
            )
        })
    }

    /**
     * Prepare validated inputs and reusable state for this workload.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let (start, target, limits) = fixture(common::axis_count(parameters)?)?;
        Ok(Box::new(PreparedAffineConstruction {
            start,
            target,
            expected: limits,
        }))
    }
}

struct PreparedAffineConstruction {
    start: Position,
    target: Position,
    expected: AxisKinematicLimits,
}

impl PreparedWorkload for PreparedAffineConstruction {
    /**
     * Run one measured workload operation.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        black_box(LinearPath::new(self.start.clone(), self.target.clone()).map_err(error)?);
        Ok(())
    }

    /**
     * Check the workload result outside the measured operation.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        let path = LinearPath::new(self.start.clone(), self.target.clone()).map_err(error)?;
        let mut start = vec![0.0; path.axis_space().dimension()];
        let mut target = vec![0.0; path.axis_space().dimension()];
        path.sample(0.0, &mut start).map_err(error)?;
        path.sample(1.0, &mut target).map_err(error)?;
        if start != self.start.as_slice()
            || target != self.target.as_slice()
            || self.expected.axis_space() != self.start.axis_space()
        {
            return Err(BenchmarkError::new(
                "affine construction changed endpoint or axis identity",
            ));
        }
        Ok(())
    }
}

impl BenchmarkWorkload for AffineProjectionWorkload {
    /**
     * Return the benchmark workload descriptor.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            descriptor(
                "planning.affine_projection",
                "Affine constraint projection",
                "Projects per-axis limits for a prebuilt affine movement.",
                parameters(),
            )
        })
    }

    /**
     * Prepare validated inputs and reusable state for this workload.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let (start, target, limits) = fixture(common::axis_count(parameters)?)?;
        Ok(Box::new(PreparedAffineProjection {
            start,
            target,
            limits,
        }))
    }
}

struct PreparedAffineProjection {
    start: Position,
    target: Position,
    limits: AxisKinematicLimits,
}

impl PreparedWorkload for PreparedAffineProjection {
    /**
     * Run one measured workload operation.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        black_box(
            boundless_sdk::project_linear_constraints(&self.start, &self.target, &self.limits)
                .map_err(error)?,
        );
        Ok(())
    }

    /**
     * Check the workload result outside the measured operation.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        let projected =
            boundless_sdk::project_linear_constraints(&self.start, &self.target, &self.limits)
                .map_err(error)?;
        if projected
            .max_velocity()
            .is_none_or(|value| !value.is_finite() || value <= 0.0)
            || projected
                .max_acceleration()
                .is_none_or(|value| !value.is_finite() || value <= 0.0)
            || projected
                .max_deceleration()
                .is_none_or(|value| !value.is_finite() || value <= 0.0)
        {
            return Err(BenchmarkError::new(
                "affine projection omitted a finite positive configured derivative bound",
            ));
        }
        Ok(())
    }
}

impl BenchmarkWorkload for LookAheadWorkload {
    /**
     * Return the benchmark workload descriptor.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            descriptor(
                "planning.lookahead_only",
                "Look-ahead strategy",
                "Measures the standard look-ahead strategy over captured PlanningSegment inputs.",
                vec![
                    ParameterSpec::required("axis_count", ParameterKind::Integer),
                    ParameterSpec::required("segment_count", ParameterKind::Integer),
                ],
            )
        })
    }

    /**
     * Prepare validated inputs and reusable state for this workload.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let axis_count = common::axis_count(parameters)?;
        let segment_count = usize::try_from(parameters.integer("segment_count").unwrap_or(0))
            .ok()
            .filter(|count| (1..=256).contains(count))
            .ok_or_else(|| BenchmarkError::new("segment_count must be between 1 and 256"))?;
        let (blocks, limits) = sequence_fixture(axis_count, segment_count)?;
        let recorder = SegmentCapture::default();
        let law = TrapezoidalProfileGenerator;
        MotionPlanner::new()
            .plan_sequence(&blocks, &limits, &law, &recorder)
            .map_err(error)?;
        let (segments, caps) = recorder.take()?;
        Ok(Box::new(PreparedLookAhead {
            segments,
            caps,
            law,
            strategy: ForwardBackwardLookAhead,
            expected_count: segment_count,
        }))
    }
}

impl BenchmarkWorkload for PlanningDiagnosticsWorkload {
    /**
     * Return the benchmark workload descriptor.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            descriptor(
                "planning.sequence_diagnostics",
                "Sequence planning diagnostics",
                "Measures identical finite sequence planning with diagnostics disabled or enabled.",
                vec![
                    ParameterSpec::required("axis_count", ParameterKind::Integer),
                    ParameterSpec::required("segment_count", ParameterKind::Integer),
                    ParameterSpec::required("diagnostics", ParameterKind::Boolean),
                ],
            )
        })
    }

    /**
     * Prepare validated inputs and reusable state for this workload.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let axis_count = common::axis_count(parameters)?;
        let segment_count = usize::try_from(parameters.integer("segment_count").unwrap_or(0))
            .ok()
            .filter(|count| (1..=256).contains(count))
            .ok_or_else(|| BenchmarkError::new("segment_count must be between 1 and 256"))?;
        let diagnostics = parameters
            .boolean("diagnostics")
            .ok_or_else(|| BenchmarkError::new("missing boolean parameter diagnostics"))?;
        let (blocks, limits) = sequence_fixture(axis_count, segment_count)?;
        let expected = segment_count;
        Ok(Box::new(PreparedSequenceDiagnostics {
            blocks,
            limits,
            law: TrapezoidalProfileGenerator,
            strategy: boundless_standard::ForwardBackwardLookAhead,
            diagnostics,
            expected,
        }))
    }
}

struct PreparedSequenceDiagnostics {
    blocks: Vec<MotionBlock>,
    limits: AxisKinematicLimits,
    law: TrapezoidalProfileGenerator,
    strategy: boundless_standard::ForwardBackwardLookAhead,
    diagnostics: bool,
    expected: usize,
}

impl PreparedWorkload for PreparedSequenceDiagnostics {
    /**
     * Run one measured workload operation.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let planner = MotionPlanner::new();
        if self.diagnostics {
            let (plan, report) = planner
                .plan_sequence_with_diagnostics(
                    &self.blocks,
                    &self.limits,
                    &self.law,
                    &self.strategy,
                )
                .map_err(error)?;
            black_box((
                plan.movements().len(),
                report.segments.len(),
                report.boundaries.len(),
            ));
        } else {
            black_box(
                planner
                    .plan_sequence(&self.blocks, &self.limits, &self.law, &self.strategy)
                    .map_err(error)?
                    .movements()
                    .len(),
            );
        }
        Ok(())
    }

    /**
     * Check the workload result outside the measured operation.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        let planner = MotionPlanner::new();
        if self.diagnostics {
            let (plan, report) = planner
                .plan_sequence_with_diagnostics(
                    &self.blocks,
                    &self.limits,
                    &self.law,
                    &self.strategy,
                )
                .map_err(error)?;
            if plan.movements().len() != self.expected
                || report.segments.len() != self.expected
                || report.boundaries.len() != self.expected + 1
            {
                return Err(BenchmarkError::new(
                    "planner diagnostic record counts do not match the planned sequence",
                ));
            }
        } else {
            let plan = planner
                .plan_sequence(&self.blocks, &self.limits, &self.law, &self.strategy)
                .map_err(error)?;
            if plan.movements().len() != self.expected {
                return Err(BenchmarkError::new(
                    "normal sequence plan changed its movement count",
                ));
            }
        }
        Ok(())
    }
}

struct PreparedLookAhead {
    segments: Vec<PlanningSegment>,
    caps: Vec<Scalar>,
    law: TrapezoidalProfileGenerator,
    strategy: ForwardBackwardLookAhead,
    expected_count: usize,
}

impl PreparedWorkload for PreparedLookAhead {
    /**
     * Run one measured workload operation.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        black_box(
            self.strategy
                .plan(&self.segments, &self.caps, &self.law)
                .map_err(error)?,
        );
        Ok(())
    }

    /**
     * Check the workload result outside the measured operation.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        let speeds = self
            .strategy
            .plan(&self.segments, &self.caps, &self.law)
            .map_err(error)?;
        if self.segments.len() != self.expected_count
            || speeds.len() != self.expected_count + 1
            || speeds.first() != Some(&0.0)
            || speeds.last() != Some(&0.0)
            || speeds
                .iter()
                .zip(&self.caps)
                .any(|(speed, cap)| !speed.is_finite() || speed < &0.0 || speed > cap)
        {
            return Err(BenchmarkError::new(
                "look-ahead output violated captured boundary constraints",
            ));
        }
        Ok(())
    }
}

#[derive(Default)]
struct SegmentCapture(RefCell<Option<(Vec<PlanningSegment>, Vec<Scalar>)>>);

impl SegmentCapture {
    /**
     * Move the captured planning inputs out of the strategy recorder.
     */
    fn take(&self) -> Result<(Vec<PlanningSegment>, Vec<Scalar>), BenchmarkError> {
        self.0
            .borrow_mut()
            .take()
            .ok_or_else(|| BenchmarkError::new("strategy did not capture planner inputs"))
    }
}

impl LookAheadStrategy for SegmentCapture {
    /**
     * Capture planner inputs during fixture preparation and delegate planning.
     */
    fn plan(
        &self,
        segments: &[PlanningSegment],
        caps: &[Scalar],
        law: &dyn MotionLaw,
    ) -> Result<Vec<Scalar>, PlanningError> {
        if !segments.is_empty() {
            *self.0.borrow_mut() = Some((segments.to_vec(), caps.to_vec()));
        }
        boundless_standard::ForwardBackwardLookAhead.plan(segments, caps, law)
    }
}

/**
 * Return the common axis-count parameter definition.
 */
fn parameters() -> Vec<ParameterSpec> {
    vec![ParameterSpec::required(
        "axis_count",
        ParameterKind::Integer,
    )]
}

/**
 * Return the benchmark workload descriptor.
 */
fn descriptor(
    id: &'static str,
    title: &'static str,
    description: &'static str,
    parameters: Vec<ParameterSpec>,
) -> WorkloadDescriptor {
    WorkloadDescriptor::new(
        id,
        1,
        title,
        description,
        BenchmarkCategory::Planning,
        parameters,
    )
}

/**
 * Build deterministic endpoints and per-axis kinematic limits.
 */
fn fixture(axis_count: usize) -> Result<(Position, Position, AxisKinematicLimits), BenchmarkError> {
    let space = common::axis_space(axis_count, "linear")?;
    let start = space
        .position(common::coordinates(axis_count, 0.0))
        .map_err(error)?;
    let target = space
        .position(common::target_coordinates(start.as_slice()))
        .map_err(error)?;
    let mut builder = AxisKinematicLimits::builder(space);
    for index in 0..axis_count {
        let scale = 1.0 + index as Scalar * 0.2;
        let limit = AxisKinematicLimit::default()
            .with_velocity(120.0 * scale)
            .and_then(|value| value.with_acceleration(900.0 * scale))
            .and_then(|value| value.with_deceleration(1100.0 * scale))
            .map_err(error)?;
        builder = builder.axis(common::axis_name(index), limit);
    }
    Ok((start, target, builder.build().map_err(error)?))
}

/**
 * Build a connected exact linear sequence for planning workloads.
 */
fn sequence_fixture(
    axis_count: usize,
    segment_count: usize,
) -> Result<(Vec<MotionBlock>, AxisKinematicLimits), BenchmarkError> {
    let (first_start, _, limits) = fixture(axis_count)?;
    let space = first_start.axis_space().clone();
    let feed = FeedRate::millimeters_per_second(60.0).map_err(error)?;
    let mut blocks = Vec::with_capacity(segment_count);
    let mut start = first_start;
    for _ in 0..segment_count {
        let delta: Vec<_> = (0..axis_count)
            .map(|axis| if axis == 0 { 20.0 } else { 0.0 })
            .collect();
        let end = space
            .position(
                start
                    .as_slice()
                    .iter()
                    .zip(delta)
                    .map(|(value, change)| value + change)
                    .collect::<Vec<_>>(),
            )
            .map_err(error)?;
        blocks.push(MotionBlock::new(
            LinearPath::new(start, end.clone()).map_err(error)?,
            feed,
        ));
        start = end;
    }
    Ok((blocks, limits))
}

/**
 * Convert a displayable domain error into a benchmark error.
 */
fn error(error: impl std::fmt::Display) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/**
 * Register all isolated planning workloads.
 */
pub fn register(
    registry: &mut crate::registry::BenchmarkRegistry,
) -> Result<(), crate::registry::RegistryError> {
    registry.register(AffineConstructionWorkload)?;
    registry.register(AffineProjectionWorkload)?;
    registry.register(LookAheadWorkload)?;
    registry.register(PlanningDiagnosticsWorkload)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /**
     * Exercise every focused planning workload against deterministic fixtures.
     */
    #[test]
    fn focused_planning_workloads_verify_public_api_results() {
        let settings = settings();
        let cases: Vec<(Box<dyn BenchmarkWorkload>, BenchmarkParameters)> = vec![
            (
                Box::new(AffineConstructionWorkload),
                BenchmarkParameters::new().with("axis_count", 5_usize),
            ),
            (
                Box::new(AffineProjectionWorkload),
                BenchmarkParameters::new().with("axis_count", 5_usize),
            ),
            (
                Box::new(LookAheadWorkload),
                BenchmarkParameters::new()
                    .with("axis_count", 5_usize)
                    .with("segment_count", 8_usize),
            ),
            (
                Box::new(PlanningDiagnosticsWorkload),
                BenchmarkParameters::new()
                    .with("axis_count", 5_usize)
                    .with("segment_count", 8_usize)
                    .with("diagnostics", false),
            ),
            (
                Box::new(PlanningDiagnosticsWorkload),
                BenchmarkParameters::new()
                    .with("axis_count", 5_usize)
                    .with("segment_count", 8_usize)
                    .with("diagnostics", true),
            ),
        ];
        for (workload, parameters) in cases {
            let mut prepared = workload.prepare(&parameters, &settings).unwrap();
            prepared.operation().unwrap();
            prepared.verify().unwrap();
        }
    }

    /**
     * Supply bounded repeatable measurements to workload unit tests.
     */
    fn settings() -> WorkloadSettings {
        WorkloadSettings {
            logical_tick_ns: 1_000_000,
            execution_budget_ns: 250_000,
            warmup_operations: 0,
            iterations: 1,
            repetitions: 1,
            batch_size: 1,
            seed: 1,
            max_workload_duration_ns: 10_000_000,
        }
    }
}
