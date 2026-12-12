//! Paired stop and continuous junction preparation workloads.

use std::hint::black_box;
use std::sync::OnceLock;

use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, FeedRate, LinearPath, LookAheadStrategy, MotionBlock,
    MotionLaw, MotionPlanner, PlanningError, PlanningSegment, Position, Scalar,
};
use boundless_standard::TrapezoidalProfileGenerator;

use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, ParameterKind,
    ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadSettings,
};
use crate::workloads::common;

/// Measures exact-path sequence preparation with explicit stops or continuous joints.
pub(super) struct JunctionPreparationWorkload;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum JunctionMode {
    Stop,
    Continuous,
}

impl BenchmarkWorkload for JunctionPreparationWorkload {
    /**
     * Describe the paired front-end workload and its accepted parameters.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "consolidation.junction_preparation",
                1,
                "Junction preparation",
                "Measures exact-path sequence preparation before look-ahead for stop and continuous joints.",
                BenchmarkCategory::Planning,
                vec![
                    ParameterSpec::required("axis_count", ParameterKind::Integer),
                    ParameterSpec::required("segment_count", ParameterKind::Integer),
                    ParameterSpec::required("mode", ParameterKind::Text),
                ],
            )
        })
    }

    /**
     * Build the paired geometry and shared motion limits outside measurement.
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
            .filter(|count| (2..=256).contains(count))
            .ok_or_else(|| BenchmarkError::new("segment_count must be between 2 and 256"))?;
        let mode = match parameters.text("mode").unwrap_or("") {
            "stop" => JunctionMode::Stop,
            "continuous" => JunctionMode::Continuous,
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported junction preparation mode {other:?}"
                )));
            }
        };
        let (blocks, limits) = sequence_fixture(axis_count, segment_count, mode)?;
        Ok(Box::new(PreparedJunctionPreparation {
            blocks,
            limits,
            law: TrapezoidalProfileGenerator,
            strategy: FrontEndSentinel,
            expected_boundaries: segment_count + 1,
        }))
    }
}

struct PreparedJunctionPreparation {
    blocks: Vec<MotionBlock>,
    limits: AxisKinematicLimits,
    law: TrapezoidalProfileGenerator,
    strategy: FrontEndSentinel,
    expected_boundaries: usize,
}

impl PreparedWorkload for PreparedJunctionPreparation {
    /**
     * Prepare the planner front end and stop at the sentinel strategy result.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        match MotionPlanner::new().plan_sequence(
            &self.blocks,
            &self.limits,
            &self.law,
            &self.strategy,
        ) {
            Err(PlanningError::BoundaryCount { expected, actual })
                if expected == self.expected_boundaries && actual == 0 =>
            {
                black_box((expected, actual));
                Ok(())
            }
            Err(error) => Err(BenchmarkError::new(format!(
                "junction preparation stopped at an unexpected planner result: {error}"
            ))),
            Ok(_) => Err(BenchmarkError::new(
                "junction preparation did not stop at the sentinel strategy result",
            )),
        }
    }

    /**
     * Confirm the sentinel cuts off after all sequence boundaries are prepared.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        if self.blocks.len() + 1 != self.expected_boundaries {
            return Err(BenchmarkError::new(
                "junction preparation fixture has an inconsistent boundary count",
            ));
        }
        match MotionPlanner::new().plan_sequence(
            &self.blocks,
            &self.limits,
            &self.law,
            &self.strategy,
        ) {
            Err(PlanningError::BoundaryCount { expected, actual })
                if expected == self.expected_boundaries && actual == 0 =>
            {
                Ok(())
            }
            Err(error) => Err(BenchmarkError::new(format!(
                "junction preparation verification stopped unexpectedly: {error}"
            ))),
            Ok(_) => Err(BenchmarkError::new(
                "junction preparation verification passed the sentinel strategy result",
            )),
        }
    }
}

struct FrontEndSentinel;

impl LookAheadStrategy for FrontEndSentinel {
    /**
     * Return no boundaries so the planner validates and exits before look-ahead generation.
     */
    fn plan(
        &self,
        segments: &[PlanningSegment],
        caps: &[Scalar],
        _law: &dyn MotionLaw,
    ) -> Result<Vec<Scalar>, PlanningError> {
        black_box((segments, caps));
        Ok(Vec::new())
    }
}

/**
 * Build an identical straight exact-path chain for the paired junction modes.
 */
fn sequence_fixture(
    axis_count: usize,
    segment_count: usize,
    mode: JunctionMode,
) -> Result<(Vec<MotionBlock>, AxisKinematicLimits), BenchmarkError> {
    let space = common::axis_space(axis_count, "linear")?;
    let start = space
        .position(common::coordinates(axis_count, 0.0))
        .map_err(error)?;
    let mut limit_builder = AxisKinematicLimits::builder(space.clone());
    for index in 0..axis_count {
        let scale = 1.0 + index as Scalar * 0.2;
        let limit = AxisKinematicLimit::default()
            .with_velocity(120.0 * scale)
            .and_then(|value| value.with_acceleration(900.0 * scale))
            .and_then(|value| value.with_deceleration(1100.0 * scale))
            .map_err(error)?;
        limit_builder = limit_builder.axis(common::axis_name(index), limit);
    }
    let limits = limit_builder.build().map_err(error)?;
    let feed = FeedRate::millimeters_per_second(60.0).map_err(error)?;
    let displacement: Vec<_> = (0..axis_count)
        .map(|index| (index as Scalar + 1.0) * 20.0)
        .collect();
    let mut blocks = Vec::with_capacity(segment_count);
    let mut segment_start: Position = start;
    for index in 0..segment_count {
        let endpoint = space
            .position(
                segment_start
                    .as_slice()
                    .iter()
                    .zip(&displacement)
                    .map(|(coordinate, delta)| coordinate + delta)
                    .collect::<Vec<_>>(),
            )
            .map_err(error)?;
        let path = LinearPath::new(segment_start, endpoint.clone()).map_err(error)?;
        let block = MotionBlock::new(path, feed);
        blocks.push(if mode == JunctionMode::Stop && index + 1 < segment_count {
            block.stop_after()
        } else {
            block
        });
        segment_start = endpoint;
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
 * Register the paired junction preparation workload.
 */
pub(super) fn register(
    registry: &mut crate::registry::BenchmarkRegistry,
) -> Result<(), crate::registry::RegistryError> {
    registry.register(JunctionPreparationWorkload)?;
    Ok(())
}
