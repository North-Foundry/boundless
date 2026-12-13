//! Shared sequence fixtures and benchmark error conversion.

use boundless_sdk::{
    AxisKinematicLimit, AxisKinematicLimits, FeedRate, LinearPath, MotionBlock, MotionLaw,
    MotionPlanner, Position,
};
use boundless_standard::TrapezoidalProfileGenerator;

use super::law::Law;
use crate::registry::{BenchmarkError, BenchmarkParameters};
use crate::workloads::common;

pub(super) struct SequenceFixture {
    pub(super) planner: MotionPlanner,
    pub(super) blocks: Vec<MotionBlock>,
    pub(super) limits: AxisKinematicLimits,
    pub(super) law: TrapezoidalProfileGenerator,
    pub(super) feed: FeedRate,
    pub(super) start: Position,
    pub(super) first_target: Position,
}

impl SequenceFixture {
    /**
     * Build connected equal-direction paths and their reusable machine limits.
     */
    pub(super) fn new(parameters: &BenchmarkParameters) -> Result<Self, BenchmarkError> {
        Self::with_jerk(parameters, None)
    }

    /**
     * Prepare the same machine and blocks for either standard law.
     */
    pub(super) fn for_law(
        parameters: &BenchmarkParameters,
        law: Law,
    ) -> Result<Self, BenchmarkError> {
        Self::with_jerk(parameters, (law == Law::SCurve).then_some(10_000.0))
    }

    /**
     * Build the same affine chain with an optional physical jerk limit per axis.
     */
    fn with_jerk(
        parameters: &BenchmarkParameters,
        jerk: Option<boundless_sdk::Scalar>,
    ) -> Result<Self, BenchmarkError> {
        let axis_count = common::axis_count(parameters)?;
        let segment_count = segment_count(parameters)?;
        let space = common::axis_space(axis_count, "linear")?;
        let start = space.position(vec![0.0; axis_count]).map_err(axis_error)?;
        let feed = FeedRate::millimeters_per_second(60.0)
            .map_err(|error| BenchmarkError::new(error.to_string()))?;
        let mut limit_builder = AxisKinematicLimits::builder(space.clone());
        for index in 0..axis_count {
            let limit = AxisKinematicLimit::default()
                .with_velocity(120.0)
                .and_then(|limit| limit.with_acceleration(1_000.0))
                .and_then(|limit| limit.with_deceleration(1_000.0))
                .and_then(|limit| match jerk {
                    Some(jerk) => limit.with_jerk(jerk),
                    None => Ok(limit),
                })
                .map_err(|error| BenchmarkError::new(error.to_string()))?;
            limit_builder = limit_builder.axis(common::axis_name(index), limit);
        }
        let limits = limit_builder
            .build()
            .map_err(|error| BenchmarkError::new(error.to_string()))?;

        let mut blocks = Vec::with_capacity(segment_count);
        let mut previous = start.clone();
        let mut first_target = None;
        for _ in 0..segment_count {
            let target = space
                .position(
                    previous
                        .as_slice()
                        .iter()
                        .map(|value| value + 1.0)
                        .collect::<Vec<_>>(),
                )
                .map_err(axis_error)?;
            if first_target.is_none() {
                first_target = Some(target.clone());
            }
            let path = LinearPath::new(previous.clone(), target.clone()).map_err(motion_error)?;
            blocks.push(MotionBlock::new(path, feed));
            previous = target;
        }
        let first_target =
            first_target.ok_or_else(|| BenchmarkError::new("segment_count must be positive"))?;
        Ok(Self {
            planner: MotionPlanner::new(),
            blocks,
            limits,
            law: TrapezoidalProfileGenerator,
            feed,
            start,
            first_target,
        })
    }

    /**
     * Plan the fixture with the requested public look-ahead strategy.
     */
    pub(super) fn plan(
        &self,
        strategy: &dyn boundless_sdk::LookAheadStrategy,
    ) -> Result<boundless_sdk::MotionPlan, BenchmarkError> {
        self.plan_with_law(&self.law, strategy)
    }

    /**
     * Plan the prepared affine chain with a selected public motion law.
     */
    pub(super) fn plan_with_law(
        &self,
        law: &dyn MotionLaw,
        strategy: &dyn boundless_sdk::LookAheadStrategy,
    ) -> Result<boundless_sdk::MotionPlan, BenchmarkError> {
        self.planner
            .plan_sequence(&self.blocks, &self.limits, law, strategy)
            .map_err(planning_error)
    }
}

/**
 * Read a bounded positive segment count from benchmark parameters.
 */
pub(super) fn segment_count(parameters: &BenchmarkParameters) -> Result<usize, BenchmarkError> {
    let value = parameters
        .integer("segment_count")
        .ok_or_else(|| BenchmarkError::new("missing integer parameter segment_count"))?;
    usize::try_from(value)
        .ok()
        .filter(|count| (1..=100_000).contains(count))
        .ok_or_else(|| BenchmarkError::new("segment_count must be between 1 and 100000"))
}

/**
 * Convert axis fixture failures into workload preparation errors.
 */
fn axis_error(error: boundless_sdk::AxisError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/**
 * Convert path construction failures into workload preparation errors.
 */
fn motion_error(error: boundless_sdk::MotionError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/**
 * Convert planning failures into benchmark workload errors.
 */
pub(super) fn planning_error(error: boundless_sdk::PlanningError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/**
 * Convert executor failures into benchmark workload errors.
 */
pub(super) fn execution_error(error: boundless_sdk::ExecutionError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}
