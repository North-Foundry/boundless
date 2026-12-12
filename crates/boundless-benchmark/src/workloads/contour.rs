//! Geometric and curved-motion workloads for tolerance-controlled paths.

use std::hint::black_box;
use std::sync::OnceLock;
use std::time::Duration;

use boundless_sdk::prelude::*;
use boundless_standard::{
    CircularBlendingStrategy, ExactPathStrategy, ForwardBackwardLookAhead, TimedMovementPrimitive,
    TrapezoidalProfileGenerator,
};

use crate::config::MeasurementMode;
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, ParameterKind,
    ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadSettings,
};
use crate::workloads::common;

const TOLERANCE: Scalar = 0.05;
const MAX_TRIM: Scalar = 0.2;

/// Exact geometry, circular construction, validation, projection and sampling.
pub(super) struct ContourGeometryWorkload;
/// Blended geometry planning with nonlinear constraints.
pub(super) struct ContourPlanningWorkload;
/// Executor transition across a preplanned line and circular segment.
pub(super) struct ContourExecutionWorkload;

#[derive(Clone, Copy)]
enum GeometryOperation {
    ExactPath,
    Construct,
    Validate,
    Project,
    Sample,
}

impl BenchmarkWorkload for ContourGeometryWorkload {
    /**
     * Describe the supported isolated geometry operations and inputs.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "contour.geometry",
                1,
                "Contour geometry operations",
                "Measures exact-path planning, circular construction, tolerance checks, nonlinear projection, or reusable-buffer curve sampling.",
                BenchmarkCategory::Geometry,
                vec![
                    ParameterSpec::required("operation", ParameterKind::Text),
                    ParameterSpec::required("segment_count", ParameterKind::Integer),
                    ParameterSpec::required("sample_count", ParameterKind::Integer),
                ],
            )
        })
    }

    /**
     * Build reusable geometry and sampling storage before measurement.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let operation = match common::text(parameters, "operation", "") {
            "exact_path" => GeometryOperation::ExactPath,
            "construct" => GeometryOperation::Construct,
            "validate" => GeometryOperation::Validate,
            "project" => GeometryOperation::Project,
            "sample" => GeometryOperation::Sample,
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported contour geometry operation {other:?}"
                )));
            }
        };
        let segment_count = sequence_count(parameters)?;
        let sample_count = usize::try_from(parameters.integer("sample_count").unwrap_or(1000))
            .ok()
            .filter(|count| (1..=1_000_000).contains(count))
            .ok_or_else(|| BenchmarkError::new("sample_count must be between 1 and 1000000"))?;
        let fixture = ContourFixture::new(segment_count)?;
        let circle = fixture.circle()?;
        let output = vec![0.0; fixture.space.dimension()];
        Ok(Box::new(PreparedContourGeometry {
            operation,
            fixture,
            circle,
            output,
            sample_count,
        }))
    }
}

struct PreparedContourGeometry {
    operation: GeometryOperation,
    fixture: ContourFixture,
    circle: CircularPath,
    output: Vec<Scalar>,
    sample_count: usize,
}

impl PreparedWorkload for PreparedContourGeometry {
    /**
     * Execute the selected geometry operation against prepared inputs.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        match self.operation {
            GeometryOperation::ExactPath => {
                let plan = PathPlanner::plan(&self.fixture.blocks, &ExactPathStrategy)
                    .map_err(planning_error)?;
                black_box((plan.segments().len(), plan.sources().len()));
            }
            GeometryOperation::Construct => {
                for _ in 0..self.fixture.blocks.len() {
                    black_box(self.fixture.circle()?);
                }
            }
            GeometryOperation::Validate => {
                let plan =
                    PathPlanner::plan(&self.fixture.blended_blocks, &CircularBlendingStrategy)
                        .map_err(planning_error)?;
                black_box(plan.diagnostics().len());
            }
            GeometryOperation::Project => {
                let constraints = project_nonlinear_constraints(&self.circle, &self.fixture.limits)
                    .map_err(planning_error)?;
                black_box(constraints.max_velocity());
            }
            GeometryOperation::Sample => {
                for index in 0..self.sample_count {
                    let progress = index as Scalar / self.sample_count as Scalar;
                    self.circle
                        .sample(progress, &mut self.output)
                        .map_err(motion_error)?;
                    black_box(&self.output);
                }
            }
        }
        Ok(())
    }

    /**
     * Check exact attribution and circular path geometric invariants.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        if matches!(self.operation, GeometryOperation::ExactPath) {
            let plan = PathPlanner::plan(&self.fixture.blocks, &ExactPathStrategy)
                .map_err(planning_error)?;
            if plan.segments().len() != self.fixture.blocks.len()
                || plan.sources().len() != self.fixture.blocks.len()
            {
                return Err(BenchmarkError::new(
                    "exact-path planning changed segment count or source attribution",
                ));
            }
        }
        if matches!(self.operation, GeometryOperation::Validate) {
            let plan = PathPlanner::plan(&self.fixture.blended_blocks, &CircularBlendingStrategy)
                .map_err(planning_error)?;
            if !plan.diagnostics().iter().all(|decision| {
                matches!(decision,
                CornerDiagnostic::Blended { deviation_bound, .. } if *deviation_bound <= TOLERANCE)
            }) {
                return Err(BenchmarkError::new("an eligible corner was not certified"));
            }
        }
        if self.circle.radius() <= 0.0
            || self.circle.deviation_bound() > TOLERANCE
            || self.circle.length().value() <= 0.0
        {
            return Err(BenchmarkError::new(
                "circular fixture failed its geometric invariants",
            ));
        }
        Ok(())
    }
}

impl BenchmarkWorkload for ContourPlanningWorkload {
    /**
     * Describe the blended motion planning workload.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "contour.planning",
                1,
                "Blended contour planning",
                "Measures consecutive circular blends and physically constrained multi-segment planning.",
                BenchmarkCategory::Planning,
                vec![ParameterSpec::required("segment_count", ParameterKind::Integer)],
            )
        })
    }

    /**
     * Prepare the connected programmed blocks and machine limits.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        _settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        Ok(Box::new(PreparedContourPlanning {
            fixture: ContourFixture::new(sequence_count(parameters)?)?,
        }))
    }
}

struct PreparedContourPlanning {
    fixture: ContourFixture,
}

impl PreparedContourPlanning {
    /**
     * Generate blended geometry and run physical multi-segment planning.
     */
    fn build_plan(&self) -> Result<MotionPlan, BenchmarkError> {
        let geometry = PathPlanner::plan(&self.fixture.blended_blocks, &CircularBlendingStrategy)
            .map_err(planning_error)?;
        self.fixture
            .planner
            .plan_geometry(
                &geometry,
                &self.fixture.limits,
                &TrapezoidalProfileGenerator,
                &ForwardBackwardLookAhead,
            )
            .map_err(planning_error)
    }
}

impl PreparedWorkload for PreparedContourPlanning {
    /**
     * Measure geometric blending followed by motion planning.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let plan = self.build_plan()?;
        black_box((plan.movements().len(), plan.duration()));
        Ok(())
    }

    /**
     * Check plan duration, generated segments, and source attribution.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        let plan = self.build_plan()?;
        if plan.movements().len() <= self.fixture.blocks.len()
            || plan.duration().is_zero()
            || plan.source(plan.movements().len() - 1).is_none()
        {
            return Err(BenchmarkError::new(
                "blended motion plan shape or attribution is invalid",
            ));
        }
        Ok(())
    }
}

impl BenchmarkWorkload for ContourExecutionWorkload {
    /**
     * Describe the preplanned curved executor boundary transition.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "execution.contour_transition",
                1,
                "Curved execution transition",
                "Measures a preplanned executor tick that crosses a linear-to-circular segment boundary.",
                BenchmarkCategory::Execution,
                vec![ParameterSpec::required("segment_count", ParameterKind::Integer)],
            )
            .with_modes([MeasurementMode::Latency, MeasurementMode::Allocations])
        })
    }

    /**
     * Preplan each executor and queue its movements as one group.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let fixture = ContourFixture::new(sequence_count(parameters)?)?;
        let geometry = PathPlanner::plan(&fixture.blended_blocks, &CircularBlendingStrategy)
            .map_err(planning_error)?;
        let count = usize::try_from(settings.planned_operations().max(1))
            .map_err(|_| BenchmarkError::new("planned operation count exceeds address space"))?;
        if count > 16 {
            return Err(BenchmarkError::new(
                "execution fixture pool is capped at 16; lower iterations and warmup_operations",
            ));
        }
        let mut pool = Vec::with_capacity(count);
        let mut crossing_tick = None;
        for _ in 0..count {
            let plan = fixture
                .planner
                .plan_geometry(
                    &geometry,
                    &fixture.limits,
                    &TrapezoidalProfileGenerator,
                    &ForwardBackwardLookAhead,
                )
                .map_err(planning_error)?;
            if !matches!(plan.source(1), Some(SegmentSource::Transition { .. })) {
                return Err(BenchmarkError::new(
                    "execution fixture needs a linear and circular movement",
                ));
            }
            let tick = plan.movements()[0]
                .duration()
                .checked_add(Duration::from_nanos(1))
                .ok_or_else(|| BenchmarkError::new("execution transition time overflow"))?;
            if crossing_tick
                .replace(tick)
                .is_some_and(|previous| previous != tick)
            {
                return Err(BenchmarkError::new(
                    "executor pool plans have different transition times",
                ));
            }
            let mut executor = MotionExecutor::builder()
                .initial_position(fixture.start.clone())
                .build()
                .map_err(execution_error)?;
            executor
                .enqueue_group(
                    plan.into_movements()
                        .into_iter()
                        .map(TimedMovementPrimitive::new),
                )
                .map_err(execution_error)?;
            executor.start().map_err(execution_error)?;
            pool.push(executor);
        }
        Ok(Box::new(PreparedContourExecution {
            pool,
            transitions: vec![false; count],
            next: 0,
            crossing_tick: crossing_tick.expect("pool has at least one entry"),
        }))
    }
}

struct PreparedContourExecution {
    pool: Vec<MotionExecutor<'static>>,
    transitions: Vec<bool>,
    next: usize,
    crossing_tick: Duration,
}

impl PreparedWorkload for PreparedContourExecution {
    /**
     * Measure one executor tick crossing the preplanned segment boundary.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let executor = self
            .pool
            .get_mut(self.next)
            .ok_or_else(|| BenchmarkError::new("curved executor pool exhausted"))?;
        self.next += 1;
        let result = executor.tick(self.crossing_tick).map_err(execution_error)?;
        self.transitions[self.next - 1] = result.snapshot().primitive_elapsed_time()
            == Some(Duration::from_nanos(1))
            && result
                .events()
                .iter()
                .any(|event| matches!(event, ExecutionEvent::PrimitiveCompleted { .. }));
        black_box((result.events().len(), result.snapshot().execution_time()));
        Ok(())
    }

    /**
     * Require each measured tick to complete and start a queued movement.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        if self.next > self.pool.len()
            || self
                .transitions
                .iter()
                .take(self.next)
                .any(|transition| !transition)
        {
            return Err(BenchmarkError::new("curved executor pool over-consumed"));
        }
        Ok(())
    }
}

struct ContourFixture {
    space: AxisSpace,
    blocks: Vec<MotionBlock>,
    blended_blocks: Vec<MotionBlock>,
    limits: AxisKinematicLimits,
    planner: MotionPlanner,
    start: Position,
}

impl ContourFixture {
    /**
     * Construct connected three-axis blocks, limits, and reusable planner state.
     */
    fn new(segment_count: usize) -> Result<Self, BenchmarkError> {
        let space = common::axis_space(3, "linear")?;
        let start = space.position([0.0, 0.0, 0.0]).map_err(axis_error)?;
        let feed = FeedRate::millimeters_per_second(60.0)
            .map_err(|error| BenchmarkError::new(error.to_string()))?;
        let mut limits_builder = AxisKinematicLimits::builder(space.clone());
        for axis in 0..3 {
            let limit = AxisKinematicLimit::default()
                .with_velocity(120.0)
                .and_then(|limit| limit.with_acceleration(1_000.0))
                .and_then(|limit| limit.with_deceleration(1_000.0))
                .map_err(|error| BenchmarkError::new(error.to_string()))?;
            limits_builder = limits_builder.axis(common::axis_name(axis), limit);
        }
        let limits = limits_builder
            .build()
            .map_err(|error| BenchmarkError::new(error.to_string()))?;
        let tolerance = PathTolerance::new(TOLERANCE).map_err(planning_error)?;
        let mut blocks = Vec::with_capacity(segment_count);
        let mut blended_blocks = Vec::with_capacity(segment_count);
        let mut previous = start.clone();
        for index in 0..segment_count {
            let mut coordinates = previous.as_slice().to_vec();
            if index % 2 == 0 {
                coordinates[0] += 1.0;
            } else {
                coordinates[1] += 1.0;
            }
            let target = space.position(coordinates).map_err(axis_error)?;
            let path = LinearPath::new(previous.clone(), target.clone()).map_err(motion_error)?;
            blocks.push(MotionBlock::new(path.clone(), feed));
            blended_blocks.push(
                MotionBlock::new(path, feed).with_path_control(PathControl::Blend { tolerance }),
            );
            previous = target;
        }
        Ok(Self {
            space,
            blocks,
            blended_blocks,
            limits,
            planner: MotionPlanner::new(),
            start,
        })
    }

    /**
     * Construct a representative quarter-circle at the first corner.
     */
    fn circle(&self) -> Result<CircularPath, BenchmarkError> {
        let first = &self.blended_blocks[0];
        let second = &self.blended_blocks[1];
        let (start, corner) = first.geometry().endpoints();
        let (_, end) = second.geometry().endpoints();
        CircularPath::fillet(start, corner, end, TOLERANCE, MAX_TRIM).map_err(planning_error)
    }
}

/**
 * Read a positive block count within the benchmark fixture's bounded range.
 */
fn sequence_count(parameters: &BenchmarkParameters) -> Result<usize, BenchmarkError> {
    let value = parameters
        .integer("segment_count")
        .ok_or_else(|| BenchmarkError::new("missing integer parameter segment_count"))?;
    usize::try_from(value)
        .ok()
        .filter(|count| (2..=100_000).contains(count))
        .ok_or_else(|| BenchmarkError::new("segment_count must be between 2 and 100000"))
}

/**
 * Convert axis fixture errors into workload setup errors.
 */
fn axis_error(error: AxisError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}
/**
 * Convert path sampling errors into workload errors.
 */
fn motion_error(error: MotionError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}
/**
 * Convert planning errors into workload errors.
 */
fn planning_error(error: PlanningError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}
/**
 * Convert executor errors into workload errors.
 */
fn execution_error(error: ExecutionError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/**
 * Register the contour geometry, planning, and execution workloads.
 */
pub(super) fn register(
    registry: &mut crate::registry::BenchmarkRegistry,
) -> Result<(), crate::registry::RegistryError> {
    registry.register(ContourGeometryWorkload)?;
    registry.register(ContourPlanningWorkload)?;
    registry.register(ContourExecutionWorkload)
}
