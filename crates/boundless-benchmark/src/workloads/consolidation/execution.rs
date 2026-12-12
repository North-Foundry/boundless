//! Queue insertion, diagnostic sampling, and boundary tick workloads.

use std::hint::black_box;
use std::sync::OnceLock;
use std::time::Duration;

use boundless_sdk::{
    AxisSpace, ExecutionEvent, ExecutionState, ExecutionStep, LinearPath, MotionExecutor,
    MotionProfile, Position, ProfileError, ProfileSample, TimedMovement,
};
use boundless_standard::{Dwell, TimedMovementPrimitive};

use super::super::common;
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, ParameterKind,
    ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadSettings,
};

/// Insert a batch into a fresh executor and measure assigned queue identities.
pub struct QueueInsertionWorkload;
/// Sample position, velocity, and acceleration from one profiled affine movement.
pub struct SampleDiagnosticsWorkload;
/// Tick across an enqueue-group boundary and its first successor.
pub struct GroupBoundaryWorkload;
/// Consume multiple primitive transitions in a single executor tick.
pub struct MultiTransitionTickWorkload;

impl BenchmarkWorkload for QueueInsertionWorkload {
    /**
     * Return the benchmark workload descriptor.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            descriptor(
                "execution.queue_insertion",
                "Executor queue insertion",
                "Measures atomic insertion and identity assignment for a primitive batch.",
                vec![ParameterSpec::required("count", ParameterKind::Integer)],
            )
        })
    }

    /**
     * Prepare validated inputs and reusable state for this workload.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let count = bounded_count(parameters, "count", 1, 4096)?;
        let space = common::axis_space(1, "linear")?;
        let initial = space.position(vec![0.0]).map_err(error)?;
        let operations = pool_size(settings.planned_operations())?;
        if operations * count > 65_536 {
            return Err(BenchmarkError::new("queue pool exceeds 65536 primitives"));
        }
        let mut pool = Vec::with_capacity(operations);
        for _ in 0..operations {
            let executor = MotionExecutor::new(initial.clone()).map_err(error)?;
            let primitives = (0..count)
                .map(|_| Dwell::new(Duration::from_secs(1)).map_err(error))
                .collect::<Result<Vec<_>, _>>()?;
            pool.push((executor, primitives));
        }
        Ok(Box::new(PreparedQueueInsertion {
            pool,
            count,
            ids: Vec::with_capacity(operations),
        }))
    }
}

struct PreparedQueueInsertion {
    pool: Vec<(MotionExecutor<'static>, Vec<Dwell>)>,
    count: usize,
    ids: Vec<Vec<boundless_sdk::PrimitiveId>>,
}

impl PreparedWorkload for PreparedQueueInsertion {
    /**
     * Transfer a prepared batch into a fresh queue.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let (executor, primitives) = self
            .pool
            .get_mut(self.ids.len())
            .ok_or_else(|| BenchmarkError::new("queue pool exhausted"))?;
        self.ids.push(
            executor
                .enqueue_group(std::mem::take(primitives))
                .map_err(error)?,
        );
        Ok(())
    }

    /**
     * Check every assigned identifier after measurement.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        if self.ids.len() != self.pool.len() {
            return Err(BenchmarkError::new("incomplete queue measurements"));
        }
        for ids in &self.ids {
            if ids.len() != self.count
                || ids
                    .iter()
                    .enumerate()
                    .any(|(index, id)| id.value() != index as u64)
            {
                return Err(BenchmarkError::new(
                    "queue insertion changed FIFO primitive identities",
                ));
            }
        }
        Ok(())
    }
}

impl BenchmarkWorkload for SampleDiagnosticsWorkload {
    /**
     * Return the benchmark workload descriptor.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| descriptor("execution.sample_diagnostics", "Position and kinematic diagnostics", "Samples a profiled affine movement and derives axis position, velocity, and acceleration.", vec![ParameterSpec::required("axis_count", ParameterKind::Integer)]))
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
        let count = common::axis_count(parameters)?;
        let space = common::axis_space(count, "linear")?;
        let start = space
            .position(common::coordinates(count, 0.0))
            .map_err(error)?;
        let target = space
            .position(common::target_coordinates(start.as_slice()))
            .map_err(error)?;
        let path = LinearPath::new(start.clone(), target.clone()).map_err(error)?;
        let profile = SmoothProfile::new(Duration::from_secs(2)).map_err(error)?;
        let movement = TimedMovement::with_profile(path, profile).map_err(error)?;
        Ok(Box::new(PreparedDiagnostics {
            movement,
            start,
            elapsed: Duration::from_secs(1),
            position: None,
            velocity: None,
            acceleration: None,
        }))
    }
}

struct PreparedDiagnostics {
    movement: TimedMovement,
    start: Position,
    elapsed: Duration,
    position: Option<Position>,
    velocity: Option<Vec<Option<f64>>>,
    acceleration: Option<Vec<Option<f64>>>,
}

impl PreparedWorkload for PreparedDiagnostics {
    /**
     * Run one measured workload operation.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let (position, _, velocity) = self
            .movement
            .sample_at(self.elapsed)
            .map_err(error)?
            .into_parts();
        let acceleration = self
            .movement
            .axis_acceleration_at(self.elapsed)
            .map_err(error)?
            .map(|values| values.into_iter().map(Some).collect());
        self.position = Some(position);
        self.velocity = velocity.map(|value| value.axis_velocities().to_vec());
        self.acceleration = acceleration;
        black_box((&self.position, &self.velocity, &self.acceleration));
        Ok(())
    }

    /**
     * Check the workload result outside the measured operation.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        let position = self
            .position
            .as_ref()
            .ok_or_else(|| BenchmarkError::new("diagnostic sampling did not execute"))?;
        let velocity = self
            .velocity
            .as_ref()
            .ok_or_else(|| BenchmarkError::new("sample omitted available velocity diagnostics"))?;
        let acceleration = self.acceleration.as_ref().ok_or_else(|| {
            BenchmarkError::new("sample omitted available acceleration diagnostics")
        })?;
        let dimension = self.start.axis_space().dimension();
        if position.axis_space() != self.start.axis_space()
            || velocity.len() != dimension
            || acceleration.len() != dimension
            || position
                .as_slice()
                .iter()
                .chain(velocity.iter().filter_map(|value| value.as_ref()))
                .chain(acceleration.iter().filter_map(|value| value.as_ref()))
                .any(|value| !value.is_finite())
        {
            return Err(BenchmarkError::new(
                "sampled position or kinematic diagnostics were invalid",
            ));
        }
        Ok(())
    }
}

struct SmoothProfile {
    duration: Duration,
}

impl SmoothProfile {
    /**
     * Create a profile with the requested positive duration.
     */
    fn new(duration: Duration) -> Result<Self, ProfileError> {
        if duration.is_zero() {
            return Err(ProfileError::ZeroDuration);
        }
        Ok(Self { duration })
    }
}

impl MotionProfile for SmoothProfile {
    /**
     * Return the profile duration.
     */
    fn duration(&self) -> Duration {
        self.duration
    }

    /**
     * Evaluate the profile at the requested elapsed time.
     */
    fn sample(&self, elapsed: Duration) -> Result<ProfileSample, ProfileError> {
        if elapsed > self.duration {
            return Err(ProfileError::ElapsedOutOfRange {
                elapsed,
                duration: self.duration,
            });
        }
        let t = elapsed.as_secs_f64() / self.duration.as_secs_f64();
        let seconds = self.duration.as_secs_f64();
        Ok(ProfileSample::new(
            3.0 * t * t - 2.0 * t * t * t,
            Some((6.0 * t - 6.0 * t * t) / seconds),
            Some((6.0 - 12.0 * t) / (seconds * seconds)),
            None,
        ))
    }
}

impl BenchmarkWorkload for MultiTransitionTickWorkload {
    /**
     * Return the benchmark workload descriptor.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            descriptor(
                "execution.multi_transition_tick",
                "Multiple transitions in one tick",
                "Ticks through six queued primitives in one invocation.",
                vec![],
            )
        })
    }

    /**
     * Prepare validated inputs and reusable state for this workload.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let pool = make_pool(settings.planned_operations(), |space, start| {
            boundary_executor(space, start, true)
        })?;
        Ok(Box::new(PreparedTransitions {
            steps: Vec::with_capacity(pool.len()),
            pool,
            expected_completions: 6,
            expected_starts: 5,
            expected_state: ExecutionState::Completed,
        }))
    }
}

impl BenchmarkWorkload for GroupBoundaryWorkload {
    /**
     * Return the benchmark workload descriptor.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            descriptor(
                "execution.group_boundary",
                "Executor group boundary tick",
                "Ticks through the end of one queued group and into the next group.",
                vec![],
            )
        })
    }

    /**
     * Prepare validated inputs and reusable state for this workload.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let pool = make_pool(settings.planned_operations(), |space, start| {
            boundary_executor(space, start, false)
        })?;
        Ok(Box::new(PreparedTransitions {
            steps: Vec::with_capacity(pool.len()),
            pool,
            expected_completions: 1,
            expected_starts: 1,
            expected_state: ExecutionState::Running,
        }))
    }
}

struct PreparedTransitions {
    pool: Vec<MotionExecutor<'static>>,
    steps: Vec<ExecutionStep>,
    expected_completions: usize,
    expected_starts: usize,
    expected_state: ExecutionState,
}

impl PreparedWorkload for PreparedTransitions {
    /**
     * Run one measured workload operation.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let executor = self
            .pool
            .get_mut(self.steps.len())
            .ok_or_else(|| BenchmarkError::new("transition executor pool exhausted"))?;

        let budget = if self.expected_completions == 6 {
            Duration::from_nanos(10)
        } else {
            Duration::from_nanos(2)
        };
        let step = executor.tick(budget).map_err(error)?;
        self.steps.push(step);
        Ok(())
    }

    /**
     * Verify every tick outside the measured operation.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        if self.steps.len() != self.pool.len() {
            return Err(BenchmarkError::new("incomplete transition measurements"));
        }
        for step in &self.steps {
            let starts = step
                .events()
                .iter()
                .filter(|event| matches!(event, ExecutionEvent::PrimitiveStarted { .. }))
                .count();
            let completions = step
                .events()
                .iter()
                .filter(|event| matches!(event, ExecutionEvent::PrimitiveCompleted { .. }))
                .count();
            if starts != self.expected_starts
                || completions != self.expected_completions
                || step.snapshot().state() != self.expected_state
            {
                return Err(BenchmarkError::new(format!(
                    "transition tick produced {starts} starts, {completions} completions, and {:?}",
                    step.snapshot().state()
                )));
            }
        }
        Ok(())
    }
}

/**
 * Build an executor fixture for primitive transition measurement.
 */
fn boundary_executor(
    space: &AxisSpace,
    start: &Position,
    many: bool,
) -> Result<MotionExecutor<'static>, BenchmarkError> {
    let mut executor = MotionExecutor::new(start.clone()).map_err(error)?;
    if many {
        let paths = path_chain(space, start, 6)?;
        executor
            .enqueue_group(paths.into_iter().map(|(path, duration)| {
                TimedMovementPrimitive::new(
                    TimedMovement::new(path, duration).expect("valid fixture path and duration"),
                )
            }))
            .map_err(error)?;
    } else {
        let mut paths = path_chain(space, start, 3)?;
        paths[1].1 = Duration::from_nanos(2);
        let mut paths = paths.into_iter();
        let first = paths
            .next()
            .ok_or_else(|| BenchmarkError::new("missing first group member"))?;
        let second = paths
            .next()
            .ok_or_else(|| BenchmarkError::new("missing second group member"))?;
        let third = paths
            .next()
            .ok_or_else(|| BenchmarkError::new("missing third group member"))?;
        executor
            .enqueue_group([first].into_iter().map(|(path, duration)| {
                TimedMovementPrimitive::new(
                    TimedMovement::new(path, duration).expect("valid fixture path and duration"),
                )
            }))
            .map_err(error)?;
        executor
            .enqueue_group([second, third].into_iter().map(|(path, duration)| {
                TimedMovementPrimitive::new(
                    TimedMovement::new(path, duration).expect("valid fixture path and duration"),
                )
            }))
            .map_err(error)?;
    }
    executor.start().map_err(error)?;
    let activation = executor.tick(Duration::from_nanos(1)).map_err(error)?;
    if activation.snapshot().state() != ExecutionState::Running
        || !matches!(
            activation.events(),
            [ExecutionEvent::PrimitiveStarted { .. }]
        )
    {
        return Err(BenchmarkError::new("expected one active primitive"));
    }
    Ok(executor)
}

/**
 * Build a connected sequence of affine paths with fixture durations.
 */
fn path_chain(
    space: &AxisSpace,
    initial: &Position,
    count: usize,
) -> Result<Vec<(LinearPath, Duration)>, BenchmarkError> {
    let mut start = initial.clone();
    let mut paths = Vec::with_capacity(count);
    for index in 0..count {
        let end = space
            .position(vec![start.as_slice()[0] + 1.0])
            .map_err(error)?;
        paths.push((
            LinearPath::new(start, end.clone()).map_err(error)?,
            Duration::from_nanos(if index == 0 { 2 } else { 1 }),
        ));
        start = end;
    }
    Ok(paths)
}

/**
 * Limit fixture memory before converting a user-provided operation count.
 */
fn pool_size(operations: u64) -> Result<usize, BenchmarkError> {
    if operations > 4096 {
        return Err(BenchmarkError::new("use at most 4096 prepared operations"));
    }
    Ok(operations.max(1) as usize)
}

/**
 * Prepare independent running executors before timing.
 */
fn make_pool<F>(
    operations: u64,
    mut build: F,
) -> Result<Vec<MotionExecutor<'static>>, BenchmarkError>
where
    F: FnMut(&AxisSpace, &Position) -> Result<MotionExecutor<'static>, BenchmarkError>,
{
    let space = common::axis_space(1, "linear")?;
    let start = space.position(vec![0.0]).map_err(error)?;
    let capacity = pool_size(operations)?;
    let mut pool = Vec::with_capacity(capacity);
    for _ in 0..capacity {
        pool.push(build(&space, &start)?);
    }
    Ok(pool)
}

/**
 * Read and validate a bounded integer workload parameter.
 */
fn bounded_count(
    parameters: &BenchmarkParameters,
    name: &str,
    minimum: usize,
    maximum: usize,
) -> Result<usize, BenchmarkError> {
    usize::try_from(parameters.integer(name).unwrap_or(0))
        .ok()
        .filter(|count| (minimum..=maximum).contains(count))
        .ok_or_else(|| {
            BenchmarkError::new(format!("{name} must be between {minimum} and {maximum}"))
        })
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
        BenchmarkCategory::Execution,
        parameters,
    )
}

/**
 * Convert a displayable domain error into a benchmark error.
 */
fn error(error: impl std::fmt::Display) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/**
 * Register queue and sampled-diagnostic execution workloads.
 */
pub fn register(
    registry: &mut crate::registry::BenchmarkRegistry,
) -> Result<(), crate::registry::RegistryError> {
    registry.register(QueueInsertionWorkload)?;
    registry.register(SampleDiagnosticsWorkload)?;
    registry.register(GroupBoundaryWorkload)?;
    registry.register(MultiTransitionTickWorkload)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /**
     * Exercise insertion, diagnostics, group boundary, and multi-transition fixtures.
     */
    #[test]
    fn focused_execution_workloads_preserve_identity_and_transition_counts() {
        let settings = WorkloadSettings {
            logical_tick_ns: 1_000_000,
            execution_budget_ns: 250_000,
            warmup_operations: 0,
            iterations: 1,
            repetitions: 1,
            batch_size: 1,
            seed: 1,
            max_workload_duration_ns: 10_000_000,
        };
        let cases: Vec<(Box<dyn BenchmarkWorkload>, BenchmarkParameters)> = vec![
            (
                Box::new(QueueInsertionWorkload),
                BenchmarkParameters::new().with("count", 32_usize),
            ),
            (
                Box::new(SampleDiagnosticsWorkload),
                BenchmarkParameters::new().with("axis_count", 6_usize),
            ),
            (Box::new(GroupBoundaryWorkload), BenchmarkParameters::new()),
            (
                Box::new(MultiTransitionTickWorkload),
                BenchmarkParameters::new(),
            ),
        ];
        for (workload, parameters) in cases {
            let mut prepared = workload.prepare(&parameters, &settings).unwrap();
            prepared.operation().unwrap();
            prepared.verify().unwrap();
        }
    }
}
