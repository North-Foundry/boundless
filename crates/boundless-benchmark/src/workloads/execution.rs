//! Executor steady-state, lifecycle transition, validation, and end-to-end workloads.

use std::hint::black_box;
use std::sync::OnceLock;
use std::time::Duration;

use boundless_sdk::{
    AxisKinematicLimits, AxisLimits, AxisSpace, CommandedVelocity, ExecutionContext,
    ExecutionError, ExecutionEvent, ExecutionState, ExecutionStep, LinearPath, MotionDiagnostics,
    MotionExecutor, MotionPrimitive, MotionProfile, MotionValidator, Position, PrimitiveError,
    PrimitiveResult, ProposedMotion, Scalar, TimedMovement, ValidationContext, ValidationError,
};
use boundless_sim::drive_executor;
use boundless_standard::{
    Dwell, LinearMovement, PositionLimitValidator, TimedMovementPrimitive,
    TrapezoidalProfileGenerator, TrapezoidalVelocityProfile,
};

use super::common;
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, ParameterKind,
    ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadDetails, WorkloadSettings,
};
use crate::workloads::profiles::SinusoidalProfile;

/// Steady-state executor interpolation.
pub struct SteadyExecutionWorkload;
/// Activation, completion, and primitive boundary transitions.
pub struct TransitionWorkload;
/// Mandatory validation and validator overhead.
pub struct ValidationWorkload;
/// Complete motion programs.
pub struct EndToEndWorkload;

impl BenchmarkWorkload for SteadyExecutionWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "execution.steady",
                1,
                "Steady-state executor tick",
                "Measures one active MotionExecutor::tick invocation outside fixture preparation.",
                BenchmarkCategory::Execution,
                vec![
                    ParameterSpec::required("axis_count", ParameterKind::Integer),
                    ParameterSpec::required("variant", ParameterKind::Text),
                    ParameterSpec::optional("phase", ParameterKind::Text),
                    ParameterSpec::optional("validator_count", ParameterKind::Integer),
                ],
            )
        })
    }

    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let count = common::axis_count(parameters)?;
        let variant = common::text(parameters, "variant", "");
        let phase = common::text(parameters, "phase", "cruise");
        let validators =
            usize::try_from(parameters.integer("validator_count").unwrap_or(0)).unwrap_or(0);
        let space = common::axis_space(count, "linear")?;
        let start = space.position(vec![0.0; count]).map_err(axis_error)?;
        let target = space
            .position(
                (0..count)
                    .map(|index| (index as Scalar + 1.0) * 500.0)
                    .collect::<Vec<_>>(),
            )
            .map_err(axis_error)?;
        let tick = settings.tick();
        let planned = settings.planned_operations().max(2);
        common::validate_logical_duration(settings, planned + 16)?;
        let (profile, skip_ticks, phase_range) = match variant {
            "constant" => (None, 0, None),
            "trapezoidal" => profile_fixture("trapezoidal", phase, planned, tick)?,
            "triangular" => profile_fixture("triangular", phase, planned, tick)?,
            "asymmetric" => profile_fixture("asymmetric", phase, planned, tick)?,
            "custom_profile" => (
                Some(Box::new(
                    SinusoidalProfile::new(Duration::from_nanos(
                        tick.as_nanos() as u64 * (planned + 4),
                    ))
                    .map_err(profile_error)?,
                ) as Box<dyn MotionProfile>),
                0,
                None,
            ),
            "custom_primitive" => {
                let executor = build_executor(space.clone(), start.clone(), validators)?;
                return prepare_custom_primitive(executor, start, target, tick, planned, settings);
            }
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported steady-state variant {other:?}"
                )));
            }
        };

        let mut executor = build_executor(space.clone(), start.clone(), validators)?;
        match profile {
            Some(profile) => {
                let path = LinearPath::new(start.clone(), target.clone()).map_err(motion_error)?;
                let movement = TimedMovement::from_boxed_with_profile(Box::new(path), profile)
                    .map_err(motion_error)?;
                executor
                    .enqueue(TimedMovementPrimitive::new(movement))
                    .map_err(execution_error)?;
            }
            None => {
                let duration = Duration::from_nanos(
                    tick.as_nanos() as u64 * (skip_ticks as u64 + planned + 4),
                );
                let movement = LinearMovement::builder()
                    .targets(vec![boundless_sdk::AxisTarget::new(
                        common::axis_name(0),
                        target.as_slice()[0],
                    )])
                    .timing(duration)
                    .build()
                    .map_err(primitive_error)?;
                executor.enqueue(movement).map_err(execution_error)?;
            }
        }
        executor.start().map_err(execution_error)?;
        for _ in 0..skip_ticks {
            executor.tick(tick).map_err(execution_error)?;
        }
        let expected_min = tick
            .checked_mul(u32::try_from(skip_ticks).unwrap_or(u32::MAX))
            .ok_or_else(|| BenchmarkError::new("steady-state logical duration overflowed"))?;
        let expected_max = tick
            .checked_mul(u32::try_from(skip_ticks as u64 + planned).unwrap_or(u32::MAX))
            .ok_or_else(|| BenchmarkError::new("steady-state logical duration overflowed"))?;
        Ok(Box::new(PreparedSteady {
            executor,
            expected_min,
            expected_max,
            phase_range,
            tick,
            _space: space,
        }))
    }
}

fn prepare_custom_primitive(
    mut executor: MotionExecutor<'static>,
    start: Position,
    target: Position,
    tick: Duration,
    planned: u64,
    _settings: &WorkloadSettings,
) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
    let space = start.axis_space().clone();
    let duration = Duration::from_nanos(tick.as_nanos() as u64 * (planned + 4));
    executor
        .enqueue(CustomLinearPrimitive::new(start, target, duration))
        .map_err(execution_error)?;
    executor.start().map_err(execution_error)?;
    let expected_time = tick
        .checked_mul(u32::try_from(planned).unwrap_or(u32::MAX))
        .ok_or_else(|| BenchmarkError::new("custom primitive duration overflowed"))?;
    Ok(Box::new(PreparedSteady {
        executor,
        expected_min: Duration::ZERO,
        expected_max: expected_time,
        phase_range: None,
        tick,
        _space: space,
    }))
}

struct PreparedSteady {
    executor: MotionExecutor<'static>,
    expected_min: Duration,
    expected_max: Duration,
    phase_range: Option<(Scalar, Scalar)>,
    tick: Duration,
    _space: AxisSpace,
}

impl PreparedWorkload for PreparedSteady {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let step = self.executor.tick(self.tick).map_err(execution_error)?;
        black_box(step);
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        let snapshot = self.executor.snapshot();
        if snapshot.state() != ExecutionState::Running {
            return Err(BenchmarkError::new(format!(
                "steady-state executor is {:?}, not Running",
                snapshot.state()
            )));
        }
        if snapshot.active_primitive().is_none() {
            return Err(BenchmarkError::new(
                "steady-state executor has no active primitive",
            ));
        }
        let time = snapshot.execution_time();
        if time < self.expected_min || time > self.expected_max {
            return Err(BenchmarkError::new(format!(
                "steady-state logical time {time:?} is outside the expected window"
            )));
        }
        if snapshot
            .commanded_position()
            .as_slice()
            .iter()
            .any(|coordinate| !coordinate.is_finite())
        {
            return Err(BenchmarkError::new("steady-state position is not finite"));
        }
        if let (Some(progress), Some((minimum, maximum))) =
            (snapshot.primitive_progress(), self.phase_range)
            && (progress < minimum - 1e-9 || progress > maximum + 1e-9)
        {
            return Err(BenchmarkError::new(format!(
                "steady-state progress {progress} left the requested phase"
            )));
        }
        Ok(())
    }

    fn motion_duration_per_operation_ns(&self) -> Option<u64> {
        u64::try_from(self.tick.as_nanos()).ok()
    }
}

impl BenchmarkWorkload for TransitionWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "execution.transition",
                1,
                "Executor lifecycle transition",
                "Measures activation, completion, and primitive boundary transitions.",
                BenchmarkCategory::Execution,
                vec![
                    ParameterSpec::required("kind", ParameterKind::Text),
                    ParameterSpec::optional("axis_count", ParameterKind::Integer),
                    ParameterSpec::optional("count", ParameterKind::Integer),
                ],
            )
        })
    }

    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let kind = TransitionKind::parse(common::text(parameters, "kind", ""))?;
        let count = usize::try_from(parameters.integer("axis_count").unwrap_or(3))
            .ok()
            .filter(|count| (1..=32).contains(count))
            .ok_or_else(|| BenchmarkError::new("axis_count must be between 1 and 32"))?;
        let events = usize::try_from(parameters.integer("count").unwrap_or(1))
            .ok()
            .filter(|count| (1..=4096).contains(count))
            .ok_or_else(|| BenchmarkError::new("count must be between 1 and 4096"))?;
        let space = common::axis_space(count, "linear")?;
        let entries = settings.planned_operations().max(1);
        let mut pool = Vec::with_capacity(usize::try_from(entries).unwrap_or(1));
        for _ in 0..entries {
            pool.push(PoolEntry {
                executor: prepare_transition_executor(&kind, &space, settings, events)?,
                outcome: None,
            });
        }
        Ok(Box::new(PreparedTransition {
            kind,
            entries,
            pool,
            next: 0,
            expected_completions: events,
            tick: settings.tick(),
        }))
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum TransitionKind {
    ActivationLinear,
    ActivationConstrained,
    FinalCompletion,
    LinearLinear,
    MotionDwell,
    PositiveCompletions,
    ZeroCompletions,
    ZeroLimit,
    Fault,
}

impl TransitionKind {
    fn parse(value: &str) -> Result<Self, BenchmarkError> {
        Ok(match value {
            "activation_linear" => Self::ActivationLinear,
            "activation_constrained" => Self::ActivationConstrained,
            "final_completion" => Self::FinalCompletion,
            "linear_linear" => Self::LinearLinear,
            "motion_dwell" => Self::MotionDwell,
            "positive_completions" => Self::PositiveCompletions,
            "zero_completions" => Self::ZeroCompletions,
            "zero_limit" => Self::ZeroLimit,
            "fault" => Self::Fault,
            other => {
                return Err(BenchmarkError::new(format!(
                    "unsupported transition kind {other:?}"
                )));
            }
        })
    }
}

struct PoolEntry {
    executor: MotionExecutor<'static>,
    outcome: Option<PoolOutcome>,
}

enum PoolOutcome {
    Step(Box<ExecutionStep>),
    Fault(String),
}

struct PreparedTransition {
    kind: TransitionKind,
    entries: u64,
    pool: Vec<PoolEntry>,
    next: usize,
    expected_completions: usize,
    tick: Duration,
}

impl PreparedWorkload for PreparedTransition {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let entry = self
            .pool
            .get_mut(self.next)
            .ok_or_else(|| BenchmarkError::new("transition pool exhausted"))?;
        self.next += 1;
        let budget = if matches!(
            self.kind,
            TransitionKind::ZeroCompletions | TransitionKind::ZeroLimit
        ) {
            Duration::ZERO
        } else {
            self.tick
        };
        let outcome = entry.executor.tick(budget);
        match (self.kind, outcome) {
            (TransitionKind::Fault, Err(ExecutionError::Faulted { fault, .. })) => {
                entry.outcome = Some(PoolOutcome::Fault(fault.code.to_string()));
            }
            (TransitionKind::Fault, Ok(_)) => {
                return Err(BenchmarkError::new(
                    "expected validator rejection did not occur",
                ));
            }
            (_, Ok(step)) => entry.outcome = Some(PoolOutcome::Step(Box::new(step))),
            (_, Err(error)) => return Err(execution_error(error)),
        }
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        if self.next as u64 > self.entries {
            return Err(BenchmarkError::new("transition pool over-consumed"));
        }
        for entry in self.pool.iter().take(self.next) {
            match (&self.kind, entry.outcome.as_ref()) {
                (TransitionKind::Fault, Some(PoolOutcome::Fault(code))) => {
                    if code != "boundless.axis.position_limit" {
                        return Err(BenchmarkError::new(format!("unexpected fault code {code}")));
                    }
                }
                (TransitionKind::Fault, _) => {
                    return Err(BenchmarkError::new("fault outcome was not recorded"));
                }
                (_, Some(PoolOutcome::Step(step))) => {
                    verify_transition_step(self.kind, step, self.expected_completions)?;
                }
                (_, _) => {
                    return Err(BenchmarkError::new("transition outcome was not recorded"));
                }
            }
        }
        Ok(())
    }
}

fn verify_transition_step(
    kind: TransitionKind,
    step: &ExecutionStep,
    expected_completions: usize,
) -> Result<(), BenchmarkError> {
    let completions = step
        .events()
        .iter()
        .filter(|event| matches!(event, ExecutionEvent::PrimitiveCompleted { .. }))
        .count();
    let starts = step
        .events()
        .iter()
        .filter(|event| matches!(event, ExecutionEvent::PrimitiveStarted { .. }))
        .count();
    match kind {
        TransitionKind::ActivationLinear | TransitionKind::ActivationConstrained => {
            if starts != 1 || step.snapshot().state() != ExecutionState::Running {
                return Err(BenchmarkError::new(
                    "activation did not start one running primitive",
                ));
            }
        }
        TransitionKind::FinalCompletion => {
            if step.snapshot().state() != ExecutionState::Completed || completions != 1 {
                return Err(BenchmarkError::new(
                    "final completion did not complete execution",
                ));
            }
        }
        TransitionKind::LinearLinear | TransitionKind::MotionDwell => {
            if completions != 1 || starts != 1 || step.snapshot().state() != ExecutionState::Running
            {
                return Err(BenchmarkError::new(
                    "boundary tick did not complete one primitive and start the next",
                ));
            }
        }
        TransitionKind::PositiveCompletions | TransitionKind::ZeroCompletions => {
            if completions != expected_completions {
                return Err(BenchmarkError::new(format!(
                    "completed {completions} primitives, expected {expected_completions}"
                )));
            }
        }
        TransitionKind::ZeroLimit => {
            if completions != 1024 {
                return Err(BenchmarkError::new(format!(
                    "zero-time yield completed {completions} primitives instead of 1024"
                )));
            }
            if step.snapshot().pending_count() == 0 {
                return Err(BenchmarkError::new(
                    "zero-time yield did not leave pending work",
                ));
            }
        }
        TransitionKind::Fault => {}
    }
    Ok(())
}

impl BenchmarkWorkload for ValidationWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "execution.validation",
                1,
                "Motion validation",
                "Measures accepted, rejected, multiple, and custom proposal validation.",
                BenchmarkCategory::Validation,
                vec![
                    ParameterSpec::required("kind", ParameterKind::Text),
                    ParameterSpec::required("axis_count", ParameterKind::Integer),
                    ParameterSpec::optional("validator_count", ParameterKind::Integer),
                ],
            )
        })
    }

    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let kind = common::text(parameters, "kind", "");
        let count = common::axis_count(parameters)?;
        let space = common::axis_space(count, "linear")?;
        let start = space.position(vec![0.0; count]).map_err(axis_error)?;
        let target = space
            .position(
                (0..count)
                    .map(|index| (index as Scalar + 1.0) * 20.0)
                    .collect::<Vec<_>>(),
            )
            .map_err(axis_error)?;
        let tick = settings.tick();
        let planned = settings.planned_operations().max(1);
        match kind {
            "accepted" | "multiple" | "custom" => {
                let validators = match kind {
                    "multiple" => {
                        usize::try_from(parameters.integer("validator_count").unwrap_or(2))
                            .unwrap_or(2)
                            .clamp(1, 32)
                    }
                    _ => 1,
                };
                let mut executor = MotionExecutor::builder()
                    .initial_position(start.clone())
                    .validator(PositionLimitValidator::new(limit_set(&space)?));
                for _ in 1..validators {
                    executor = executor.validator(PassThroughValidator);
                }
                if kind == "custom" {
                    executor = executor.validator(CoordinateCeilingValidator);
                }
                let mut executor = executor.build().map_err(execution_error)?;
                let duration = Duration::from_nanos(tick.as_nanos() as u64 * (planned + 2));
                executor
                    .enqueue(
                        LinearMovement::builder()
                            .targets(vec![boundless_sdk::AxisTarget::new(
                                common::axis_name(0),
                                target.as_slice()[0],
                            )])
                            .timing(duration)
                            .build()
                            .map_err(primitive_error)?,
                    )
                    .map_err(execution_error)?;
                executor.start().map_err(execution_error)?;
                Ok(Box::new(PreparedValidation {
                    executor: Some(executor),
                    expected_time: tick
                        .checked_mul(u32::try_from(planned).unwrap_or(u32::MAX))
                        .ok_or_else(|| BenchmarkError::new("validation duration overflowed"))?,
                    rejected: false,
                }))
            }
            "rejected" => {
                let mut executor = MotionExecutor::builder()
                    .initial_position(start.clone())
                    .validator(PositionLimitValidator::new(limit_set(&space)?))
                    .build()
                    .map_err(execution_error)?;
                let beyond = space
                    .position(vec![2_000_000.0; count])
                    .map_err(axis_error)?;
                executor
                    .enqueue(CustomLinearPrimitive::new(start, beyond, tick))
                    .map_err(execution_error)?;
                executor.start().map_err(execution_error)?;
                Ok(Box::new(PreparedValidation {
                    executor: Some(executor),
                    expected_time: Duration::ZERO,
                    rejected: true,
                }))
            }
            other => Err(BenchmarkError::new(format!(
                "unsupported validation kind {other:?}"
            ))),
        }
    }
}

struct PreparedValidation {
    executor: Option<MotionExecutor<'static>>,
    expected_time: Duration,
    rejected: bool,
}

impl PreparedWorkload for PreparedValidation {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let executor = self
            .executor
            .as_mut()
            .ok_or_else(|| BenchmarkError::new("validation executor was consumed"))?;
        let result = executor.tick(Duration::from_nanos(1_000_000));
        if self.rejected {
            match result {
                Err(ExecutionError::Faulted { fault, .. })
                    if fault.code.to_string() == "boundless.axis.position_limit" =>
                {
                    Ok(())
                }
                _ => Err(BenchmarkError::new(
                    "expected position-limit rejection was not produced",
                )),
            }
        } else {
            result.map_err(execution_error)?;
            Ok(())
        }
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        let executor = self
            .executor
            .as_ref()
            .ok_or_else(|| BenchmarkError::new("validation executor was consumed"))?;
        if self.rejected {
            if !matches!(executor.state(), ExecutionState::Faulted)
                || executor.fault().map(|fault| fault.code.to_string())
                    != Some("boundless.axis.position_limit".to_owned())
            {
                return Err(BenchmarkError::new("retained validation fault changed"));
            }
        } else if executor.state() != ExecutionState::Running
            || executor.snapshot().execution_time() > self.expected_time
        {
            return Err(BenchmarkError::new(
                "validated executor left its running window",
            ));
        }
        Ok(())
    }

    fn operation_limit(&self) -> Option<u64> {
        self.rejected.then_some(1)
    }
}

impl BenchmarkWorkload for EndToEndWorkload {
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "execution.end_to_end",
                1,
                "End-to-end motion program",
                "Measures complete executor-driven motion programs.",
                BenchmarkCategory::Execution,
                vec![
                    ParameterSpec::required("program", ParameterKind::Text),
                    ParameterSpec::optional("movements", ParameterKind::Integer),
                ],
            )
        })
    }

    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        let program = common::text(parameters, "program", "");
        let movements = usize::try_from(parameters.integer("movements").unwrap_or(100))
            .ok()
            .filter(|movements| (1..=10_000).contains(movements))
            .ok_or_else(|| BenchmarkError::new("movements must be between 1 and 10000"))?;
        let (space, primitives, expected, logical) = build_program(program, settings, movements)?;
        let mut executor = MotionExecutor::new(
            space
                .position(vec![0.0; space.dimension()])
                .map_err(axis_error)?,
        )
        .map_err(execution_error)?;
        for primitive in primitives {
            executor.enqueue_boxed(primitive).map_err(execution_error)?;
        }
        executor.start().map_err(execution_error)?;
        let ticks = (logical.as_nanos() / u128::from(settings.logical_tick_ns)) as u64 + 64;
        Ok(Box::new(PreparedEndToEnd {
            executor: Some(executor),
            expected,
            logical,
            tick: settings.tick(),
            max_ticks: usize::try_from(ticks).unwrap_or(usize::MAX).max(1),
            outcome: None,
            executed: false,
        }))
    }
}

struct PreparedEndToEnd {
    executor: Option<MotionExecutor<'static>>,
    expected: Position,
    logical: Duration,
    tick: Duration,
    max_ticks: usize,
    outcome: Option<boundless_sim::RunOutcome>,
    executed: bool,
}

impl PreparedWorkload for PreparedEndToEnd {
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        if self.executed {
            return Err(BenchmarkError::new(
                "end-to-end workload can be executed only once per fixture",
            ));
        }
        let executor = self
            .executor
            .as_mut()
            .ok_or_else(|| BenchmarkError::new("end-to-end executor was consumed"))?;
        let max_ticks = std::num::NonZeroUsize::new(self.max_ticks)
            .ok_or_else(|| BenchmarkError::new("tick limit must be positive"))?;
        let outcome = drive_executor(executor, self.tick, max_ticks, |_| {})
            .map_err(|error| BenchmarkError::new(error.to_string()))?;
        self.outcome = Some(outcome);
        self.executed = true;
        Ok(())
    }

    fn verify(&self) -> Result<(), BenchmarkError> {
        if !self.executed {
            return Ok(());
        }
        let outcome = self
            .outcome
            .as_ref()
            .ok_or_else(|| BenchmarkError::new("end-to-end outcome is missing"))?;
        if !outcome.is_complete() {
            return Err(BenchmarkError::new("end-to-end program did not complete"));
        }
        if outcome.ticks() == 0 {
            return Err(BenchmarkError::new("end-to-end program made no tick calls"));
        }
        let snapshot = outcome.snapshot();
        if snapshot.commanded_position() != &self.expected {
            return Err(BenchmarkError::new(format!(
                "end-to-end final position {:?} does not match the expected {:?}",
                snapshot.commanded_position().as_slice(),
                self.expected.as_slice()
            )));
        }
        if snapshot.execution_time() != self.logical {
            return Err(BenchmarkError::new(format!(
                "end-to-end logical duration {:?} does not match the expected {:?}",
                snapshot.execution_time(),
                self.logical
            )));
        }
        Ok(())
    }

    fn motion_duration_per_operation_ns(&self) -> Option<u64> {
        u64::try_from(self.logical.as_nanos()).ok()
    }

    fn details(&self) -> Option<WorkloadDetails> {
        let outcome = self.outcome.as_ref()?;
        Some(WorkloadDetails {
            logical_motion_ns: u64::try_from(self.logical.as_nanos()).ok(),
            executor_ticks: Some(outcome.ticks() as u64),
            completed_primitives: None,
            final_position: Some(outcome.snapshot().commanded_position().as_slice().to_vec()),
            note: None,
            ..WorkloadDetails::default()
        })
    }

    fn operation_limit(&self) -> Option<u64> {
        Some(1)
    }
}

type BoxedPrimitive = Box<dyn MotionPrimitive>;
type ProgramFixture = (AxisSpace, Vec<BoxedPrimitive>, Position, Duration);
type ProfileFixture = (
    Option<Box<dyn MotionProfile>>,
    usize,
    Option<(Scalar, Scalar)>,
);

fn build_program(
    program: &str,
    settings: &WorkloadSettings,
    movements: usize,
) -> Result<ProgramFixture, BenchmarkError> {
    let tick = settings.tick();
    match program {
        "linear3" => {
            let space = common::axis_space(3, "linear")?;
            let primitives = vec![linear_primitive(
                &space,
                &[120.0, -60.0, 30.0],
                Duration::from_secs(1),
            )?];
            let expected = space
                .position(vec![120.0, -60.0, 30.0])
                .map_err(axis_error)?;
            Ok((space, primitives, expected, Duration::from_secs(1)))
        }
        "rectangle" => {
            let space = common::axis_space(2, "linear")?;
            let points = [[100.0, 0.0], [100.0, 60.0], [0.0, 60.0], [0.0, 0.0]];
            let mut primitives = Vec::new();
            let mut logical = Duration::ZERO;
            for point in points {
                primitives.push(linear_primitive(
                    &space,
                    &point,
                    Duration::from_millis(100),
                )?);
                logical += Duration::from_millis(100);
            }
            Ok((
                space.clone(),
                primitives,
                space.position(vec![0.0, 0.0]).map_err(axis_error)?,
                logical,
            ))
        }
        "spatial" => {
            let space = common::axis_space(3, "linear")?;
            let points = [
                [10.0, 0.0, 0.0],
                [10.0, 20.0, 0.0],
                [10.0, 20.0, 30.0],
                [0.0, 20.0, 30.0],
                [0.0, 0.0, 30.0],
                [0.0, 0.0, 0.0],
            ];
            let mut primitives = Vec::new();
            let mut logical = Duration::ZERO;
            for point in points {
                primitives.push(linear_primitive(&space, &point, Duration::from_millis(50))?);
                logical += Duration::from_millis(50);
            }
            Ok((
                space.clone(),
                primitives,
                space.position(vec![0.0, 0.0, 0.0]).map_err(axis_error)?,
                logical,
            ))
        }
        "five_axis" => {
            let space = common::axis_space(5, "linear")?;
            let mut primitives = Vec::new();
            let mut logical = Duration::ZERO;
            for index in 0..5 {
                let mut point = vec![0.0; 5];
                point[index] = 10.0 * (index as Scalar + 1.0);
                primitives.push(linear_primitive(
                    &space,
                    &point,
                    Duration::from_millis(100),
                )?);
                logical += Duration::from_millis(100);
            }
            Ok((
                space.clone(),
                primitives,
                space
                    .position(vec![10.0, 20.0, 30.0, 40.0, 50.0])
                    .map_err(axis_error)?,
                logical,
            ))
        }
        "short_program" => {
            let space = common::axis_space(3, "linear")?;
            let mut primitives = Vec::new();
            let mut logical = Duration::ZERO;
            for index in 0..movements {
                let point = [
                    (index % 10) as Scalar,
                    ((index + 3) % 7) as Scalar,
                    ((index + 5) % 5) as Scalar,
                ];
                primitives.push(linear_primitive(&space, &point, Duration::from_millis(5))?);
                logical += Duration::from_millis(5);
            }
            let expected = space
                .position({
                    let index = movements - 1;
                    vec![
                        (index % 10) as Scalar,
                        ((index + 3) % 7) as Scalar,
                        ((index + 5) % 5) as Scalar,
                    ]
                })
                .map_err(axis_error)?;
            Ok((space, primitives, expected, logical))
        }
        "long_dwell" => {
            let space = common::axis_space(2, "linear")?;
            let primitives: Vec<BoxedPrimitive> = vec![
                linear_primitive(&space, &[100.0, 50.0], Duration::from_secs(1))?,
                Box::new(Dwell::new(Duration::from_millis(200)).map_err(primitive_error)?),
                linear_primitive(&space, &[0.0, 0.0], Duration::from_secs(1))?,
            ];
            let logical = Duration::from_millis(2200);
            Ok((
                space.clone(),
                primitives,
                space.position(vec![0.0, 0.0]).map_err(axis_error)?,
                logical,
            ))
        }
        "transitions" => {
            let space = common::axis_space(2, "linear")?;
            let mut primitives = Vec::new();
            let mut logical = Duration::ZERO;
            for index in 0..movements {
                let point = [
                    (index % 2) as Scalar * 10.0,
                    ((index + 1) % 2) as Scalar * 10.0,
                ];
                primitives.push(linear_primitive(&space, &point, tick)?);
                logical += tick;
            }
            let index = movements - 1;
            let expected = space
                .position(vec![
                    (index % 2) as Scalar * 10.0,
                    ((index + 1) % 2) as Scalar * 10.0,
                ])
                .map_err(axis_error)?;
            Ok((space, primitives, expected, logical))
        }
        other => Err(BenchmarkError::new(format!(
            "unsupported end-to-end program {other:?}"
        ))),
    }
}

fn linear_primitive(
    space: &AxisSpace,
    point: &[Scalar],
    duration: Duration,
) -> Result<Box<dyn MotionPrimitive>, BenchmarkError> {
    let targets = point
        .iter()
        .enumerate()
        .map(|(index, value)| boundless_sdk::AxisTarget::new(common::axis_name(index), *value))
        .collect::<Vec<_>>();
    let _ = space;
    let movement = LinearMovement::builder()
        .targets(targets)
        .timing(duration)
        .build()
        .map_err(|error| BenchmarkError::new(error.to_string()))?;
    Ok(Box::new(movement))
}

fn build_executor(
    space: AxisSpace,
    initial: Position,
    validators: usize,
) -> Result<MotionExecutor<'static>, BenchmarkError> {
    let mut builder = MotionExecutor::builder().initial_position(initial);
    if validators > 0 {
        builder = builder.validator(PositionLimitValidator::new(limit_set(&space)?));
    }
    for _ in 1..validators {
        builder = builder.validator(PassThroughValidator);
    }
    builder.build().map_err(execution_error)
}

fn limit_set(space: &AxisSpace) -> Result<AxisLimits, BenchmarkError> {
    let mut builder = AxisLimits::builder(space.clone());
    for index in 0..space.dimension() {
        builder = builder.axis(
            common::axis_name(index),
            boundless_sdk::AxisLimit::new(Some(-1_000_000.0), Some(1_000_000.0))
                .map_err(|error| BenchmarkError::new(error.to_string()))?,
        );
    }
    builder
        .build()
        .map_err(|error| BenchmarkError::new(error.to_string()))
}

fn prepare_transition_executor(
    kind: &TransitionKind,
    space: &AxisSpace,
    settings: &WorkloadSettings,
    events: usize,
) -> Result<MotionExecutor<'static>, BenchmarkError> {
    let tick = settings.tick();
    let initial = space
        .position(vec![0.0; space.dimension()])
        .map_err(axis_error)?;
    match kind {
        TransitionKind::ActivationLinear => {
            let mut executor = MotionExecutor::new(initial).map_err(execution_error)?;
            enqueue_linear(&mut executor, space, Duration::from_secs(10))?;
            executor.start().map_err(execution_error)?;
            Ok(executor)
        }
        TransitionKind::ActivationConstrained => {
            let mut executor = MotionExecutor::new(initial.clone()).map_err(execution_error)?;
            let mut builder = AxisKinematicLimits::builder(space.clone());
            for index in 0..space.dimension() {
                let limit = boundless_sdk::AxisKinematicLimit::default()
                    .with_velocity(100.0)
                    .and_then(|limit| limit.with_acceleration(1000.0))
                    .and_then(|limit| limit.with_deceleration(1000.0))
                    .map_err(|error| BenchmarkError::new(error.to_string()))?;
                builder = builder.axis(common::axis_name(index), limit);
            }
            let limits = builder
                .build()
                .map_err(|error| BenchmarkError::new(error.to_string()))?;
            let movement = LinearMovement::builder()
                .targets(vec![boundless_sdk::AxisTarget::new(
                    common::axis_name(0),
                    100.0,
                )])
                .timing(
                    boundless_sdk::FeedRate::millimeters_per_second(60.0)
                        .map_err(|error| BenchmarkError::new(error.to_string()))?,
                )
                .kinematic_limits(limits)
                .profile_generator(TrapezoidalProfileGenerator)
                .build()
                .map_err(primitive_error)?;
            executor.enqueue(movement).map_err(execution_error)?;
            executor.start().map_err(execution_error)?;
            Ok(executor)
        }
        TransitionKind::FinalCompletion => {
            let mut executor = MotionExecutor::new(initial.clone()).map_err(execution_error)?;
            enqueue_linear(&mut executor, space, tick * 2)?;
            executor.start().map_err(execution_error)?;
            executor.tick(tick).map_err(execution_error)?;
            Ok(executor)
        }
        TransitionKind::LinearLinear | TransitionKind::MotionDwell => {
            let mut executor = MotionExecutor::new(initial.clone()).map_err(execution_error)?;
            let first = tick + tick / 2;
            enqueue_linear(&mut executor, space, first)?;
            if *kind == TransitionKind::MotionDwell {
                executor
                    .enqueue(Dwell::new(Duration::from_secs(5)).map_err(primitive_error)?)
                    .map_err(execution_error)?;
            } else {
                enqueue_linear(&mut executor, space, Duration::from_secs(5))?;
            }
            executor.start().map_err(execution_error)?;
            executor.tick(tick).map_err(execution_error)?;
            Ok(executor)
        }
        TransitionKind::PositiveCompletions => {
            let mut executor = MotionExecutor::new(initial.clone()).map_err(execution_error)?;
            let each = tick / u32::try_from(events).unwrap_or(u32::MAX).max(1);
            for _ in 0..events {
                enqueue_linear(&mut executor, space, each)?;
            }
            executor.start().map_err(execution_error)?;
            Ok(executor)
        }
        TransitionKind::ZeroCompletions => {
            let mut executor = MotionExecutor::new(initial.clone()).map_err(execution_error)?;
            for _ in 0..events {
                executor
                    .enqueue(ZeroCompletionPrimitive)
                    .map_err(execution_error)?;
            }
            executor.start().map_err(execution_error)?;
            Ok(executor)
        }
        TransitionKind::ZeroLimit => {
            let mut executor = MotionExecutor::new(initial.clone()).map_err(execution_error)?;
            for _ in 0..2048 {
                executor
                    .enqueue(ZeroCompletionPrimitive)
                    .map_err(execution_error)?;
            }
            executor.start().map_err(execution_error)?;
            Ok(executor)
        }
        TransitionKind::Fault => {
            let mut executor = MotionExecutor::builder()
                .initial_position(initial.clone())
                .validator(PositionLimitValidator::new(limit_set(space)?))
                .build()
                .map_err(execution_error)?;
            let beyond = space
                .position(vec![2_000_000.0; space.dimension()])
                .map_err(axis_error)?;
            executor
                .enqueue(CustomLinearPrimitive::new(initial, beyond, tick))
                .map_err(execution_error)?;
            executor.start().map_err(execution_error)?;
            Ok(executor)
        }
    }
}

fn enqueue_linear(
    executor: &mut MotionExecutor<'static>,
    space: &AxisSpace,
    duration: Duration,
) -> Result<(), BenchmarkError> {
    let target = space
        .position(
            (0..space.dimension())
                .map(|index| (index as Scalar + 1.0) * 100.0)
                .collect::<Vec<_>>(),
        )
        .map_err(axis_error)?;
    executor
        .enqueue(
            LinearMovement::builder()
                .targets(vec![boundless_sdk::AxisTarget::new(
                    common::axis_name(0),
                    target.as_slice()[0],
                )])
                .timing(duration)
                .build()
                .map_err(primitive_error)?,
        )
        .map_err(execution_error)?;
    Ok(())
}

struct ZeroCompletionPrimitive;

impl MotionPrimitive for ZeroCompletionPrimitive {
    fn name(&self) -> &str {
        "zero completion"
    }

    fn tick(
        &mut self,
        context: &mut ExecutionContext<'_>,
        _available_time: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        context.command_position(context.commanded_position().clone())?;
        Ok(PrimitiveResult::completed(Duration::ZERO))
    }
}

/// A custom third-party-style primitive implemented only through the SDK.
struct CustomLinearPrimitive {
    start: Vec<Scalar>,
    target: Vec<Scalar>,
    duration: Duration,
    elapsed: Duration,
    space: AxisSpace,
}

impl CustomLinearPrimitive {
    fn new(start: Position, target: Position, duration: Duration) -> Self {
        Self {
            start: start.as_slice().to_vec(),
            target: target.as_slice().to_vec(),
            duration,
            elapsed: Duration::ZERO,
            space: start.axis_space().clone(),
        }
    }
}

impl MotionPrimitive for CustomLinearPrimitive {
    fn name(&self) -> &str {
        "custom linear"
    }

    fn initialize(&mut self, context: &ExecutionContext<'_>) -> Result<(), PrimitiveError> {
        if context.commanded_position().as_slice() != self.start.as_slice() {
            return Err(PrimitiveError::new(
                "benchmark.custom.start",
                "custom primitive start does not match the committed position",
            ));
        }
        self.elapsed = Duration::ZERO;
        Ok(())
    }

    fn tick(
        &mut self,
        context: &mut ExecutionContext<'_>,
        available_time: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        let remaining = self.duration.saturating_sub(self.elapsed);
        let consumed = available_time.min(remaining);
        self.elapsed += consumed;
        let progress = self.elapsed.as_secs_f64() / self.duration.as_secs_f64();
        let coordinates = self
            .start
            .iter()
            .zip(&self.target)
            .map(|(start, target)| start + (target - start) * progress)
            .collect::<Vec<_>>();
        let position = self
            .space
            .position(coordinates)
            .map_err(primitive_axis_error)?;
        let velocity = CommandedVelocity::new(
            self.start
                .iter()
                .zip(&self.target)
                .map(|(start, target)| Some((target - start) / self.duration.as_secs_f64()))
                .collect::<Vec<_>>(),
            None::<boundless_sdk::PathVelocity>,
        )
        .map_err(|error| PrimitiveError::new("benchmark.custom.velocity", error.to_string()))?;
        context.command_position_with_diagnostics(
            position,
            MotionDiagnostics::new()
                .with_progress(progress)
                .with_commanded_velocity(velocity),
        )?;
        Ok(if self.elapsed == self.duration {
            PrimitiveResult::completed(consumed)
        } else {
            PrimitiveResult::running(consumed)
        })
    }
}

struct PassThroughValidator;

impl MotionValidator for PassThroughValidator {
    fn validate(
        &self,
        _context: &ValidationContext<'_>,
        _proposed: &ProposedMotion<'_>,
    ) -> Result<(), ValidationError> {
        Ok(())
    }
}

struct CoordinateCeilingValidator;

impl MotionValidator for CoordinateCeilingValidator {
    fn validate(
        &self,
        _context: &ValidationContext<'_>,
        proposed: &ProposedMotion<'_>,
    ) -> Result<(), ValidationError> {
        for coordinate in proposed.target_position().as_slice() {
            if *coordinate > 1_000_000.0 {
                return Err(ValidationError::new(boundless_sdk::MotionFault::new(
                    "benchmark.custom.ceiling",
                    "benchmark",
                    "coordinate exceeded the custom ceiling",
                    None,
                    proposed.duration(),
                    boundless_sdk::FaultDetails::new(),
                )));
            }
        }
        Ok(())
    }
}

fn profile_fixture(
    variant: &str,
    phase: &str,
    planned: u64,
    tick: Duration,
) -> Result<ProfileFixture, BenchmarkError> {
    let planned_seconds = ((planned.max(2) + 32) as f64) * tick.as_secs_f64();
    let time = planned_seconds.max(0.001);
    let (velocity, acceleration, deceleration) = match variant {
        "trapezoidal" => {
            let acceleration = 0.25 / (time * time);
            (0.25 / time, acceleration, acceleration)
        }
        "asymmetric" => {
            let acceleration = 0.25 / (time * time);
            (0.25 / time, acceleration, acceleration / 2.0)
        }
        "triangular" => {
            let acceleration = 1.0 / (time * time);
            (1.0 / time, acceleration, acceleration)
        }
        _ => return Err(BenchmarkError::new("unsupported profile variant")),
    };
    let profile = TrapezoidalVelocityProfile::new(velocity, acceleration, deceleration)
        .map_err(profile_error)?;
    let acceleration_distance = profile.acceleration_distance();
    let deceleration_distance = 1.0 - acceleration_distance - profile.cruise_distance();
    let deceleration_start = 1.0 - deceleration_distance;
    let skip_seconds = match phase {
        "accel" | "boundary" => 0.0,
        "cruise" => {
            if profile.cruise_time() == 0.0 {
                return Err(BenchmarkError::new(
                    "cruise phase is unavailable for a triangular profile",
                ));
            }
            profile.acceleration_time()
        }
        "decel" => profile.acceleration_time() + profile.cruise_time(),
        other => {
            return Err(BenchmarkError::new(format!(
                "unsupported profile phase {other:?}"
            )));
        }
    };
    let (min, max) = match phase {
        "accel" => (0.0, acceleration_distance),
        "cruise" => (acceleration_distance, deceleration_start),
        "decel" => (deceleration_start, 1.0),
        "boundary" => (0.0, 1.0),
        other => {
            return Err(BenchmarkError::new(format!(
                "unsupported profile phase {other:?}"
            )));
        }
    };
    let skip_ticks = (skip_seconds / tick.as_secs_f64()).ceil() as usize + 2;
    Ok((Some(Box::new(profile)), skip_ticks, Some((min, max))))
}

fn execution_error(error: ExecutionError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

fn axis_error(error: boundless_sdk::AxisError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

fn motion_error(error: boundless_sdk::MotionError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

fn primitive_error(error: PrimitiveError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

fn primitive_axis_error(error: boundless_sdk::AxisError) -> PrimitiveError {
    PrimitiveError::new("benchmark.custom.position", error.to_string())
}

fn profile_error(error: boundless_sdk::ProfileError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}

/**
 * Register execution workloads.
 */
pub fn register(
    registry: &mut crate::registry::BenchmarkRegistry,
) -> Result<(), crate::registry::RegistryError> {
    registry.register(SteadyExecutionWorkload)?;
    registry.register(TransitionWorkload)?;
    registry.register(ValidationWorkload)?;
    registry.register(EndToEndWorkload)?;
    Ok(())
}
