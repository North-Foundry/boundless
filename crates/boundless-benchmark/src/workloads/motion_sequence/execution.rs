//! Planned steady execution and FIFO boundary transition workloads.

use std::hint::black_box;
use std::sync::OnceLock;
use std::time::Duration;

use boundless_sdk::MotionExecutor;
use boundless_standard::{ForwardBackwardLookAhead, TimedMovementPrimitive};

use super::law::Law;
use super::support::{SequenceFixture, execution_error};
use crate::registry::{
    BenchmarkCategory, BenchmarkError, BenchmarkParameters, BenchmarkWorkload, ParameterKind,
    ParameterSpec, PreparedWorkload, WorkloadDescriptor, WorkloadSettings,
};
use crate::workloads::common;

/// Planned steady execution and FIFO boundary transition workload.
pub(super) struct MotionSequenceExecutionWorkload;
struct StandardLawExecutionWorkload;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum ExecutionMode {
    Steady,
    Transition,
}

impl BenchmarkWorkload for MotionSequenceExecutionWorkload {
    /**
     * Describe the versioned workload and accepted parameters.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            WorkloadDescriptor::new(
                "execution.motion_sequence",
                1,
                "Planned sequence execution",
                "Measures a steady planned movement tick or a FIFO segment boundary transition.",
                BenchmarkCategory::Execution,
                vec![
                    ParameterSpec::required("segment_count", ParameterKind::Integer),
                    ParameterSpec::required("axis_count", ParameterKind::Integer),
                    ParameterSpec::required("mode", ParameterKind::Text),
                ],
            )
        })
    }

    /**
     * Validate inputs and construct fixtures outside measurement.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        prepare_sequence_execution(parameters, settings, None)
    }
}

impl BenchmarkWorkload for StandardLawExecutionWorkload {
    /**
     * Describe paired preplanned ordinary and movement-boundary execution.
     */
    fn descriptor(&self) -> &WorkloadDescriptor {
        static DESCRIPTOR: OnceLock<WorkloadDescriptor> = OnceLock::new();
        DESCRIPTOR.get_or_init(|| {
            let mut parameters = MotionSequenceExecutionWorkload.descriptor().parameters.clone();
            parameters.push(Law::parameter());
            WorkloadDescriptor::new(
                "execution.standard_law_sequence",
                1,
                "Standard motion law sequence execution",
                "Ticks an already active affine movement or crosses into a preplanned continuation.",
                BenchmarkCategory::Execution,
                parameters,
            )
        })
    }

    /**
     * Prepare the complete plans and running executors before timing.
     */
    fn prepare(
        &self,
        parameters: &BenchmarkParameters,
        settings: &WorkloadSettings,
    ) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
        parameters.validate_against(&self.descriptor().parameters)?;
        prepare_sequence_execution(
            parameters,
            settings,
            Some(Law::from_parameters(parameters)?),
        )
    }
}

/**
 * Prepare one independent, preactivated executor per warm-up or measured tick.
 */
fn prepare_sequence_execution(
    parameters: &BenchmarkParameters,
    settings: &WorkloadSettings,
    law: Option<Law>,
) -> Result<Box<dyn PreparedWorkload>, BenchmarkError> {
    let mode = match common::text(parameters, "mode", "") {
        "steady" => ExecutionMode::Steady,
        "transition" => ExecutionMode::Transition,
        other => {
            return Err(BenchmarkError::new(format!(
                "unsupported execution mode {other:?}"
            )));
        }
    };
    let entries = settings.planned_operations().max(1);
    let count = usize::try_from(entries)
        .map_err(|_| BenchmarkError::new("planned operation count exceeds address space"))?;
    let fixture = match law {
        Some(law) => {
            if count > 4_096 || super::support::segment_count(parameters)? > 65_536 / count {
                return Err(BenchmarkError::new(
                    "standard-law execution is capped at 4096 executors and 65536 queued movements",
                ));
            }
            SequenceFixture::for_law(parameters, law)?
        }
        None => {
            if count > 16 {
                return Err(BenchmarkError::new(
                    "sequence execution fixtures are capped at 16 prepared executors; lower iterations and warmup_operations",
                ));
            }
            SequenceFixture::new(parameters)?
        }
    };
    let mut pool = Vec::with_capacity(count);
    let tick = settings.tick();
    for _ in 0..count {
        let plan = match law {
            Some(law) => fixture.plan_with_law(law.implementation(), &ForwardBackwardLookAhead)?,
            None => fixture.plan(&ForwardBackwardLookAhead)?,
        };
        let first_duration = plan.movements()[0].duration();
        let preparation_time = match mode {
            ExecutionMode::Steady
                if tick < first_duration.saturating_sub(Duration::from_nanos(1)) =>
            {
                Duration::from_nanos(1)
            }
            ExecutionMode::Transition
                if plan.movements().len() >= 2
                    && tick / 2 > Duration::ZERO
                    && tick / 2 < first_duration
                    && tick - tick / 2 < plan.movements()[1].duration() =>
            {
                first_duration - tick / 2
            }
            _ => {
                return Err(BenchmarkError::new(
                    "tick and sequence cannot isolate the requested execution phase",
                ));
            }
        };
        let mut executor = MotionExecutor::builder()
            .initial_position(fixture.start.clone())
            .build()
            .map_err(execution_error)?;
        for movement in plan.into_movements() {
            executor
                .enqueue(TimedMovementPrimitive::new(movement))
                .map_err(execution_error)?;
        }
        executor.start().map_err(execution_error)?;
        let initial = executor.tick(preparation_time).map_err(execution_error)?;
        if initial.snapshot().active_primitive().is_none() {
            return Err(BenchmarkError::new(
                "sequence did not activate its first movement",
            ));
        }
        pool.push(SequenceExecutorEntry {
            executor,
            outcome: None,
        });
    }
    Ok(Box::new(PreparedSequenceExecution {
        mode,
        pool,
        next: 0,
        tick,
    }))
}

struct SequenceExecutorEntry {
    executor: MotionExecutor<'static>,
    outcome: Option<boundless_sdk::ExecutionStep>,
}

struct PreparedSequenceExecution {
    mode: ExecutionMode,
    pool: Vec<SequenceExecutorEntry>,
    next: usize,
    tick: Duration,
}

impl PreparedWorkload for PreparedSequenceExecution {
    /**
     * Perform one measured operation on the prepared fixture.
     */
    fn operation(&mut self) -> Result<(), BenchmarkError> {
        let entry = self
            .pool
            .get_mut(self.next)
            .ok_or_else(|| BenchmarkError::new("sequence executor pool exhausted"))?;
        self.next += 1;
        let step = entry.executor.tick(self.tick).map_err(execution_error)?;
        black_box(step.snapshot().execution_time());
        entry.outcome = Some(step);
        Ok(())
    }

    /**
     * Check the workload invariants outside the measured interval.
     */
    fn verify(&self) -> Result<(), BenchmarkError> {
        if self.next > self.pool.len() {
            return Err(BenchmarkError::new("sequence executor pool over-consumed"));
        }
        for entry in self.pool.iter().take(self.next) {
            let step = entry
                .outcome
                .as_ref()
                .ok_or_else(|| BenchmarkError::new("sequence execution step was not recorded"))?;
            if step.consumed_time() != self.tick {
                return Err(BenchmarkError::new(
                    "sequence tick did not consume the configured time budget",
                ));
            }
            match self.mode {
                ExecutionMode::Steady => {
                    if !step.events().is_empty()
                        || step.snapshot().state() != boundless_sdk::ExecutionState::Running
                        || step.snapshot().active_primitive().is_none()
                    {
                        return Err(BenchmarkError::new("steady sequence tick is not running"));
                    }
                }
                ExecutionMode::Transition => {
                    let completed = step
                        .events()
                        .iter()
                        .filter(|event| {
                            matches!(
                                event,
                                boundless_sdk::ExecutionEvent::PrimitiveCompleted { .. }
                            )
                        })
                        .count();
                    let started = step
                        .events()
                        .iter()
                        .filter(|event| {
                            matches!(
                                event,
                                boundless_sdk::ExecutionEvent::PrimitiveStarted { .. }
                            )
                        })
                        .count();
                    if completed != 1
                        || started != 1
                        || step.snapshot().active_primitive().is_none()
                    {
                        return Err(BenchmarkError::new(
                            "sequence boundary did not transition FIFO primitives",
                        ));
                    }
                    if step
                        .snapshot()
                        .primitive_elapsed_time()
                        .is_none_or(|elapsed| elapsed.is_zero())
                    {
                        return Err(BenchmarkError::new(
                            "transition tick did not advance into the next segment",
                        ));
                    }
                }
            }
        }
        Ok(())
    }

    /**
     * Report the logical duration supplied to the measured executor tick.
     */
    fn motion_duration_per_operation_ns(&self) -> Option<u64> {
        u64::try_from(self.tick.as_nanos()).ok()
    }
}

/**
 * Register the preplanned steady and FIFO transition execution workload.
 */
pub(super) fn register(
    registry: &mut crate::registry::BenchmarkRegistry,
) -> Result<(), crate::registry::RegistryError> {
    registry.register(MotionSequenceExecutionWorkload)?;
    registry.register(StandardLawExecutionWorkload)?;
    Ok(())
}
