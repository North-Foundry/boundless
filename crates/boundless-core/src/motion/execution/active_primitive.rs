use std::time::Duration;

use crate::{
    ExecutionContext, MotionDiagnostics, Position, PrimitiveError, PrimitiveStatus, ProposedMotion,
    ValidationContext, ValidationPipeline,
};

use super::{
    execution_context::PositionProposal, execution_snapshot::ActiveSnapshot,
    primitive_queue::QueuedPrimitive,
};

pub(super) struct ActivePrimitive<'execution> {
    pub(super) queued: QueuedPrimitive<'execution>,
    pub(super) snapshot: ActiveSnapshot,
}

pub(super) struct Invocation {
    pub(super) consumed_time: Duration,
    pub(super) execution_time: Duration,
    pub(super) elapsed_time: Duration,
    pub(super) position: Position,
    pub(super) diagnostics: MotionDiagnostics,
    pub(super) status: PrimitiveStatus,
}

impl<'execution> ActivePrimitive<'execution> {
    /**
     * Capture descriptive metadata at activation and prepare a fresh elapsed time.
     */
    pub(super) fn new(queued: QueuedPrimitive<'execution>) -> Self {
        Self {
            snapshot: ActiveSnapshot {
                identifier: queued.identifier,
                name: queued.primitive.name().to_owned(),
                elapsed_time: Duration::ZERO,
                diagnostics: MotionDiagnostics::default(),
            },
            queued,
        }
    }

    /**
     * Call the active primitive, validate its staged proposal and finalize a completing invocation.
     * The caller commits the returned state only after this entire operation succeeds.
     */
    pub(super) fn invoke(
        &mut self,
        committed_position: &Position,
        execution_time: Duration,
        available_time: Duration,
        pipeline: &ValidationPipeline<'_>,
    ) -> Result<Invocation, PrimitiveError> {
        let mut context = ExecutionContext::new(committed_position, execution_time);
        let result = self.queued.primitive.tick(&mut context, available_time)?;
        let consumed_time = result.consumed_time();
        let status = result.status();
        if consumed_time > available_time
            || (status == PrimitiveStatus::Running && consumed_time != available_time)
        {
            return Err(PrimitiveError::new(
                "boundless.execution.invalid_time_consumption",
                format!("primitive reported {status:?} with {consumed_time:?} consumed of {available_time:?} available"),
            ).with_source("executor"));
        }
        let end_time = execution_time
            .checked_add(consumed_time)
            .ok_or_else(time_overflow)?;
        let elapsed_time = self
            .snapshot
            .elapsed_time
            .checked_add(consumed_time)
            .ok_or_else(time_overflow)?;
        let (proposal, diagnostics) = context.into_proposal()?;
        let positions = proposal
            .as_ref()
            .map_or(&[][..], PositionProposal::as_slice);
        if consumed_time.is_zero()
            && positions
                .iter()
                .any(|position| position != committed_position)
        {
            return Err(PrimitiveError::new(
                "boundless.execution.zero_time_motion",
                "zero-time proposals must remain at the previously committed position",
            )
            .with_source("executor"));
        }

        let validation_context = ValidationContext::new(
            committed_position,
            execution_time,
            Some(self.queued.identifier),
        );
        let motion = ProposedMotion::new(committed_position, positions, consumed_time);
        pipeline.validate(&validation_context, &motion)?;
        let position = motion.target_position().clone();

        if status == PrimitiveStatus::Completed {
            let finalized_context = ExecutionContext::new(&position, end_time);
            self.queued.primitive.finalize(&finalized_context)?;
        }
        Ok(Invocation {
            consumed_time,
            execution_time: end_time,
            elapsed_time,
            position,
            diagnostics,
            status,
        })
    }
}

/**
 * Report an unrepresentable checked logical timestamp.
 */
fn time_overflow() -> PrimitiveError {
    PrimitiveError::new(
        "boundless.execution.time_overflow",
        "logical execution time exceeds the Duration range",
    )
    .with_source("executor")
}
