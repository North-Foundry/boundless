use std::{borrow::Cow, time::Duration};

use crate::{
    ExecutionContext, Position, PrimitiveError, PrimitiveStatus, ProposedMotion, ValidationContext,
    ValidationPipeline,
};

use super::{
    execution_context::PositionProposal, execution_snapshot::ActiveSnapshot,
    primitive_queue::QueuedPrimitive, proposal_storage::ProposalStorage,
};

pub(super) struct ActivePrimitive<'execution> {
    pub(super) queued: QueuedPrimitive<'execution>,
    pub(super) snapshot: ActiveSnapshot,
}

pub(super) struct Invocation {
    pub(super) consumed_time: Duration,
    pub(super) execution_time: Duration,
    pub(super) elapsed_time: Duration,
    pub(super) status: PrimitiveStatus,
}

impl<'execution> ActivePrimitive<'execution> {
    /**
     * Activate queued work with its captured name and a fresh elapsed time.
     */
    pub(super) fn new(queued: QueuedPrimitive<'execution>, name: Cow<'static, str>) -> Self {
        Self {
            snapshot: ActiveSnapshot {
                identifier: queued.identifier,
                name,
                elapsed_time: Duration::ZERO,
                diagnostics: Default::default(),
            },
            queued,
        }
    }

    /**
     * Invoke the primitive and recover reusable diagnostics when it stops.
     */
    pub(super) fn invoke(
        &mut self,
        committed_position: &mut Position,
        execution_time: Duration,
        available_time: Duration,
        pipeline: &mut ValidationPipeline<'_>,
        mut storage: Option<&mut ProposalStorage>,
    ) -> Result<Invocation, PrimitiveError> {
        if let Some(storage) = &mut storage {
            storage.begin();
        }
        let result = self.invoke_and_commit(
            committed_position,
            execution_time,
            available_time,
            pipeline,
            storage.as_deref_mut(),
        );
        if let Some(storage) = storage
            && !matches!(&result, Ok(invocation) if invocation.status == PrimitiveStatus::Running)
        {
            storage.recycle_diagnostics(&mut self.snapshot.diagnostics);
        }
        result
    }

    /**
     * Check time and the whole candidate, then commit positions and diagnostics together.
     */
    fn invoke_and_commit(
        &mut self,
        committed_position: &mut Position,
        execution_time: Duration,
        available_time: Duration,
        pipeline: &mut ValidationPipeline<'_>,
        mut storage: Option<&mut ProposalStorage>,
    ) -> Result<Invocation, PrimitiveError> {
        let prepared = storage.is_some();
        let mut context = ExecutionContext::with_storage(
            committed_position,
            execution_time,
            storage.as_deref_mut(),
        );
        let result = self.queued.primitive.tick(&mut context, available_time)?;
        let consumed_time = result.consumed_time();
        let status = result.status();
        if consumed_time > available_time
            || (status == PrimitiveStatus::Running && consumed_time != available_time)
        {
            if prepared {
                return Err(PrimitiveError::prepared(
                    "boundless.execution.invalid_time_consumption",
                    "executor",
                    "the primitive reported invalid logical time consumption",
                ));
            }
            return Err(PrimitiveError::new(
                "boundless.execution.invalid_time_consumption",
                format!("primitive reported {status:?} with {consumed_time:?} consumed of {available_time:?} available"),
            ).with_source("executor"));
        }
        let end_time = execution_time
            .checked_add(consumed_time)
            .ok_or_else(|| time_overflow(prepared))?;
        let elapsed_time = self
            .snapshot
            .elapsed_time
            .checked_add(consumed_time)
            .ok_or_else(|| time_overflow(prepared))?;
        let (proposal, diagnostics) = context.into_proposal()?;
        let positions = if let Some(storage) = &storage {
            storage.positions()
        } else {
            proposal
                .as_ref()
                .map_or(&[][..], PositionProposal::as_slice)
        };
        if consumed_time.is_zero()
            && positions
                .iter()
                .any(|position| position != committed_position)
        {
            return Err(invocation_fault(
                prepared,
                "boundless.execution.zero_time_motion",
                "zero-time proposals must remain at the previously committed position",
            ));
        }

        let validation_context = ValidationContext::new(
            committed_position,
            execution_time,
            Some(self.queued.identifier),
        );
        let motion = ProposedMotion::new(committed_position, positions, consumed_time);
        if prepared {
            pipeline.validate_prepared(&validation_context, &motion)?;
        } else {
            pipeline.validate(&validation_context, &motion)?;
        }

        if status == PrimitiveStatus::Completed {
            let finalized_context =
                ExecutionContext::for_lifecycle(motion.target_position(), end_time, prepared);
            self.queued.primitive.finalize(&finalized_context)?;
        }
        if let Some(storage) = storage {
            if let Some(position) = storage.positions().last() {
                committed_position.copy_coordinates_from(position);
            }
            storage.commit_diagnostics(&mut self.snapshot.diagnostics);
        } else {
            if let Some(position) = proposal.and_then(PositionProposal::into_target) {
                *committed_position = position;
            }
            self.snapshot.diagnostics = diagnostics;
        }
        Ok(Invocation {
            consumed_time,
            execution_time: end_time,
            elapsed_time,
            status,
        })
    }
}

/**
 * Report an unrepresentable checked logical timestamp.
 */
fn time_overflow(prepared: bool) -> PrimitiveError {
    invocation_fault(
        prepared,
        "boundless.execution.time_overflow",
        "logical execution time exceeds the Duration range",
    )
}

/**
 * Construct predictable invocation failures using the selected execution contract.
 */
fn invocation_fault(prepared: bool, code: &'static str, message: &'static str) -> PrimitiveError {
    if prepared {
        PrimitiveError::prepared(code, "executor", message)
    } else {
        PrimitiveError::new(code, message).with_source("executor")
    }
}
