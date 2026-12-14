use std::{borrow::Cow, rc::Rc, time::Duration};

use crate::{
    ExecutionContext, ExecutionError, ExecutionEvent, ExecutionSnapshot, ExecutionState,
    ExecutionStep, MotionExecutorBuilder, MotionFault, MotionPrimitive, Position, PrimitiveError,
    PrimitiveId, PrimitiveStatus, StreamingError, TimedMovement, ValidationPipeline,
};

use super::{
    ExecutionCapacities, PreparationError, PreparedEvent, PreparedOutcome, PreparedStep,
    active_primitive::ActivePrimitive, prepared::Workspace, primitive_queue::PrimitiveQueue,
    proposal_storage::ProposalStorage, stream_primitive::StreamPrimitive,
};

const MAX_ZERO_TIME_COMPLETIONS_PER_TICK: usize = 1024;

/// A deterministic FIFO executor driven by explicit logical time budgets.
pub struct MotionExecutor<'execution> {
    queue: PrimitiveQueue<'execution>,
    active: Option<ActivePrimitive<'execution>>,
    position: Position,
    execution_time: Duration,
    validation_pipeline: ValidationPipeline<'execution>,
    state: ExecutionState,
    fault: Option<Box<MotionFault>>,
    prepared: Option<Box<Workspace<'execution>>>,
}

impl<'execution> MotionExecutor<'execution> {
    /**
     * Create an idle executor at a validated initial position with no optional validators.
     */
    pub fn new(initial_position: Position) -> Result<Self, ExecutionError> {
        Self::builder().initial_position(initial_position).build()
    }

    /**
     * Configure an initial position and validators.
     */
    pub fn builder() -> MotionExecutorBuilder<'execution> {
        MotionExecutorBuilder::default()
    }

    /**
     * Validate the initial state against the configured policy.
     */
    pub(super) fn configured(
        initial_position: Position,
        validation_pipeline: ValidationPipeline<'execution>,
    ) -> Result<Self, ExecutionError> {
        validation_pipeline
            .validate_initial(&initial_position)
            .map_err(ExecutionError::InvalidInitialPosition)?;
        Ok(Self {
            queue: PrimitiveQueue::new(),
            active: None,
            position: initial_position,
            execution_time: Duration::ZERO,
            validation_pipeline,
            state: ExecutionState::Idle,
            fault: None,
            prepared: None,
        })
    }

    /**
     * Enqueue a native or external behavior and assign its execution-local identity.
     */
    pub fn enqueue(
        &mut self,
        primitive: impl MotionPrimitive + 'execution,
    ) -> Result<PrimitiveId, ExecutionError> {
        self.enqueue_boxed(Box::new(primitive))
    }

    /**
     * Enqueue a dynamically selected behavior.
     */
    pub fn enqueue_boxed(
        &mut self,
        primitive: Box<dyn MotionPrimitive + 'execution>,
    ) -> Result<PrimitiveId, ExecutionError> {
        let id = self.queue.push(primitive)?;
        self.prepared = None;
        Ok(id)
    }

    /**
     * Atomically append a finite group of primitives and return their execution identities.
     * Once the first member activates, clear_pending retains every queued continuation.
     */
    pub fn enqueue_group<I, P>(&mut self, primitives: I) -> Result<Vec<PrimitiveId>, ExecutionError>
    where
        I: IntoIterator<Item = P>,
        P: MotionPrimitive + 'execution,
    {
        let ids = self.queue.push_group(
            primitives
                .into_iter()
                .map(|primitive| Box::new(primitive) as Box<dyn MotionPrimitive + 'execution>)
                .collect(),
        )?;
        self.prepared = None;
        Ok(ids)
    }

    /**
     * Discard waiting behaviors, retaining any queued continuation of a started group.
     */
    pub fn clear_pending(&mut self) {
        self.queue.clear_pending();
        if let Some(workspace) = &mut self.prepared {
            workspace.names.truncate(self.queue.len());
        }
    }

    /**
     * Return the number of primitives awaiting activation.
     */
    pub fn pending_count(&self) -> usize {
        self.queue.len()
    }

    /**
     * Borrow the stream's last committed command.
     */
    pub(crate) fn stream_position(&self) -> &Position {
        &self.position
    }

    /**
     * Read the stream's last committed logical time.
     */
    pub(crate) fn stream_time(&self) -> Duration {
        self.execution_time
    }

    /**
     * Read the active stream primitive's identity, including while paused.
     */
    pub(crate) fn stream_active(&self) -> Option<PrimitiveId> {
        self.active.as_ref().map(|active| active.queued.identifier)
    }

    /**
     * Publish a validated suffix for the exclusive stream owner between ticks.
     * The owner checks plan generation, commitment, source, and motion continuity.
     * Return new identities and keep displaced entries alive until the
     * session has finished updating its own publication metadata.
     */
    pub(crate) fn stream_replace(
        &mut self,
        expected_active: Option<PrimitiveId>,
        expected_pending: usize,
        retain_pending: usize,
        movements: Vec<Rc<TimedMovement>>,
    ) -> Result<(Vec<PrimitiveId>, impl Sized + use<'execution>), StreamingError> {
        if self.stream_active() != expected_active
            || self.pending_count() != expected_pending
            || retain_pending > expected_pending
        {
            return Err(StreamingError::Stale);
        }
        if self.state == ExecutionState::Faulted {
            return Err(PreparationError::InvalidState(self.state).into());
        }
        let workspace = self
            .prepared
            .as_mut()
            .ok_or(PreparationError::NotPrepared)?;
        debug_assert_eq!(workspace.names.len(), expected_pending);
        let removed_count = expected_pending - retain_pending;
        workspace
            .names
            .try_reserve(movements.len().saturating_sub(removed_count))
            .map_err(|_| StreamingError::Capacity)?;

        let (identifiers, displaced) = self
            .queue
            .replace_stream_suffix(retain_pending, movements)?;
        workspace.names.truncate(retain_pending);
        workspace.names.extend(std::iter::repeat_n(
            Cow::Borrowed(StreamPrimitive::NAME),
            identifiers.len(),
        ));
        Ok((identifiers, displaced))
    }

    /**
     * Enable activation from idle or completed state. Lifecycle calls begin on the next tick.
     */
    pub fn start(&mut self) -> Result<(), ExecutionError> {
        if !matches!(self.state, ExecutionState::Idle | ExecutionState::Completed) {
            return Err(self.invalid_transition("start"));
        }
        self.state = ExecutionState::Running;
        Ok(())
    }

    /**
     * Suspend logical execution, retaining primitive state. This is an idealized software pause.
     */
    pub fn pause(&mut self) -> Result<(), ExecutionError> {
        if self.state != ExecutionState::Running {
            return Err(self.invalid_transition("pause"));
        }
        self.state = ExecutionState::Paused;
        Ok(())
    }

    /**
     * Reenable execution without reinitializing the active primitive.
     */
    pub fn resume(&mut self) -> Result<(), ExecutionError> {
        if self.state != ExecutionState::Paused {
            return Err(self.invalid_transition("resume"));
        }
        self.state = ExecutionState::Running;
        Ok(())
    }

    /**
     * Abort any paused active behavior, clear pending work and faults, and return to idle.
     * The executor retains the last committed position, time and next primitive identity.
     */
    pub fn reset(&mut self) -> Result<(), ExecutionError> {
        if self.state == ExecutionState::Running {
            return Err(self.invalid_transition("reset"));
        }
        if let Some(mut active) = self.active.take() {
            active
                .queued
                .primitive
                .abort(&ExecutionContext::for_lifecycle(
                    &self.position,
                    self.execution_time,
                    self.prepared.is_some(),
                ));
        }
        self.queue.clear_all();
        self.prepared = None;
        self.fault = None;
        self.state = ExecutionState::Idle;
        Ok(())
    }

    /**
     * Return the current execution state.
     */
    pub fn state(&self) -> ExecutionState {
        self.state
    }

    /**
     * Borrow the retained fault, if active execution failed.
     */
    pub fn fault(&self) -> Option<&MotionFault> {
        self.fault.as_deref()
    }

    /**
     * Capture the most recent validated execution state.
     */
    pub fn snapshot(&self) -> ExecutionSnapshot {
        ExecutionSnapshot {
            state: self.state,
            execution_time: self.execution_time,
            commanded_position: self.position.clone(),
            active: self.active.as_ref().map(|active| active.snapshot.clone()),
            pending_count: self.queue.len(),
        }
    }

    /**
     * Freeze queue metadata and reserve bounded storage before interpolation.
     * Enqueuing, resetting or using the allocating tick releases this workspace.
     * Repreparing or reclaiming may run application destructors.
     */
    pub fn prepare(&mut self, capacities: ExecutionCapacities) -> Result<(), PreparationError> {
        if self.state == ExecutionState::Faulted {
            return Err(PreparationError::InvalidState(self.state));
        }
        let mut names = std::collections::VecDeque::with_capacity(self.queue.len());
        for entry in self
            .active
            .iter()
            .map(|active| &active.queued)
            .chain(self.queue.entries())
        {
            if !entry.primitive.supports_prepared() {
                return Err(PreparationError::UnsupportedPrimitive(entry.identifier));
            }
        }
        names.extend(
            self.queue
                .entries()
                .map(|entry| Cow::Owned(entry.primitive.name().to_owned())),
        );
        let mut events = Vec::new();
        let mut retired = Vec::new();
        let mut positions = Vec::new();
        events
            .try_reserve_exact(capacities.events)
            .map_err(|_| PreparationError::Capacity)?;
        retired
            .try_reserve_exact(capacities.retirements)
            .map_err(|_| PreparationError::Capacity)?;
        positions
            .try_reserve_exact(capacities.events)
            .map_err(|_| PreparationError::Capacity)?;
        positions.resize(capacities.events, self.position.clone());
        let mut proposals =
            ProposalStorage::new(&self.position, capacities.proposals, capacities.velocity)?;
        if let Some(active) = self.active.as_mut() {
            proposals.prepare_active_diagnostics(&mut active.snapshot.diagnostics);
        }
        self.validation_pipeline.prepare();
        self.prepared = Some(Box::new(Workspace {
            capacities,
            names,
            events,
            positions,
            retired,
            proposals,
            fault: Some(PrimitiveError::reserve_fault()),
        }));
        Ok(())
    }

    /**
     * Drop completed and failed work outside interpolation, returning its count.
     */
    pub fn reclaim_retired(&mut self) -> usize {
        let Some(workspace) = self.prepared.as_mut() else {
            return 0;
        };
        let count = workspace.retired.len();
        workspace.retired.clear();
        count
    }

    /**
     * Advance using only reserved storage. Inspect the outcome and carry forward
     * unspent time explicitly. The next mutable operation releases these observations.
     */
    pub fn tick_prepared(
        &mut self,
        budget: Duration,
    ) -> Result<PreparedStep<'_>, PreparationError> {
        if !matches!(self.state, ExecutionState::Running | ExecutionState::Paused) {
            return Err(PreparationError::InvalidState(self.state));
        }
        self.prepared
            .as_mut()
            .ok_or(PreparationError::NotPrepared)?
            .events
            .clear();
        let (remaining, outcome) = self.advance(budget, &mut Vec::new());
        let workspace = self
            .prepared
            .as_ref()
            .ok_or(PreparationError::NotPrepared)?;
        Ok(PreparedStep {
            position: &self.position,
            active: self.active.as_ref().map(|active| &active.snapshot),
            events: &workspace.events,
            positions: &workspace.positions,
            state: self.state,
            pending: self.pending_count(),
            time: self.execution_time,
            consumed: budget - remaining,
            remaining,
            outcome,
            fault: self.fault(),
        })
    }

    /**
     * Supply logical time and capture an owned snapshot and events. This path
     * may allocate and releases any previous prepared workspace.
     */
    pub fn tick(&mut self, budget: Duration) -> Result<ExecutionStep, ExecutionError> {
        if !matches!(self.state, ExecutionState::Running | ExecutionState::Paused) {
            return Err(self.invalid_transition("tick"));
        }
        self.prepared = None;
        let mut events = Vec::new();
        let (remaining, _) = self.advance(budget, &mut events);
        let step = ExecutionStep {
            snapshot: self.snapshot(),
            events,
            consumed_time: budget - remaining,
            remaining_time: remaining,
        };
        if let Some(fault) = &self.fault {
            return Err(ExecutionError::Faulted {
                fault: fault.clone(),
                step: Box::new(step),
            });
        }
        Ok(step)
    }

    /**
     * Drive both ownership modes through the same invocation and lifecycle rules.
     */
    fn advance(
        &mut self,
        budget: Duration,
        events: &mut Vec<ExecutionEvent>,
    ) -> (Duration, PreparedOutcome) {
        let mut remaining = budget;
        let mut transitions = 0;
        let mut zero_time = 0;
        while self.state == ExecutionState::Running {
            if let Some(limit) = self.prepared.as_ref().and_then(|workspace| {
                workspace.limit(self.active.is_some(), self.queue.len(), transitions)
            }) {
                return (remaining, limit);
            }
            let mut active = match self.active.take() {
                Some(active) => active,
                None => {
                    let Some(queued) = self.queue.pop() else {
                        self.complete(events);
                        break;
                    };
                    let primitive_id = queued.identifier;
                    let execution_time = self.execution_time;
                    let name = if let Some(workspace) = &mut self.prepared {
                        workspace.events.push(PreparedEvent::PrimitiveStarted {
                            primitive_id,
                            execution_time,
                        });
                        workspace
                            .names
                            .pop_front()
                            .expect("prepared name for every pending primitive")
                    } else {
                        let name = queued.primitive.name().to_owned();
                        events.push(ExecutionEvent::PrimitiveStarted {
                            primitive_id,
                            execution_time,
                            name: name.clone(),
                        });
                        Cow::Owned(name)
                    };
                    let mut active = ActivePrimitive::new(queued, name);
                    let context = ExecutionContext::for_lifecycle(
                        &self.position,
                        self.execution_time,
                        self.prepared.is_some(),
                    );
                    if let Err(error) = active.queued.primitive.initialize(&context) {
                        self.fail(active, error, events);
                        return (remaining, PreparedOutcome::Faulted);
                    }
                    active
                }
            };
            let invocation = match active.invoke(
                &mut self.position,
                self.execution_time,
                remaining,
                &mut self.validation_pipeline,
                self.prepared
                    .as_mut()
                    .map(|workspace| &mut workspace.proposals),
            ) {
                Ok(invocation) => invocation,
                Err(error) => {
                    self.fail(active, error, events);
                    return (remaining, PreparedOutcome::Faulted);
                }
            };
            remaining -= invocation.consumed_time;
            self.execution_time = invocation.execution_time;
            if invocation.status == PrimitiveStatus::Running {
                active.snapshot.elapsed_time = invocation.elapsed_time;
                self.active = Some(active);
                break;
            }
            let primitive_id = active.queued.identifier;
            let execution_time = self.execution_time;
            if let Some(workspace) = &mut self.prepared {
                workspace.positions[workspace.events.len()].copy_coordinates_from(&self.position);
                workspace.events.push(PreparedEvent::PrimitiveCompleted {
                    primitive_id,
                    execution_time,
                });
                workspace.retired.push(active);
            } else {
                events.push(ExecutionEvent::PrimitiveCompleted {
                    primitive_id,
                    execution_time,
                    position: self.position.clone(),
                });
            }
            if self.queue.len() == 0 {
                self.complete(events);
                break;
            }
            transitions += 1;
            zero_time += usize::from(invocation.consumed_time.is_zero());
            if (self.prepared.is_none() && zero_time == MAX_ZERO_TIME_COMPLETIONS_PER_TICK)
                || (remaining.is_zero() && !budget.is_zero())
            {
                break;
            }
        }
        (remaining, PreparedOutcome::Complete)
    }

    /**
     * Publish the terminal event exactly once.
     */
    fn complete(&mut self, events: &mut Vec<ExecutionEvent>) {
        self.state = ExecutionState::Completed;
        let execution_time = self.execution_time;
        if let Some(workspace) = &mut self.prepared {
            workspace
                .events
                .push(PreparedEvent::ExecutionCompleted { execution_time });
        } else {
            events.push(ExecutionEvent::ExecutionCompleted { execution_time });
        }
    }

    /**
     * Abort against the prior command and retain the accepted prefix and cause.
     */
    fn fail(
        &mut self,
        mut active: ActivePrimitive<'execution>,
        error: PrimitiveError,
        events: &mut Vec<ExecutionEvent>,
    ) {
        let primitive_id = active.queued.identifier;
        let execution_time = self.execution_time;
        active
            .queued
            .primitive
            .abort(&ExecutionContext::for_lifecycle(
                &self.position,
                execution_time,
                self.prepared.is_some(),
            ));
        self.state = ExecutionState::Faulted;
        let reserve = if let Some(workspace) = &mut self.prepared {
            workspace.events.push(PreparedEvent::PrimitiveFaulted {
                primitive_id,
                execution_time,
            });
            workspace.retired.push(active);
            Some(&mut workspace.fault)
        } else {
            events.push(ExecutionEvent::PrimitiveFaulted {
                primitive_id,
                execution_time,
            });
            None
        };
        self.fault = Some(error.into_fault(primitive_id, execution_time, reserve));
    }

    /**
     * Name a rejected state transition without modifying the running executor.
     */
    fn invalid_transition(&self, operation: &'static str) -> ExecutionError {
        ExecutionError::InvalidTransition {
            operation,
            state: self.state,
        }
    }
}
