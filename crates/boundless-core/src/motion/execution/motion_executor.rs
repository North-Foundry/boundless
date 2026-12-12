use std::time::Duration;

use crate::{
    ExecutionContext, ExecutionError, ExecutionEvent, ExecutionSnapshot, ExecutionState,
    ExecutionStep, MotionExecutorBuilder, MotionFault, MotionPrimitive, Position, PrimitiveError,
    PrimitiveId, PrimitiveStatus, ValidationPipeline,
};

use super::{active_primitive::ActivePrimitive, primitive_queue::PrimitiveQueue};

const MAX_ZERO_TIME_COMPLETIONS_PER_TICK: usize = 1024;

/// A deterministic FIFO executor driven by explicit logical time budgets.
pub struct MotionExecutor<'execution> {
    queue: PrimitiveQueue<'execution>,
    active: Option<ActivePrimitive<'execution>>,
    position: Position,
    execution_time: Duration,
    validation_pipeline: ValidationPipeline<'execution>,
    state: ExecutionState,
    fault: Option<MotionFault>,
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
        self.queue.push(primitive)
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
        self.queue.push_group(
            primitives
                .into_iter()
                .map(|primitive| Box::new(primitive) as Box<dyn MotionPrimitive + 'execution>)
                .collect(),
        )
    }

    /**
     * Discard waiting behaviors, retaining any queued continuation of a started group.
     */
    pub fn clear_pending(&mut self) {
        self.queue.clear_pending();
    }

    /**
     * Return the number of primitives awaiting activation.
     */
    pub fn pending_count(&self) -> usize {
        self.queue.len()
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
                .abort(&ExecutionContext::new(&self.position, self.execution_time));
        }
        self.queue.clear_all();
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
        self.fault.as_ref()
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
     * Supply a time budget. A paused tick leaves all time unused. A running tick
     * crosses primitive boundaries when it has time left. An explicitly zero-budget
     * tick can drive stationary zero-time completions. A tick yields after 1,024
     * zero-time completions, reporting any unused time for the caller to carry forward.
     */
    pub fn tick(&mut self, budget: Duration) -> Result<ExecutionStep, ExecutionError> {
        let mut events = Vec::new();
        let mut remaining = budget;
        if self.state == ExecutionState::Paused {
            return Ok(self.step(events, budget, remaining));
        }
        if self.state != ExecutionState::Running {
            return Err(self.invalid_transition("tick"));
        }

        let mut zero_time_completions = 0;
        loop {
            let mut active = match self.active.take() {
                Some(active) => active,
                None => {
                    let Some(queued) = self.queue.pop() else {
                        self.complete(&mut events);
                        break;
                    };
                    let mut active = ActivePrimitive::new(queued);
                    events.push(ExecutionEvent::PrimitiveStarted {
                        primitive_id: active.queued.identifier,
                        name: active.snapshot.name.clone(),
                        execution_time: self.execution_time,
                    });
                    let context = ExecutionContext::new(&self.position, self.execution_time);
                    if let Err(error) = active.queued.primitive.initialize(&context) {
                        return Err(self.fail(active, error, events, budget, remaining));
                    }
                    active
                }
            };
            let invocation = match active.invoke(
                &self.position,
                self.execution_time,
                remaining,
                &self.validation_pipeline,
            ) {
                Ok(invocation) => invocation,
                Err(error) => return Err(self.fail(active, error, events, budget, remaining)),
            };
            remaining -= invocation.consumed_time;
            self.execution_time = invocation.execution_time;
            self.position = invocation.position;

            if invocation.status == PrimitiveStatus::Running {
                active.snapshot.elapsed_time = invocation.elapsed_time;
                active.snapshot.diagnostics = invocation.diagnostics;
                self.active = Some(active);
                break;
            }

            events.push(ExecutionEvent::PrimitiveCompleted {
                primitive_id: active.queued.identifier,
                execution_time: self.execution_time,
                position: self.position.clone(),
            });
            if self.queue.len() == 0 {
                self.complete(&mut events);
                break;
            }
            zero_time_completions += usize::from(invocation.consumed_time.is_zero());
            if zero_time_completions == MAX_ZERO_TIME_COMPLETIONS_PER_TICK
                || (remaining.is_zero() && !budget.is_zero())
            {
                break;
            }
        }
        Ok(self.step(events, budget, remaining))
    }

    /**
     * Build an immutable view with exact consumed and remaining budget.
     */
    fn step(
        &self,
        events: Vec<ExecutionEvent>,
        budget: Duration,
        remaining: Duration,
    ) -> ExecutionStep {
        ExecutionStep {
            snapshot: self.snapshot(),
            events,
            consumed_time: budget - remaining,
            remaining_time: remaining,
        }
    }

    /**
     * Publish an execution-completion event after the queue has drained.
     */
    fn complete(&mut self, events: &mut Vec<ExecutionEvent>) {
        self.state = ExecutionState::Completed;
        events.push(ExecutionEvent::ExecutionCompleted {
            execution_time: self.execution_time,
        });
    }

    /**
     * Discard the failed primitive and retain its diagnostic and any earlier committed events.
     */
    fn fail(
        &mut self,
        mut active: ActivePrimitive<'execution>,
        error: PrimitiveError,
        mut events: Vec<ExecutionEvent>,
        budget: Duration,
        remaining: Duration,
    ) -> ExecutionError {
        let primitive_id = active.queued.identifier;
        active
            .queued
            .primitive
            .abort(&ExecutionContext::new(&self.position, self.execution_time));
        let fault = error.into_fault(primitive_id, self.execution_time);
        self.state = ExecutionState::Faulted;
        self.fault = Some(fault.clone());
        events.push(ExecutionEvent::PrimitiveFaulted {
            primitive_id,
            execution_time: self.execution_time,
        });
        ExecutionError::Faulted {
            fault: Box::new(fault),
            step: Box::new(self.step(events, budget, remaining)),
        }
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
