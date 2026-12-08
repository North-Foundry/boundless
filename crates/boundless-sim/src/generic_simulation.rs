use std::{num::NonZeroUsize, time::Duration};

use boundless_core::{
    ExecutionError, ExecutionSnapshot, ExecutionState, ExecutionStep, MotionExecutor, MotionFault,
};
use thiserror::Error;

/// A bounded executor run stopped at completion or after its tick allowance.
#[derive(Clone, Debug, PartialEq)]
pub struct RunOutcome {
    snapshot: ExecutionSnapshot,
    ticks: usize,
    remaining_time: Duration,
}

impl RunOutcome {
    /**
     * Borrow the last committed executor state.
     */
    pub fn snapshot(&self) -> &ExecutionSnapshot {
        &self.snapshot
    }

    /**
     * Return the number of executor tick calls made by this run.
     */
    pub fn ticks(&self) -> usize {
        self.ticks
    }

    /**
     * Return time left in the current cycle when the executor stopped early.
     */
    pub fn remaining_time(&self) -> Duration {
        self.remaining_time
    }

    /**
     * Return whether the executor drained its queue.
     */
    pub fn is_complete(&self) -> bool {
        self.snapshot.state() == ExecutionState::Completed
    }
}

/// A rejected generic simulation run, retaining executor faults and observations.
#[derive(Clone, Debug, Error)]
pub enum GenericSimulationError {
    /// The requested simulation cycle must be positive.
    #[error("simulation cycle time must be positive")]
    ZeroCycleTime,
    /// An idle executor must be started by the caller.
    #[error("generic simulation requires an explicitly started executor")]
    NotStarted,
    /// The executor was already faulted when this run was requested.
    #[error("executor already faulted: {0}")]
    RetainedFault(#[source] Box<MotionFault>),
    /// The core executor rejected a tick and retains any committed partial step.
    #[error(transparent)]
    Execution(#[from] ExecutionError),
}

impl GenericSimulationError {
    /**
     * Borrow the typed core executor error.
     */
    pub fn execution_error(&self) -> Option<&ExecutionError> {
        match self {
            Self::Execution(source) => Some(source),
            _ => None,
        }
    }

    /**
     * Borrow the partial step retained by an interrupted executor tick.
     */
    pub fn partial_step(&self) -> Option<&ExecutionStep> {
        self.execution_error().and_then(ExecutionError::step)
    }

    /**
     * Borrow the fault retained at entry or reported by the failed tick.
     */
    pub fn fault(&self) -> Option<&MotionFault> {
        match self {
            Self::RetainedFault(fault) => Some(fault),
            _ => self.execution_error().and_then(ExecutionError::fault),
        }
    }
}

/**
 * Advance a generic executor using fixed cycle budgets and a tick-call limit.
 * If the executor yields while running, pass unused cycle time to the next tick
 * before advancing to another cycle. Observe successful and partial error steps.
 * The caller starts the executor explicitly. A paused or completed executor makes
 * no tick calls. An earlier fault is returned without creating a new step.
 */
pub fn drive_executor(
    executor: &mut MotionExecutor<'_>,
    cycle_time: Duration,
    max_ticks: NonZeroUsize,
    mut observe: impl FnMut(&ExecutionStep),
) -> Result<RunOutcome, GenericSimulationError> {
    if cycle_time.is_zero() {
        return Err(GenericSimulationError::ZeroCycleTime);
    }

    if let Some(fault) = executor.fault() {
        return Err(GenericSimulationError::RetainedFault(Box::new(
            fault.clone(),
        )));
    }
    if executor.state() == ExecutionState::Idle {
        return Err(GenericSimulationError::NotStarted);
    }

    let mut ticks = 0;
    let mut remaining_time = Duration::ZERO;
    while ticks < max_ticks.get() && executor.state() == ExecutionState::Running {
        let budget = if remaining_time.is_zero() {
            cycle_time
        } else {
            remaining_time
        };
        let step = match executor.tick(budget) {
            Ok(step) => step,
            Err(source) => {
                if let Some(step) = source.step() {
                    observe(step);
                }
                return Err(source.into());
            }
        };
        ticks += 1;
        remaining_time = step.remaining_time();
        observe(&step);
    }

    Ok(RunOutcome {
        snapshot: executor.snapshot(),
        ticks,
        remaining_time,
    })
}
