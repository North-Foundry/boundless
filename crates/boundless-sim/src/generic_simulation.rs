use std::{num::NonZeroUsize, time::Duration};

use boundless_core::{
    ExecutionError, ExecutionSnapshot, ExecutionState, ExecutionStep, MotionExecutor,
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
            Self::ZeroCycleTime => None,
            Self::Execution(source) => Some(source),
        }
    }

    /**
     * Borrow the partial step retained by an interrupted executor tick.
     */
    pub fn partial_step(&self) -> Option<&ExecutionStep> {
        match self {
            Self::ZeroCycleTime => None,
            Self::Execution(source) => source.step(),
        }
    }
}

/**
 * Advance a generic executor using fixed cycle budgets and a tick-call limit.
 * If the executor yields while running, pass unused cycle time to the next tick
 * before advancing to another cycle. Observe successful and partial error steps.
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

    if matches!(
        executor.state(),
        ExecutionState::Idle | ExecutionState::Faulted
    ) {
        return match executor.tick(cycle_time) {
            Ok(step) => {
                observe(&step);
                Ok(RunOutcome {
                    snapshot: step.snapshot().clone(),
                    ticks: 1,
                    remaining_time: step.remaining_time(),
                })
            }
            Err(source) => {
                if let Some(step) = source.step() {
                    observe(step);
                }
                Err(source.into())
            }
        };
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
