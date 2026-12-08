use thiserror::Error;

use crate::{ExecutionSnapshot, ExecutionState, ExecutionStep, MotionFault, ValidationError};

/// Configuration, API usage, or active execution failure.
#[derive(Clone, Debug, Error)]
pub enum ExecutionError {
    #[error("an initial commanded position is required")]
    MissingInitialPosition,
    #[error("initial motion configuration was rejected: {0}")]
    InvalidInitialPosition(#[source] ValidationError),
    #[error("cannot {operation} while execution is {state:?}")]
    InvalidTransition {
        operation: &'static str,
        state: ExecutionState,
    },
    #[error("executor-local primitive identifiers have been exhausted")]
    PrimitiveIdentifiersExhausted,
    #[error("execution faulted: {fault}")]
    Faulted {
        #[source]
        fault: Box<MotionFault>,
        step: Box<ExecutionStep>,
    },
}

impl ExecutionError {
    /**
     * Borrow the tick observations when this error interrupted active execution.
     */
    pub fn step(&self) -> Option<&ExecutionStep> {
        match self {
            Self::Faulted { step, .. } => Some(step),
            _ => None,
        }
    }

    /**
     * Borrow the committed snapshot at the point of an active execution failure.
     */
    pub fn snapshot(&self) -> Option<&ExecutionSnapshot> {
        self.step().map(ExecutionStep::snapshot)
    }

    /**
     * Borrow the structured diagnostic for an active execution failure.
     */
    pub fn fault(&self) -> Option<&MotionFault> {
        match self {
            Self::Faulted { fault, .. } => Some(fault),
            _ => None,
        }
    }
}
