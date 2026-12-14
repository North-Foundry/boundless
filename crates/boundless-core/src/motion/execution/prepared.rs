use std::{borrow::Cow, collections::VecDeque, time::Duration};

use boundless_math::Scalar;
use thiserror::Error;

use super::{
    active_primitive::ActivePrimitive, execution_snapshot::ActiveSnapshot,
    proposal_storage::ProposalStorage,
};
use crate::{CommandedVelocity, ExecutionState, MotionFault, Position, PrimitiveId};

/// Explicit storage and work limits. Zero is a valid bound for any resource.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ExecutionCapacities {
    /// Lifecycle records per call, including activation and terminal events.
    pub events: usize,
    /// Ordered waypoints in one proposal, excluding the committed start.
    pub proposals: usize,
    /// Completed or failed primitives retained between reclamations.
    pub retirements: usize,
    /// Maximum primitive completions in one call, including zero-time work.
    pub transitions: usize,
    /// Request optional physical velocity observations.
    pub velocity: bool,
}

/// Configuration or lifecycle errors detected before interpolation.
#[derive(Clone, Copy, Debug, Error, PartialEq, Eq)]
pub enum PreparationError {
    #[error("primitive {0:?} does not support prepared execution")]
    UnsupportedPrimitive(PrimitiveId),
    #[error("prepare the current queue before calling tick_prepared")]
    NotPrepared,
    #[error("cannot interpolate in state {0:?}")]
    InvalidState(ExecutionState),
    #[error("execution capacity cannot be reserved")]
    Capacity,
}

/// A fault or budget stop always retains the accepted prefix of the tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PreparedOutcome {
    /// Normal return, including a paused tick or a drained queue.
    Complete,
    Faulted,
    EventCapacity,
    RetirementCapacity,
    TransitionLimit,
}

/// Compact lifecycle records. Resolve names and sources by enqueue identity.
/// Completion positions are borrowed by event index from the same step.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PreparedEvent {
    PrimitiveStarted {
        primitive_id: PrimitiveId,
        execution_time: Duration,
    },
    PrimitiveCompleted {
        primitive_id: PrimitiveId,
        execution_time: Duration,
    },
    PrimitiveFaulted {
        primitive_id: PrimitiveId,
        execution_time: Duration,
    },
    ExecutionCompleted {
        execution_time: Duration,
    },
}

/// A view of one tick. The executor cannot advance or reclaim while it is borrowed.
#[derive(Debug)]
pub struct PreparedStep<'step> {
    pub(super) position: &'step Position,
    pub(super) active: Option<&'step ActiveSnapshot>,
    pub(super) events: &'step [PreparedEvent],
    pub(super) positions: &'step [Position],
    pub(super) state: ExecutionState,
    pub(super) pending: usize,
    pub(super) time: Duration,
    pub(super) consumed: Duration,
    pub(super) remaining: Duration,
    pub(super) outcome: PreparedOutcome,
    pub(super) fault: Option<&'step MotionFault>,
}

impl PreparedStep<'_> {
    /**
     * Borrow the validated command at a completion event.
     */
    pub fn completion_position(&self, index: usize) -> Option<&Position> {
        match self.events.get(index)? {
            PreparedEvent::PrimitiveCompleted { .. } => self.positions.get(index),
            _ => None,
        }
    }
    /**
     * Borrow the last accepted position.
     */
    pub fn commanded_position(&self) -> &Position {
        self.position
    }
    /**
     * Read cumulative logical time.
     */
    pub fn execution_time(&self) -> Duration {
        self.time
    }
    /**
     * Read the lifecycle state.
     */
    pub fn state(&self) -> ExecutionState {
        self.state
    }
    /**
     * Identify active work.
     */
    pub fn active_primitive(&self) -> Option<PrimitiveId> {
        self.active.map(|active| active.identifier)
    }
    /**
     * Borrow the name captured during preparation.
     */
    pub fn active_primitive_name(&self) -> Option<&str> {
        self.active.map(|active| active.name.as_ref())
    }
    /**
     * Read active logical elapsed time.
     */
    pub fn primitive_elapsed_time(&self) -> Option<Duration> {
        self.active.map(|active| active.elapsed_time)
    }
    /**
     * Count queued successors.
     */
    pub fn pending_count(&self) -> usize {
        self.pending
    }
    /**
     * Borrow the active command velocity if reported.
     */
    pub fn commanded_velocity(&self) -> Option<&CommandedVelocity> {
        self.active?.diagnostics.commanded_velocity()
    }
    /**
     * Read normalized progress when available.
     */
    pub fn primitive_progress(&self) -> Option<Scalar> {
        self.active?.diagnostics.progress()
    }
    /**
     * Borrow ordered lifecycle events.
     */
    pub fn events(&self) -> &[PreparedEvent] {
        self.events
    }
    /**
     * Borrow the retained fault.
     */
    pub fn fault(&self) -> Option<&MotionFault> {
        self.fault
    }
    /**
     * Read time committed in this call.
     */
    pub fn consumed_time(&self) -> Duration {
        self.consumed
    }
    /**
     * Read the unspent time budget.
     */
    pub fn remaining_time(&self) -> Duration {
        self.remaining
    }
    /**
     * Distinguish normal completion from fault or resource limits.
     */
    pub fn outcome(&self) -> PreparedOutcome {
        self.outcome
    }
}

pub(super) struct Workspace<'execution> {
    pub capacities: ExecutionCapacities,
    pub names: VecDeque<Cow<'static, str>>,
    pub events: Vec<PreparedEvent>,
    pub positions: Vec<Position>,
    pub retired: Vec<ActivePrimitive<'execution>>,
    pub proposals: ProposalStorage,
    pub fault: Option<Box<MotionFault>>,
}

impl Workspace<'_> {
    /**
     * Reserve both the successful and failing outcomes before touching work.
     */
    pub fn limit(
        &self,
        active: bool,
        pending: usize,
        transitions: usize,
    ) -> Option<PreparedOutcome> {
        let empty = !active && pending == 0;
        let last = pending == usize::from(!active);
        let needed = if empty {
            1
        } else {
            1 + usize::from(!active) + usize::from(last)
        };
        if self.capacities.events - self.events.len() < needed {
            Some(PreparedOutcome::EventCapacity)
        } else if !empty && transitions == self.capacities.transitions {
            Some(PreparedOutcome::TransitionLimit)
        } else if !empty && self.retired.len() == self.capacities.retirements {
            Some(PreparedOutcome::RetirementCapacity)
        } else {
            None
        }
    }
}
