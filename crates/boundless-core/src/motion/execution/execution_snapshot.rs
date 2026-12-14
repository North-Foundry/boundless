use std::{borrow::Cow, time::Duration};

use boundless_math::Scalar;

use crate::{CommandedVelocity, ExecutionState, MotionDiagnostics, Position, PrimitiveId};

/// Immutable view of committed execution state.
#[derive(Clone, Debug, PartialEq)]
pub struct ExecutionSnapshot {
    pub(super) execution_time: Duration,
    pub(super) state: ExecutionState,
    pub(super) commanded_position: Position,
    pub(super) active: Option<ActiveSnapshot>,
    pub(super) pending_count: usize,
}

#[derive(Clone, Debug, PartialEq)]
pub(super) struct ActiveSnapshot {
    pub(super) identifier: PrimitiveId,
    pub(super) name: Cow<'static, str>,
    pub(super) elapsed_time: Duration,
    pub(super) diagnostics: MotionDiagnostics,
}

impl ExecutionSnapshot {
    /**
     * Return the logical time committed by the executor.
     */
    pub fn execution_time(&self) -> Duration {
        self.execution_time
    }

    /**
     * Return the current lifecycle state.
     */
    pub fn state(&self) -> ExecutionState {
        self.state
    }

    /**
     * Borrow the last validated commanded position.
     */
    pub fn commanded_position(&self) -> &Position {
        &self.commanded_position
    }

    /**
     * Return the active primitive identity, when one has been activated.
     */
    pub fn active_primitive(&self) -> Option<PrimitiveId> {
        self.active.as_ref().map(|active| active.identifier)
    }

    /**
     * Return the name captured on activation, if a primitive is active.
     */
    pub fn active_primitive_name(&self) -> Option<&str> {
        self.active.as_ref().map(|active| active.name.as_ref())
    }

    /**
     * Return the active primitive's elapsed logical time.
     */
    pub fn primitive_elapsed_time(&self) -> Option<Duration> {
        self.active.as_ref().map(|active| active.elapsed_time)
    }

    /**
     * Return the number of pending primitives, excluding the active one.
     */
    pub fn pending_count(&self) -> usize {
        self.pending_count
    }

    /**
     * Borrow commanded velocities when the active primitive supplied them.
     */
    pub fn commanded_velocity(&self) -> Option<&CommandedVelocity> {
        self.active.as_ref()?.diagnostics.commanded_velocity()
    }

    /**
     * Return progress when the active primitive supplied it.
     */
    pub fn primitive_progress(&self) -> Option<Scalar> {
        self.active.as_ref()?.diagnostics.progress()
    }
}
