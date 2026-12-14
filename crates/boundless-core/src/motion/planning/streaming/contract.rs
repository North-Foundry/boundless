use std::{collections::VecDeque, time::Duration};

use boundless_math::Scalar;
use thiserror::Error;

use crate::{
    ExecutionCapacities, ExecutionError, MotionLaw, PlanningError, PlanningSegment,
    PreparationError,
};

/// Hard limit on outstanding source blocks, including the executing prefix.
#[derive(Clone, Copy, Debug)]
pub struct StreamingConfig {
    pub capacity: usize,
    pub execution: ExecutionCapacities,
    /// Request proofs of independence from future blocks where supported.
    pub certification: bool,
}

/// Input availability is independent of executor queue completion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StreamInput {
    Open,
    /// No more input available right now. A push reopens the source.
    Starved,
    /// Drain to rest and require an explicit resume before accepting input.
    Synchronizing,
    /// Permanent end of program.
    Finished,
}

/// Operational observations supplied to the publication policy.
#[derive(Clone, Copy, Debug)]
pub struct WindowStatus {
    pub capacity: usize,
    pub buffered: usize,
    pub unpublished: usize,
    /// Number of frozen movements at the head of the buffer.
    pub committed: usize,
    /// Proven prefix of the mutable window, excluding the frozen head.
    pub certified_prefix: usize,
    /// Exact time left on the existing, fully generated continuation.
    pub remaining: Duration,
    /// Sum of distance divided by local speed cap for the new blocks.
    /// Used for scheduling only. Never used to assert feasibility.
    pub additional_seconds: Scalar,
    pub input: StreamInput,
}

/// A policy selects when to fit a continuation and how far to freeze it.
/// An exhausted window without executable work, starvation and barriers always allow publication.
pub trait StreamingPolicy {
    /**
     * Request publication for the current horizon.
     */
    fn publish(&self, status: WindowStatus) -> bool;

    /**
     * Freeze whole movements covering this much executable time. Active
     * motion is always frozen, even when the requested horizon is zero.
     */
    fn commit_horizon(&self, _status: WindowStatus) -> Duration {
        Duration::ZERO
    }
}

/// Cumulative work counters. No per-program history is retained.
#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub struct StreamingStats {
    pub prepared_segments: u64,
    pub junction_evaluations: u64,
    pub reachability_calls: u64,
    pub propagation_visits: u64,
    pub generated_profiles: u64,
    pub reused_profiles: u64,
    /// Newly certified segments in the sequence of serviced windows.
    pub certified_segments: u64,
    pub conservative_commitments: u64,
    pub publications: u64,
}

/// Checked ingestion, planning and transaction failures.
#[derive(Debug, Error)]
pub enum StreamingError {
    #[error("the outstanding block limit has been reached")]
    Full,
    #[error("input is closed or a synchronization boundary has not drained")]
    InputClosed,
    #[error("stream storage or execution capacity is unavailable")]
    Capacity,
    #[error("the staged continuation is absent or stale")]
    Stale,
    #[error("streaming requires an empty idle executor in the configured axis space")]
    InvalidExecutor,
    #[error("stream identifier space exhausted")]
    Exhausted,
    #[error(transparent)]
    Planning(#[from] PlanningError),
    #[error(transparent)]
    Preparation(#[from] PreparationError),
    #[error(transparent)]
    Execution(#[from] ExecutionError),
}

/// Logical ring indices always start at the first mutable segment.
/// The retained prefix is unchanged except for its two outer boundary caps.
pub struct LookAheadWindow<'window> {
    pub segments: &'window VecDeque<PlanningSegment>,
    /// Both endpoint caps are required velocities. The last is zero.
    pub caps: &'window VecDeque<Scalar>,
    /// Number discarded from the last successful selection.
    pub removed: usize,
    /// Number of previously selected segments still present. Zero requests
    /// a reset, including on retry after a failed update.
    pub retained: usize,
    pub certification: bool,
    /// A mandatory stop at the current tail also constrains every extension.
    pub terminal_stop: bool,
}

/// Per-session state for a strategy supporting incremental selection.
pub trait IncrementalLookAhead {
    /**
     * Reserve persistent numeric storage before admission. Stateless
     * strategies need no reservation.
     */
    fn prepare(&mut self, _capacity: usize) -> Result<(), StreamingError> {
        Ok(())
    }

    /**
     * Select exactly the same speeds as finite planning. Set every new
     * boundary and any changed retained values through the checked output.
     * Return the number of segments proven independent of every admissible
     * append, or zero without a proof. A failed call forces a fresh selection.
     */
    fn update(
        &mut self,
        window: LookAheadWindow<'_>,
        law: &dyn MotionLaw,
        output: &mut BoundarySelection<'_>,
    ) -> Result<usize, PlanningError>;
}

/// Checked writes avoid a full output scan on small incremental changes.
pub struct BoundarySelection<'window> {
    pub(super) caps: &'window VecDeque<Scalar>,
    pub(super) speeds: &'window mut VecDeque<Scalar>,
    pub(super) dirty: &'window mut usize,
    pub(super) stats: &'window mut StreamingStats,
}

impl BoundarySelection<'_> {
    /**
     * Read a retained or already assigned speed. New slots start at NaN.
     */
    pub fn speeds(&self) -> &VecDeque<Scalar> {
        self.speeds
    }

    /**
     * Assign a physical boundary speed and invalidate both adjacent fits
     * on any change to the represented value.
     */
    pub fn set(&mut self, index: usize, speed: Scalar) -> Result<(), PlanningError> {
        if !self
            .caps
            .get(index)
            .is_some_and(|cap| (0.0..=*cap).contains(&speed))
        {
            return Err(PlanningError::InvalidBoundary { index });
        }
        if self.speeds[index].to_bits() != speed.to_bits() {
            *self.dirty = (*self.dirty).min(index.saturating_sub(1));
            self.speeds[index] = speed;
        }
        Ok(())
    }

    /**
     * Report actual directional work, independently of profile generation.
     */
    pub fn record_work(&mut self, visits: u64, calls: u64) {
        self.stats.propagation_visits = self.stats.propagation_visits.saturating_add(visits);
        self.stats.reachability_calls = self.stats.reachability_calls.saturating_add(calls);
    }
}
