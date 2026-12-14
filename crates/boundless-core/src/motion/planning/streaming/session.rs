use std::{collections::VecDeque, time::Duration};

use boundless_math::Scalar;

use super::{
    publication::{Candidate, Published},
    *,
};
use crate::{
    AxisKinematicLimits, AxisUnit, ExecutionError, ExecutionState, LookAheadStrategy, MotionBlock,
    MotionExecutor, MotionLaw, MotionPlanner, PlanningError, PlanningSegment, PreparationError,
    PreparedStep, PrimitiveId, TimedMovement,
};

/// An exclusive planning session around an existing executor. Push resolved
/// affine blocks, call service outside interpolation, then supply time through
/// tick_prepared. The planner, metric, limits and law must remain immutable
/// throughout the session, including any extension-owned interior state.
pub struct StreamingPlanner<'a> {
    pub(super) executor: MotionExecutor<'a>,
    pub(super) planner: &'a MotionPlanner,
    pub(super) limits: &'a AxisKinematicLimits,
    pub(super) law: &'a dyn MotionLaw,
    pub(super) strategy: &'a dyn LookAheadStrategy,
    pub(super) policy: &'a dyn StreamingPolicy,
    pub(super) config: StreamingConfig,
    pub(super) incremental: Option<Box<dyn IncrementalLookAhead + 'a>>,
    pub(super) input: StreamInput,
    pub(super) stats: StreamingStats,
    pub(super) unit: Option<AxisUnit>,
    pub(super) next: u64,
    pub(super) blocks: VecDeque<MotionBlock>,
    // Numeric rings start at the first mutable segment, after committed.
    pub(super) segments: VecDeque<PlanningSegment>,
    pub(super) caps: VecDeque<Scalar>,
    pub(super) speeds: VecDeque<Scalar>,
    pub(super) tail_cap: Scalar,
    pub(super) additional_seconds: Scalar,
    pub(super) retained: usize,
    pub(super) removed: usize,
    pub(super) certified: usize,
    pub(super) published_certified: usize,
    pub(super) committed: usize,
    pub(super) dirty: usize,
    pub(super) published: VecDeque<Published>,
    pub(super) previous: Option<(MotionBlock, Scalar)>,
    pub(super) candidate: Option<Candidate>,
    pub(super) stale: bool,
}

/**
 * Reserve a checked logical ring before admitting the first block.
 */
fn ring<T>(capacity: usize) -> Result<VecDeque<T>, StreamingError> {
    let mut ring = VecDeque::new();
    ring.try_reserve_exact(capacity)
        .map_err(|_| StreamingError::Capacity)?;
    Ok(ring)
}

impl<'a> StreamingPlanner<'a> {
    /**
     * Take exclusive ownership of an empty idle executor, including its
     * validators. Prepare once and keep queue mutation private to publication.
     */
    pub fn new(
        mut executor: MotionExecutor<'a>,
        planner: &'a MotionPlanner,
        limits: &'a AxisKinematicLimits,
        law: &'a dyn MotionLaw,
        strategy: &'a dyn LookAheadStrategy,
        policy: &'a dyn StreamingPolicy,
        config: StreamingConfig,
    ) -> Result<Self, StreamingError> {
        if executor.state() != ExecutionState::Idle
            || executor.pending_count() != 0
            || !executor
                .stream_position()
                .axis_space()
                .is_compatible(limits.axis_space())
        {
            return Err(StreamingError::InvalidExecutor);
        }
        // Unlike a standalone executor this session keeps a fixed workspace.
        // It must be possible to activate and finish even the last entry.
        if config.execution.events < 3
            || config.execution.proposals == 0
            || config.execution.retirements == 0
            || config.execution.transitions == 0
        {
            return Err(StreamingError::Capacity);
        }
        let count = config.capacity;
        let boundaries = count
            .checked_add(1)
            .filter(|_| count != 0)
            .ok_or(StreamingError::Capacity)?;
        let mut caps = ring(boundaries)?;
        caps.push_back(0.0);
        let mut speeds = ring(boundaries)?;
        speeds.push_back(0.0);
        let mut incremental = strategy.incremental(law);
        if let Some(state) = &mut incremental {
            state.prepare(count)?;
        }
        executor.prepare(config.execution)?;
        Ok(Self {
            planner,
            limits,
            law,
            strategy,
            policy,
            config,
            executor,
            incremental,
            input: StreamInput::Open,
            stats: StreamingStats::default(),
            unit: None,
            next: 0,
            blocks: ring(count)?,
            segments: ring(count)?,
            caps,
            speeds,
            tail_cap: 0.0,
            additional_seconds: 0.0,
            retained: 0,
            removed: 0,
            certified: 0,
            published_certified: 0,
            committed: 0,
            dirty: 0,
            published: ring(count)?,
            previous: None,
            candidate: None,
            stale: false,
        })
    }

    /**
     * Accept one connected block, measuring and projecting only that block.
     * Propagation and fitting are deferred until update or service. Full
     * applies backpressure without consuming a source identifier.
     */
    pub fn push(&mut self, block: MotionBlock) -> Result<u64, StreamingError> {
        if matches!(
            self.input,
            StreamInput::Finished | StreamInput::Synchronizing
        ) {
            return Err(StreamingError::InputClosed);
        }
        if self.remaining_capacity() == 0 {
            return Err(StreamingError::Full);
        }
        self.check_state()?;
        let source = self.next;
        let next = source.checked_add(1).ok_or(StreamingError::Exhausted)?;
        let index = self.len();
        if block.geometry().linear().is_none() {
            return Err(PlanningError::UnsupportedGeometry.into());
        }
        let previous = self.blocks.back().zip(self.segments.back());
        if previous.is_none() {
            let at = self.blocks.back().map_or_else(
                || self.executor.stream_position(),
                |left| left.geometry().endpoints().1,
            );
            if block.geometry().endpoints().0 != at {
                return Err(PlanningError::Disconnected { index }.into());
            }
        }
        let (segment, speed, condition) =
            self.planner
                .prepare_segment(&block, self.limits, index, previous)?;
        if self
            .unit
            .get_or_insert_with(|| segment.path_length().unit().clone())
            != segment.path_length().unit()
        {
            return Err(PlanningError::IncompatibleUnits { index }.into());
        }
        if !self.segments.is_empty() {
            *self.caps.back_mut().expect("terminal") = condition.cap(self.tail_cap, speed);
            self.stats.junction_evaluations += 1;
        }
        self.tail_cap = if block.requires_stop() { 0.0 } else { speed };
        self.additional_seconds += segment.length() / speed;
        self.blocks.push_back(block);
        self.segments.push_back(segment);
        self.caps.push_back(0.0);
        self.next = next;
        self.input = StreamInput::Open;
        self.stale = true;
        self.stats.prepared_segments += 1;
        Ok(source)
    }

    /**
     * Advance only the prepared executor. Invalidate outstanding candidates
     * without dropping their storage or editing planning rings in this cycle.
     */
    pub fn tick_prepared(
        &mut self,
        budget: Duration,
    ) -> Result<PreparedStep<'_>, PreparationError> {
        self.stale = true;
        self.executor.tick_prepared(budget)
    }

    /**
     * Pause the logical executor clock without changing published motion.
     */
    pub fn pause(&mut self) -> Result<(), ExecutionError> {
        self.executor.pause()
    }

    /**
     * Continue the same active movement after a logical pause.
     */
    pub fn resume(&mut self) -> Result<(), ExecutionError> {
        self.executor.resume()
    }

    /**
     * Read the underlying executor lifecycle independently of input availability.
     */
    pub fn state(&self) -> ExecutionState {
        self.executor.state()
    }

    /**
     * Outstanding blocks, including completed entries until reclamation.
     */
    pub fn len(&self) -> usize {
        self.blocks.len()
    }

    /**
     * Whether the current window has drained and been reclaimed.
     */
    pub fn is_empty(&self) -> bool {
        self.blocks.is_empty()
    }

    /**
     * Number of additional pushes available without reclamation.
     */
    pub fn remaining_capacity(&self) -> usize {
        self.config.capacity - self.len()
    }

    /**
     * Number of fully validated movements including unreclaimed entries.
     */
    pub fn published(&self) -> usize {
        self.published.len()
    }

    /**
     * Number of frozen slots at the last service or reclamation. After a
     * successful update this is the source offset of `velocities()[0]`.
     */
    pub fn committed(&self) -> usize {
        self.committed
    }

    /**
     * Borrow the executable movement for one outstanding source.
     */
    pub fn movement(&self, index: usize) -> Option<&TimedMovement> {
        self.published.get(index).map(|p| p.fit.movement.as_ref())
    }

    /**
     * Resolve an outstanding movement to its current executor identity.
     */
    pub fn primitive_id(&self, index: usize) -> Option<PrimitiveId> {
        self.published.get(index).map(|p| p.id)
    }

    /**
     * Stable source sequence number, independent of queue replacement.
     */
    pub fn source_id(&self, index: usize) -> Option<u64> {
        (index < self.len()).then(|| self.next - (self.len() - index) as u64)
    }

    /**
     * Read cumulative planner work outside the interpolation cycle.
     */
    pub fn stats(&self) -> StreamingStats {
        self.stats
    }

    /**
     * Read the source lifecycle. A completed executor may still accept motion.
     */
    pub fn input_state(&self) -> StreamInput {
        self.input
    }

    /**
     * Indicate temporary absence of input. Service may publish all known work.
     */
    pub fn starve(&mut self) -> Result<(), StreamingError> {
        self.signal(StreamInput::Starved)
    }

    /**
     * Require a drain to rest before accepting further motion.
     */
    pub fn synchronize(&mut self) -> Result<(), StreamingError> {
        self.signal(StreamInput::Synchronizing)
    }

    /**
     * Close the stream permanently. Call service to flush pending work.
     */
    pub fn finish(&mut self) -> Result<(), StreamingError> {
        self.signal(StreamInput::Finished)
    }

    /**
     * Preserve terminal and synchronization barriers until explicitly released.
     */
    fn signal(&mut self, state: StreamInput) -> Result<(), StreamingError> {
        if matches!(
            self.input,
            StreamInput::Finished | StreamInput::Synchronizing
        ) {
            return Err(StreamingError::InputClosed);
        }
        self.input = state;
        self.stale = true;
        Ok(())
    }

    /**
     * Resume after starvation or a completed synchronization stop.
     */
    pub fn resume_input(&mut self) -> Result<(), StreamingError> {
        self.reclaim();
        if self.input == StreamInput::Finished
            || (self.input == StreamInput::Synchronizing && !self.is_empty())
        {
            return Err(StreamingError::InputClosed);
        }
        self.input = StreamInput::Open;
        self.stale = true;
        Ok(())
    }

    /**
     * Completion requires permanent end of input and a successful drain.
     */
    pub fn is_complete(&self) -> bool {
        self.input == StreamInput::Finished
            && self.is_empty()
            && self.state() != ExecutionState::Faulted
    }
}
