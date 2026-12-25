//! A fixed round-robin set of prepared paths sharing one stationary origin.

use super::{
    Action, AxisOwnership, AxisOwnershipError, CycleContext, Error, Execution, MotionExecution,
    MotionOutput, MotionSource, Reactive, ReactivePath, Sample,
    control::Authority,
    observation::Publisher,
    path::MappedPath,
    traversal::{TimedTraversal, TimedTraversalConfig, TraversalConfigExt, TraversalOutcome},
};
use std::collections::VecDeque;
use std::time::Duration;

pub(crate) use boundless_sdk::{
    TraversalItemStatus as ItemStatus, TraversalSequenceStatus as SequenceStatus,
};

struct Entry {
    source: Reactive<MappedPath, TimedTraversal<'static>>,
    completed: bool,
    attempts: u64,
}

impl Entry {
    /**
     * Copy one current observation without borrowing the running tracker.
     */
    fn status(&self) -> ItemStatus {
        ItemStatus {
            completed: self.completed,
            attempts: self.attempts,
            attempt: self.source.traversal_status(),
        }
    }
}

pub(crate) struct ReactiveTraversalSequence<'a> {
    entries: Vec<Entry>,
    pending: VecDeque<usize>,
    current: usize,
    active: Option<usize>,
    completed: usize,
    last_outcome: Option<TraversalOutcome>,
    output: Option<&'a mut SequenceStatus>,
    publisher: Option<Publisher>,
}

impl Drop for ReactiveTraversalSequence<'_> {
    /**
     * Direct worker fixtures retain their final observations at teardown.
     */
    fn drop(&mut self) {
        if let Some(output) = self.output.as_deref_mut() {
            output.active = self.active;
            output.completed = self.completed;
            output.last_outcome = self.last_outcome;
            for (slot, entry) in output.items.iter_mut().zip(&self.entries) {
                *slot = entry.status();
            }
        }
    }
}

/**
 * Confirm one settled success. Only pending indices can reach this point.
 */
pub(crate) fn mark(flag: &mut bool, completed: &mut usize) {
    *flag = true;
    *completed += 1;
}

/**
 * Requeue the current pending attempt after a timeout, without growing
 * storage. Rotating a single slot also handles the last remaining path.
 */
pub(crate) fn rotate(pending: &mut VecDeque<usize>) -> usize {
    pending.rotate_left(1);
    pending[0]
}

impl<'a> ReactiveTraversalSequence<'a> {
    /**
     * Verify the full machine mapping and command batch before activation.
     * Each prepared tracker keeps its own storage and stationary unused slots.
     */
    pub(crate) fn new(
        paths: Vec<(ReactivePath, TimedTraversalConfig)>,
        status: &'a mut SequenceStatus,
        compatible: impl FnOnce(AxisOwnership) -> bool,
    ) -> Result<Self, Error> {
        let mut sequence = Self::prepare(paths, compatible)?;
        status.items = vec![ItemStatus::default(); sequence.entries.len()];
        sequence.output = Some(status);
        Ok(sequence)
    }

    /**
     * Bind owned sequence entries to the controller's observation channel.
     */
    pub(crate) fn observed(
        paths: Vec<(ReactivePath, TimedTraversalConfig)>,
        compatible: impl FnOnce(AxisOwnership) -> bool,
        publisher: Option<Publisher>,
    ) -> Result<Self, Error> {
        let mut sequence = Self::prepare(paths, compatible)?;
        sequence.publisher = publisher;
        Ok(sequence)
    }

    /**
     * Validate the entire sequence and certify its ownership union once.
     */
    fn prepare(
        paths: Vec<(ReactivePath, TimedTraversalConfig)>,
        compatible: impl FnOnce(AxisOwnership) -> bool,
    ) -> Result<Self, Error> {
        let (first, config) = paths.first().ok_or(Error::Configuration)?;
        let count = first.ownership.axis_count();
        for (path, settings) in &paths {
            path.check_binding(settings.channel)?;
            settings.scale(path.period)?;
            if path.motion.machine != first.motion.machine
                || path.period != first.period
                || path.commands[..count] != first.commands[..count]
                || settings.channel != config.channel
            {
                return Err(Error::Configuration);
            }
        }
        let slots: Vec<_> = (0..count)
            .filter(|&axis| paths.iter().any(|(path, _)| path.ownership.owns(axis)))
            .collect();
        let ownership = AxisOwnership::new(count, &slots).map_err(|_| Error::Configuration)?;
        if !compatible(ownership) {
            return Err(Error::Configuration);
        }

        let pending = (0..paths.len()).collect();
        let mut entries = Vec::with_capacity(paths.len());
        for (path, config) in paths {
            let mut source = path.with_owned_traversal(config)?;
            // Settlement includes stationary slots reserved for later paths.
            source.ownership = ownership;
            entries.push(Entry {
                source,
                completed: false,
                attempts: 0,
            });
        }
        Ok(Self {
            entries,
            pending,
            current: 0,
            active: None,
            completed: 0,
            last_outcome: None,
            output: None,
            publisher: None,
        })
    }

    /**
     * Record only accepted attempts, including the first external activation.
     */
    fn activated(&mut self) {
        self.active = Some(self.current);
        let attempts = &mut self.entries[self.current].attempts;
        *attempts = attempts.saturating_add(1);
    }

    /**
     * Advance at most one queue position after the terminal command has
     * been exchanged and the existing feedback gate has acknowledged it.
     */
    fn confirmed(&mut self) {
        let entry = &mut self.entries[self.current];
        let composed = entry.source.composed;
        let outcome = entry.source.traversal_status().outcome;
        self.last_outcome = outcome;
        self.current = match outcome {
            Some(TraversalOutcome::TimedOut) => rotate(&mut self.pending),
            Some(TraversalOutcome::ReachedEnd) => {
                mark(&mut entry.completed, &mut self.completed);
                self.pending.pop_front();
                let Some(&next) = self.pending.front() else {
                    self.active = None;
                    return;
                };
                next
            }
            None => {
                entry.source.state = Execution::Faulted;
                entry.source.fault = Some("TRAVERSAL_STATE");
                return;
            }
        };
        let next = &mut self.entries[self.current].source;
        if next.begin_sequence_attempt(composed) {
            self.activated();
        }
    }
}

impl MotionSource for ReactiveTraversalSequence<'_> {
    /**
     * All entries reserve the same certified union of machine axes.
     */
    fn axis_ownership(&self, count: usize) -> Result<AxisOwnership, AxisOwnershipError> {
        self.entries[0].source.axis_ownership(count)
    }

    /**
     * A child at home can still be waiting for feedback or a retry.
     */
    fn evaluate(&mut self, context: CycleContext<'_>) -> MotionOutput<'_> {
        if self.pending.is_empty() {
            return MotionOutput::Completed;
        }
        match self.entries[self.current].source.evaluate(context) {
            MotionOutput::Completed => MotionOutput::Pending,
            output => output,
        }
    }
}

impl MotionExecution for ReactiveTraversalSequence<'_> {
    type Start = ();

    /**
     * Only the standalone controller publishes sequence observations.
     */
    fn traversal_publisher(&mut self) -> Option<&mut Publisher> {
        self.publisher.as_mut()
    }

    /**
     * Keep the last settled child as the terminal execution state.
     */
    fn status(&self) -> (Execution, Option<&'static str>) {
        self.entries[self.current].source.status()
    }

    /**
     * Check the common origin before activating a coordinated peer.
     */
    fn validate_start(&self, start: &(), sample: &Sample) -> Result<(), &'static str> {
        self.entries[self.current]
            .source
            .validate_start(start, sample)
    }

    /**
     * Limit feedback settlement to the union, excluding independent axes.
     */
    fn start_composed(&mut self, start: (), sample: &Sample) {
        self.entries[0].source.composed = true;
        self.apply(Action::Start(start), sample);
    }

    /**
     * Forward lifecycle actions without rebuilding the pending order.
     */
    fn apply(&mut self, action: Action<()>, sample: &Sample) {
        let source = &mut self.entries[self.current].source;
        let idle = source.state == Execution::Empty;
        source.apply(action, sample);
        if idle && source.state == Execution::Running {
            self.activated();
        }
    }

    /**
     * Preserve the existing command commit and terminal fault policy.
     */
    fn prepare(&mut self, sample: &mut Sample, count: usize, period: Duration) {
        self.entries[self.current]
            .source
            .prepare(sample, count, period);
    }

    /**
     * The worker calls this once per exchange before handling new actions.
     */
    fn settle(&mut self, sample: &Sample, count: usize, seconds: f64) {
        let mut publisher = self.publisher.take();
        self.settle_observed(sample, count, seconds, publisher.as_mut());
        self.publisher = publisher;
    }
}

impl ReactiveTraversalSequence<'_> {
    /**
     * A mixed program lends its report buffer to the active traversal only.
     */
    pub(crate) fn settle_observed(
        &mut self,
        sample: &Sample,
        count: usize,
        seconds: f64,
        publisher: Option<&mut Publisher>,
    ) {
        let source = &mut self.entries[self.current].source;
        if source.state == Execution::Running
            && source.input.complete()
            && let Err(code) = source.input.external(&sample.inputs)
        {
            source.fault = Some(code);
            source.state = Execution::Stopping;
        }
        let previous = self.current;
        source.settle(sample, count, seconds);
        if source.state == Execution::Completed && !self.pending.is_empty() {
            self.confirmed();
        }
        if let Some(publisher) = publisher {
            publisher.record(previous, self.entries[previous].status());
            if previous != self.current {
                publisher.record(self.current, self.entries[self.current].status());
            }
            publisher.summary(self.active, self.completed, self.last_outcome);
        }
    }
}
