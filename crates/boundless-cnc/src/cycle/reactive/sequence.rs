//! A fixed round-robin set of prepared paths sharing one stationary origin.

use super::{
    Action, AxisOwnership, AxisOwnershipError, CycleContext, Error, Execution, MotionExecution,
    MotionOutput, MotionSource, Reactive, ReactivePath, Sample,
    control::Authority,
    path::MappedPath,
    traversal::{TimedTraversal, TimedTraversalConfig, TraversalOutcome, TraversalStatus},
};
use std::collections::VecDeque;
use std::time::Duration;

#[derive(Default, Debug)]
pub(crate) struct ItemStatus {
    pub completed: bool,
    pub attempts: u64,
    pub attempt: TraversalStatus,
}

#[derive(Default, Debug)]
pub(crate) struct SequenceStatus {
    pub active: Option<usize>,
    pub completed: usize,
    pub last_outcome: Option<TraversalOutcome>,
    pub items: Vec<ItemStatus>,
}

struct Entry<'a> {
    source: Reactive<MappedPath, TimedTraversal<'a>>,
    completed: &'a mut bool,
    attempts: &'a mut u64,
}

pub(crate) struct ReactiveTraversalSequence<'a> {
    entries: Vec<Entry<'a>>,
    pending: VecDeque<usize>,
    current: usize,
    active: &'a mut Option<usize>,
    completed: &'a mut usize,
    last_outcome: &'a mut Option<TraversalOutcome>,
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
        *status = SequenceStatus {
            items: (0..paths.len()).map(|_| ItemStatus::default()).collect(),
            ..SequenceStatus::default()
        };
        let mut entries = Vec::with_capacity(paths.len());
        for ((path, config), item) in paths.into_iter().zip(&mut status.items) {
            let mut source = path.with_timed_traversal(config, &mut item.attempt)?;
            // Settlement includes stationary slots reserved for later paths.
            source.ownership = ownership;
            entries.push(Entry {
                source,
                completed: &mut item.completed,
                attempts: &mut item.attempts,
            });
        }
        Ok(Self {
            entries,
            pending,
            current: 0,
            active: &mut status.active,
            completed: &mut status.completed,
            last_outcome: &mut status.last_outcome,
        })
    }

    /**
     * Record only accepted attempts, including the first external activation.
     */
    fn activated(&mut self) {
        *self.active = Some(self.current);
        let attempts = &mut self.entries[self.current].attempts;
        **attempts = attempts.saturating_add(1);
    }

    /**
     * Advance at most one queue position after the terminal command has
     * been exchanged and the existing feedback gate has acknowledged it.
     */
    fn confirmed(&mut self) {
        let entry = &mut self.entries[self.current];
        let composed = entry.source.composed;
        let outcome = entry.source.traversal_status().outcome;
        *self.last_outcome = outcome;
        self.current = match outcome {
            Some(TraversalOutcome::TimedOut) => rotate(&mut self.pending),
            Some(TraversalOutcome::ReachedEnd) => {
                mark(entry.completed, self.completed);
                self.pending.pop_front();
                let Some(&next) = self.pending.front() else {
                    *self.active = None;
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
        let source = &mut self.entries[self.current].source;
        if source.state == Execution::Running
            && source.input.complete()
            && let Err(code) = source.input.external(&sample.inputs)
        {
            source.fault = Some(code);
            source.state = Execution::Stopping;
        }
        source.settle(sample, count, seconds);
        if source.state == Execution::Completed && !self.pending.is_empty() {
            self.confirmed();
        }
    }
}
