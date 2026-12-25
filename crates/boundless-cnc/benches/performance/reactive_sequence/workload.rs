//! Exercise prebound paths and the two constant-time bookkeeping operations.

use crate::{
    CycleScheduler, CycleTiming,
    cycle::reactive::{
        observation,
        sequence::{ItemStatus, ReactiveTraversalSequence, SequenceStatus, mark, rotate},
        traversal::TimedTraversalConfig,
    },
    external_control_workload::{END, initial, run, signal},
    reactive_circular_path_workload::{LIMITS, axes},
    reactive_geometric_path_workload::source,
    timed_traversal_workload,
};
use std::{collections::VecDeque, time::Duration};

/**
 * The first two probes share the single traversal fixture. The next path
 * becomes eligible on the exchange following the terminal preparation.
 */
pub fn phases() -> [usize; 3] {
    let [reactive, _, returning, home] = timed_traversal_workload::phases(false);
    [reactive, returning, home + 1]
}

/**
 * Measure the same transition at every queue size, while still preparing
 * every path independently and driving the actual cyclic worker.
 */
pub fn trial(size: usize, scheduler: impl CycleScheduler, observe: impl FnMut(CycleTiming)) {
    let sample = initial();
    let axes = axes();
    let config = TimedTraversalConfig {
        channel: 0,
        max_duration: Duration::from_secs(1),
        max_advance_velocity: 1.,
        max_retract_velocity: 0.75,
        return_velocity: 1.,
        periodic: None,
    };
    let paths = (0..size)
        .map(|_| (source(10, &axes, &sample), config))
        .collect();
    let mut status = SequenceStatus::default();
    let sequence =
        ReactiveTraversalSequence::new(paths, &mut status, |owned| owned.indices().eq([0, 1]))
            .unwrap();
    run::<true, _>(
        sequence,
        (),
        LIMITS.cycle,
        END,
        |exchange| signal(exchange, 1.),
        scheduler,
        observe,
    );
    assert_eq!(status.completed, 1);
    assert_eq!(status.active, Some(1));
    assert_eq!(status.items[1].attempts, 1);
}

pub struct Flags {
    flags: Vec<ItemStatus>,
    completed: usize,
}

impl Flags {
    /**
     * Reserve a flag per path before sampling individual writes.
     */
    pub fn new(size: usize) -> Self {
        Self {
            flags: (0..size).map(|_| ItemStatus::default()).collect(),
            completed: 0,
        }
    }

    /**
     * Measure the confirmation write and count, independent of geometry.
     */
    pub fn mark(&mut self, index: usize) -> bool {
        let flag = &mut self.flags[index].completed;
        mark(flag, &mut self.completed);
        *flag
    }
}

pub struct Queue(VecDeque<usize>);

impl Queue {
    /**
     * Populate the pending indices outside measured operations.
     */
    pub fn new(size: usize) -> Self {
        Self((0..size).collect())
    }

    /**
     * Select the next pending item under sustained timeouts.
     */
    pub fn rotate(&mut self) -> usize {
        rotate(&mut self.0)
    }
}

/**
 * Isolate sparse update and recovery when the report queue stays full.
 */
pub struct ReportRetry(observation::Publisher);

impl ReportRetry {
    /**
     * Allocate the production buffer pool before sampling.
     */
    pub fn new(size: usize) -> Self {
        Self(observation::prepare(size).0)
    }

    /**
     * Record a settled transition and restore a rejected batch. The channel
     * send itself, actor publication and caller-side cloning are excluded.
     */
    pub fn transition(&mut self, current: usize, next: usize) {
        use boundless_sdk::TraversalOutcome;
        let item = ItemStatus {
            attempts: 1,
            ..Default::default()
        };
        self.0.record(current, item);
        self.0.record(next, item);
        self.0
            .summary(Some(next), 0, Some(TraversalOutcome::TimedOut));
        let changes = self.0.take();
        self.0.restore(std::hint::black_box(changes));
    }
}
