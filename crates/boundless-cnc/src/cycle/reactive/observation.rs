//! Coalesce changes between reports. Only the actor touches the reader lock.

use boundless_sdk::{TraversalItemStatus, TraversalOutcome, TraversalSequenceStatus};
use crossbeam_channel::{Receiver, Sender, bounded};
use std::sync::{Arc, Mutex};

use crate::{Execution, OperationStatus};
use boundless_sdk::MotionOperation;

pub(crate) type Snapshot = Arc<Mutex<Published>>;

pub(crate) struct Published {
    pub traversal: Option<TraversalSequenceStatus>,
    pub operation: Option<OperationStatus>,
    traversal_index: Option<usize>,
}

#[derive(Clone, Copy, Default)]
struct Summary {
    operation: Option<OperationStatus>,
    // Retain the latest traversal across subsequent non-traversal operations.
    traversal: Option<(usize, usize)>,
    active: Option<usize>,
    completed: usize,
    last_outcome: Option<TraversalOutcome>,
}

pub(crate) struct Changes {
    summary: Summary,
    items: Vec<(usize, TraversalItemStatus)>,
}

pub(crate) struct Publisher {
    summary: Summary,
    slots: Vec<usize>,
    current: Box<Changes>,
    spare: Receiver<Box<Changes>>,
    recycle: Sender<Box<Changes>>,
}

pub(crate) struct Reader {
    pub snapshot: Snapshot,
    recycle: Sender<Box<Changes>>,
}

/**
 * Reserve one batch for each queued report, one for the actor, one being
 * written and one replacement. No batch can touch more than N distinct items.
 */
pub(crate) fn prepare(count: usize) -> (Publisher, Reader) {
    let (recycle, spare) = bounded(super::super::REPORT_CAPACITY + 2);
    let batch = || {
        Box::new(Changes {
            summary: Summary::default(),
            items: Vec::with_capacity(count),
        })
    };
    for _ in 0..super::super::REPORT_CAPACITY + 2 {
        recycle.try_send(batch()).unwrap();
    }
    let snapshot = Arc::new(Mutex::new(Published {
        operation: None,
        traversal_index: None,
        traversal: Some(TraversalSequenceStatus {
            items: vec![TraversalItemStatus::default(); count],
            ..Default::default()
        }),
    }));
    (
        Publisher {
            summary: Summary::default(),
            slots: vec![0; count],
            current: batch(),
            spare,
            recycle: recycle.clone(),
        },
        Reader { snapshot, recycle },
    )
}

/**
 * Only the latest traversal is observable, so the largest item count suffices.
 */
pub(crate) fn mixed(operations: &[MotionOperation]) -> Result<(Publisher, Reader), crate::Error> {
    let first = operations.first().ok_or(crate::Error::Configuration)?;
    let size = operations
        .iter()
        .filter_map(|op| match op {
            MotionOperation::Traversal { sequence, .. } => Some(sequence.items.len()),
            _ => None,
        })
        .max()
        .unwrap_or_default();
    let (publisher, reader) = prepare(size);
    {
        let mut state = reader.snapshot.lock().unwrap_or_else(|e| e.into_inner());
        state.traversal = None;
        state.operation = Some(OperationStatus {
            index: 0,
            total: operations.len(),
            kind: first.kind(),
            state: Execution::Empty,
            overall: Execution::Empty,
            fault: None,
        });
    }
    Ok((publisher, reader))
}

impl Publisher {
    /**
     * Start a new traversal generation. Item records are Copy, so discarding
     * an unpublished prior generation only resets the vector length.
     */
    pub(crate) fn select(&mut self, index: usize, count: usize) {
        self.current.items.clear();
        self.summary.traversal = Some((index, count));
        self.summary(None, 0, None);
    }

    /**
     * Attach one coherent operation snapshot to the next exchanged report.
     */
    pub(crate) fn operation(&mut self, status: OperationStatus) {
        self.summary.operation = Some(status);
    }

    /**
     * An old slot hint is valid only if it still names the same item in
     * this batch. Repeated retries overwrite one entry in constant time.
     */
    pub(crate) fn record(&mut self, index: usize, item: TraversalItemStatus) {
        let changes = &mut self.current.items;
        let slot = &mut self.slots[index];
        if let Some((id, previous)) = changes.get_mut(*slot)
            && *id == index
        {
            *previous = item;
        } else {
            *slot = changes.len();
            changes.push((index, item));
        }
    }

    /**
     * Attach the sequence summary to changes since the last accepted report.
     */
    pub(crate) fn summary(
        &mut self,
        active: Option<usize>,
        completed: usize,
        outcome: Option<TraversalOutcome>,
    ) {
        self.summary.active = active;
        self.summary.completed = completed;
        self.summary.last_outcome = outcome;
    }

    /**
     * Transfer ownership with the report. The fixed pool accounts for
     * every in-flight buffer, including a report rejected by the channel.
     */
    pub(crate) fn take(&mut self) -> Box<Changes> {
        self.current.summary = self.summary;
        let empty = self.spare.try_recv().expect("reserved report buffer");
        std::mem::replace(&mut self.current, empty)
    }

    /**
     * Keep all unpublished changes when the actor falls behind.
     */
    pub(crate) fn restore(&mut self, changes: Box<Changes>) {
        let empty = std::mem::replace(&mut self.current, changes);
        self.recycle.try_send(empty).expect("reserved recycle slot");
    }
}

impl Reader {
    /**
     * Apply each accepted delta once in exchange order, even when a newer
     * lifecycle request has overtaken the corresponding machine report.
     */
    pub(crate) fn publish(&self, mut changes: Box<Changes>, fault: Option<&'static str>) {
        let mut published = self.snapshot.lock().unwrap_or_else(|e| e.into_inner());
        let summary = changes.summary;
        published.operation = summary.operation.map(|mut status| {
            if let Some(code) = fault {
                status.overall = Execution::Faulted;
                status.state = Execution::Faulted;
                status.fault = Some(code);
            }
            status
        });
        if let Some((index, count)) = summary.traversal
            && published.traversal_index != Some(index)
        {
            published.traversal_index = Some(index);
            published.traversal = Some(TraversalSequenceStatus {
                items: vec![TraversalItemStatus::default(); count],
                ..Default::default()
            });
        }
        if let Some(status) = &mut published.traversal {
            status.active = summary.active;
            status.completed = summary.completed;
            status.last_outcome = summary.last_outcome;
            for (index, item) in changes.items.drain(..) {
                status.items[index] = item;
            }
        }
        drop(published);
        let _ = self.recycle.try_send(changes);
    }
}
