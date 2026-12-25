//! Coalesce changes between reports. Only the actor touches the reader lock.

use boundless_sdk::{TraversalItemStatus, TraversalOutcome, TraversalSequenceStatus};
use crossbeam_channel::{Receiver, Sender, bounded};
use std::sync::{Arc, Mutex};

pub(crate) type Snapshot = Arc<Mutex<TraversalSequenceStatus>>;

pub(crate) struct Changes {
    active: Option<usize>,
    completed: usize,
    last_outcome: Option<TraversalOutcome>,
    items: Vec<(usize, TraversalItemStatus)>,
}

pub(crate) struct Publisher {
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
            active: None,
            completed: 0,
            last_outcome: None,
            items: Vec::with_capacity(count),
        })
    };
    for _ in 0..super::super::REPORT_CAPACITY + 2 {
        recycle.try_send(batch()).unwrap();
    }
    let snapshot = Arc::new(Mutex::new(TraversalSequenceStatus {
        items: vec![TraversalItemStatus::default(); count],
        ..Default::default()
    }));
    (
        Publisher {
            slots: vec![0; count],
            current: batch(),
            spare,
            recycle: recycle.clone(),
        },
        Reader { snapshot, recycle },
    )
}

impl Publisher {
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
        self.current.active = active;
        self.current.completed = completed;
        self.current.last_outcome = outcome;
    }

    /**
     * Transfer ownership with the report. The fixed pool accounts for
     * every in-flight buffer, including a report rejected by the channel.
     */
    pub(crate) fn take(&mut self) -> Box<Changes> {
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
    pub(crate) fn publish(&self, mut changes: Box<Changes>) {
        let mut status = self.snapshot.lock().unwrap_or_else(|e| e.into_inner());
        status.active = changes.active;
        status.completed = changes.completed;
        status.last_outcome = changes.last_outcome;
        for (index, item) in changes.items.drain(..) {
            status.items[index] = item;
        }
        drop(status);
        let _ = self.recycle.try_send(changes);
    }
}
