//! Bounded scalar handoff from registry commits to one cyclic consumer.

use super::*;

#[cfg(test)]
mod tests;
use std::sync::atomic::{AtomicU64, Ordering};

// The largest write ID is reserved for permanent closure of a handoff.
const CLOSED: u64 = u64::MAX;

#[derive(Debug)]
struct Slot {
    initial: (u64, u64),
    bits: AtomicU64,
    version: AtomicU64,
}

/// Shared storage has one slot per registration and an index for each destination.
#[derive(Debug)]
pub(super) struct Handoff {
    registry_id: u64,
    start: u64,
    registrations: HashMap<u64, usize>,
    destinations: Box<[usize]>,
    slots: Box<[Slot]>,
    published: AtomicU64,
    confirmed: AtomicU64,
}

impl Handoff {
    /** Identify the registry associated with this receipt. */
    pub(super) fn registry_id(&self) -> u64 {
        self.registry_id
    }

    /** Resolve a destination index, including fan-out. */
    fn slot(&self, index: usize) -> &Slot {
        &self.slots[self.destinations[index]]
    }

    /**
     * Stage all validated mapped scalars and attempt atomic admission. If
     * closure wins, the tentative slot versions exceed the last published
     * cutoff and cannot be confirmed by the permanently closed reader.
     */
    pub(super) fn publish_batch(&self, staged: &[Staged], version: u64) -> Result<(), Error> {
        let mut mapped = false;
        for update in staged {
            let Some(&index) = self.registrations.get(&update.registration_id) else {
                continue;
            };
            if version == CLOSED {
                return Err(Error::OutputClosed);
            }
            let slot = &self.slots[index];
            let bits = scalar_bits(&*update.publication).expect("validated mapped scalar");
            slot.bits.store(bits, Ordering::Relaxed);
            slot.version.store(version, Ordering::Relaxed);
            mapped = true;
        }
        if mapped {
            self.publish(version)?;
        }
        Ok(())
    }

    /** Determine closure using the same atomic that admits mapped transactions. */
    fn closed(&self) -> bool {
        self.published.load(Ordering::Acquire) == CLOSED
    }

    /**
     * Publish all pending slots with a single release CAS under the write lock.
     * A concurrent close either wins before the release (rejecting the batch)
     * or follows admission (cancelling any still unconfirmed delivery).
     */
    fn publish(&self, version: u64) -> Result<(), Error> {
        let previous = self.published.load(Ordering::Relaxed);
        if previous == CLOSED {
            return Err(Error::OutputClosed);
        }
        #[cfg(test)]
        tests::run_hook(tests::Point::BeforePublish);
        // Preserve the timestamp before release. A concurrent close can still
        // reject this attempted version at the CAS.
        #[cfg(feature = "process-timing")]
        if let Some(record) = crate::OUTPUT_OBSERVER.get() {
            record(version);
        }
        self.published
            .compare_exchange(previous, version, Ordering::Release, Ordering::Relaxed)
            .map_err(|_| Error::OutputClosed)?;
        #[cfg(test)]
        tests::run_hook(tests::Point::AfterPublish);
        Ok(())
    }
}

/// Single consumer of a bounded output handoff. Retain the receipt off the
/// worker until reader teardown so dropping the reader cannot free the storage.
#[derive(Debug)]
pub struct OutputReader {
    handoff: Arc<Handoff>,
    confirmed: u64,
    closed_at: Option<u64>,
}

impl OutputReader {
    /** Return the scalar bits and registry write ID captured at binding time. */
    pub fn initial(&self, index: usize) -> (u64, u64) {
        self.handoff.slot(index).initial
    }

    /** Capture the publication watermark once before preparing an exchange. */
    pub fn cutoff(&self) -> u64 {
        self.closed_at
            .unwrap_or_else(|| self.handoff.published.load(Ordering::Acquire))
    }

    /**
     * Read a pending update included in the captured cutoff. Query every
     * destination with the same cutoff before performing one exchange.
     * A producer can reuse a slot only after this reader confirms it, so
     * eligible versions cannot change while the reader loads their bits.
     */
    pub fn pending(&self, index: usize, cutoff: u64) -> Option<(u64, u64)> {
        if self.closed_at.is_some() {
            return None;
        }
        let slot = self.handoff.slot(index);
        let version = slot.version.load(Ordering::Relaxed);
        if version <= self.confirmed || version > cutoff {
            return None;
        }
        Some((slot.bits.load(Ordering::Relaxed), version))
    }

    /**
     * Confirm a captured cutoff only after the exchange successfully applied
     * all of its pending destinations. A repeated or older cutoff has no effect.
     */
    pub fn confirm(&mut self, cutoff: u64) {
        if self.closed_at.is_some() {
            return;
        }
        assert!(cutoff <= self.cutoff(), "unknown output cutoff");
        if cutoff > self.confirmed {
            self.confirmed = cutoff;
            self.handoff.confirmed.store(cutoff, Ordering::Release);
        }
    }

    /**
     * Permanently close delivery without blocking the cyclic consumer. Call
     * after the final successful confirmation. The closing swap and producer's
     * publication CAS order admission atomically. Pending updates are cancelled.
     * Further pending reads and confirmations have no effect.
     */
    pub fn close(&mut self) {
        if self.closed_at.is_none() {
            self.closed_at = Some(self.handoff.published.swap(CLOSED, Ordering::AcqRel));
        }
    }
}

impl Drop for OutputReader {
    /** Close admission without locking or waiting for the producer. */
    fn drop(&mut self) {
        self.close();
    }
}

/// Off-worker acknowledgement and shutdown observation of one handoff.
#[derive(Clone, Debug)]
pub struct OutputReceipt {
    pub(super) handoff: Arc<Handoff>,
}

impl OutputReceipt {
    /**
     * Test the write ID returned by a successful transaction that updated this
     * destination's state during this handoff. Earlier accepted versions remain
     * confirmed after subsequent writes because a slot cannot be overwritten
     * before confirmation. Initial and unconfirmed writes never qualify.
     * Write IDs belonging to other registrations are outside this contract.
     */
    pub fn transmitted(&self, index: usize, version: u64) -> bool {
        let slot = self.handoff.slot(index);
        version > self.handoff.start
            && version <= self.handoff.confirmed.load(Ordering::Acquire)
            && version <= slot.version.load(Ordering::Relaxed)
    }

    /** Determine whether the consumer has permanently ceased delivery. */
    pub fn closed(&self) -> bool {
        self.handoff.closed()
    }
}

impl Bindings {
    /**
     * Bind initialized output-capable scalar states to one cyclic consumer.
     * Indices follow the supplied paths, including repeats. One active handoff
     * per registry shares an atomic cutoff across all destinations. Both the
     * reader and all receipt clones must be dropped before rebinding.
     * Booleans use zero or one, integers use their two's-complement bits, and
     * floating point values use `f64::to_bits`.
     */
    pub fn output_handoff(&self, paths: &[&str]) -> Result<(OutputReader, OutputReceipt), Error> {
        for path in paths {
            self.validate_output(path)?;
        }
        let shared = &self.registry.shared;
        let mut store = shared.store.write().map_err(|_| Error::Poisoned)?;
        if store.output.upgrade().is_some() {
            return Err(Error::OutputBusy);
        }
        let mut slots = Vec::new();
        let mut registrations = HashMap::new();
        let mut destinations = Vec::with_capacity(paths.len());
        for &path in paths {
            let id = self.grants[path].registration.id;
            let entry = store.by_id.get(&id).ok_or_else(|| stale_path(path))?;
            let index = if let Some(&index) = registrations.get(&id) {
                index
            } else {
                let bits = scalar_bits(&*entry.publication).ok_or_else(|| {
                    if entry.publication.access().is_none() {
                        Error::UninitializedValue(path.into())
                    } else {
                        Error::TypeMismatch(path.into())
                    }
                })?;
                let index = slots.len();
                slots.push(Slot {
                    initial: (bits, entry.update_id),
                    bits: AtomicU64::new(bits),
                    version: AtomicU64::new(entry.update_id),
                });
                registrations.insert(id, index);
                index
            };
            destinations.push(index);
        }
        let start = store.update_id;
        if start == CLOSED {
            return Err(Error::OutputClosed);
        }
        let handoff = Arc::new(Handoff {
            registry_id: shared.id,
            start,
            registrations,
            destinations: destinations.into_boxed_slice(),
            slots: slots.into_boxed_slice(),
            published: AtomicU64::new(start),
            confirmed: AtomicU64::new(start),
        });
        store.output = Arc::downgrade(&handoff);
        Ok((
            OutputReader {
                handoff: handoff.clone(),
                confirmed: start,
                closed_at: None,
            },
            OutputReceipt { handoff },
        ))
    }
}

impl Store {
    /** Reject removal while a mapped leaf still has a reader or receipt. */
    pub(super) fn check_output_removal(&self, id: u64) -> Result<(), Error> {
        if let Some(handoff) = self.output.upgrade()
            && handoff.registrations.contains_key(&id)
        {
            return Err(Error::OutputBusy);
        }
        Ok(())
    }
}

/**
 * Check all mapped staged registrations before any store or handoff mutation.
 * Return the operational handoff, or None for an ordinary/local-only commit.
 * The single consumer confirms a complete cutoff, freeing independent slots
 * without revisiting any store locks or allocating per-version metadata.
 */
pub(super) fn validate_commit<'a>(
    handoff: Option<&'a Handoff>,
    staged: &[Staged],
    closed: Option<&Handoff>,
) -> Result<Option<&'a Handoff>, Error> {
    if let Some(closed) = closed {
        if !handoff.is_some_and(|active| std::ptr::eq(active, closed)) {
            return Err(Error::ForeignHandle);
        }
        if !closed.closed() {
            return Err(Error::OutputBusy);
        }
        for update in staged {
            if !closed.registrations.contains_key(&update.registration_id) {
                return Err(Error::AccessDenied(update.path.to_string()));
            }
        }
        return Ok(None);
    }
    if let Some(handoff) = handoff {
        let confirmed = handoff.confirmed.load(Ordering::Acquire);
        for update in staged {
            let Some(&index) = handoff.registrations.get(&update.registration_id) else {
                continue;
            };
            if handoff.closed() {
                return Err(Error::OutputClosed);
            }
            if handoff.slots[index].version.load(Ordering::Relaxed) > confirmed {
                return Err(Error::OutputBusy);
            }
            if scalar_bits(&*update.publication).is_none() {
                return Err(Error::UninitializedValue(update.path.to_string()));
            }
        }
    }
    Ok(handoff)
}

/** Extract the exact typed scalar representation, avoiding JSON conversions. */
fn scalar_bits(publication: &dyn Publication) -> Option<u64> {
    let value = publication.as_any();
    if let Some(entry) = value.downcast_ref::<ValueEntry<bool>>() {
        Some(u64::from(entry.value))
    } else if let Some(entry) = value.downcast_ref::<ValueEntry<i64>>() {
        Some(entry.value as u64)
    } else {
        value
            .downcast_ref::<ValueEntry<f64>>()
            .map(|entry| entry.value.to_bits())
    }
}
