//! Single cyclic reader and serialized software publishers.
//! Only the middle slot changes hands. A writer never touches the reader's
//! private slot. Each AcqRel swap releases the outgoing slot and acquires
//! the incoming one, including all its relaxed payload writes.

use crate::Error;
use std::sync::{
    Arc, Mutex,
    atomic::{
        AtomicU64, AtomicUsize,
        Ordering::{AcqRel, Acquire, Relaxed, Release},
    },
};

const DIRTY: usize = 4;
const STREAMING: u64 = 1;

#[derive(Default)]
struct Slot {
    generation: AtomicU64,
    velocity: AtomicU64,
    cycles: AtomicUsize,
}

/**
 * Zero closes publication. Each running interval has a distinct even
 * generation. Its low bit grants one stream exclusive target ownership.
 */
pub(crate) struct Mailbox {
    gate: AtomicU64,
    slots: [Slot; 3],
    middle: AtomicUsize,
    writer: Mutex<usize>,
}

/**
 * Cloneable publisher for one running interval on a reactive axis.
 * Producers serialize with each other. The motion thread never takes
 * their lock. Dropping all publishers lets the current request expire.
 */
#[derive(Clone)]
pub struct VelocityStream {
    mailbox: Arc<Mailbox>,
    generation: u64,
    cycles: usize,
}

impl VelocityStream {
    /**
     * Publish a signed target in mm/s. Success means publication only.
     * A later publication may replace it before evaluation, and lifecycle
     * transitions can discard it. Actual velocity follows the motion limits.
     *
     * # Errors
     *
     * Nonfinite values return [`Error::Configuration`] without refreshing
     * the timeout. Revoked publishers return [`Error::Inhibited`].
     */
    pub fn publish(&self, velocity: f64) -> Result<(), Error> {
        if !velocity.is_finite() {
            return Err(Error::Configuration);
        }
        let mailbox = &self.mailbox;
        let mut writer = mailbox.writer.lock().map_err(|_| Error::Unavailable)?;
        if mailbox.gate.load(Acquire) != self.generation {
            return Err(Error::Inhibited);
        }
        let slot = &mailbox.slots[*writer];
        slot.velocity.store(velocity.to_bits(), Relaxed);
        slot.cycles.store(self.cycles, Relaxed);
        slot.generation.store(self.generation, Relaxed);
        *writer = mailbox.middle.swap(*writer | DIRTY, AcqRel) & !DIRTY;
        Ok(())
    }
}

impl Mailbox {
    /**
     * Claim the current run once. Clones share a single freshness policy.
     */
    pub(crate) fn open(self: &Arc<Self>, cycles: usize) -> Result<VelocityStream, Error> {
        if cycles == 0 {
            return Err(Error::Configuration);
        }
        let current = self.gate.load(Acquire);
        if current == 0 || current & STREAMING != 0 {
            return Err(Error::Inhibited);
        }
        let generation = current | STREAMING;
        self.gate
            .compare_exchange(current, generation, AcqRel, Acquire)
            .map_err(|_| Error::Inhibited)?;
        Ok(VelocityStream {
            mailbox: self.clone(),
            generation,
            cycles,
        })
    }
}

/**
 * Cyclic state remains on the worker across composite restarts.
 */
pub(crate) struct Reader {
    mailbox: Arc<Mailbox>,
    generation: u64,
    index: usize,
    remaining: usize,
}

impl Reader {
    /**
     * Allocate the three distinct slots once during controller construction.
     */
    pub(crate) fn channel() -> (Self, Arc<Mailbox>) {
        let mailbox = Arc::new(Mailbox {
            gate: AtomicU64::new(0),
            slots: Default::default(),
            middle: AtomicUsize::new(1),
            writer: Mutex::new(2),
        });
        (
            Self {
                mailbox: mailbox.clone(),
                generation: 0,
                index: 0,
                remaining: 0,
            },
            mailbox,
        )
    }

    /**
     * A synchronous target takes priority and invalidates earlier publishers.
     * Exhausting the generation counter permanently disables streaming.
     */
    pub(crate) fn begin(&mut self) {
        self.remaining = 0;
        if let Some(next) = self.generation.checked_add(2) {
            self.generation = next;
            self.mailbox.gate.store(next, Release);
        } else {
            self.close();
        }
    }

    /**
     * Revoke all publishers and report whether the retained target was streamed.
     */
    pub(crate) fn close(&mut self) -> bool {
        self.mailbox.gate.swap(0, AcqRel) & STREAMING != 0
    }

    /**
     * Take at most one snapshot. A writer interrupted during revocation
     * can finish late, so check the slot generation as well as the gate.
     */
    pub(crate) fn sample(&mut self, target: &mut f64) {
        let gate = self.mailbox.gate.load(Acquire);
        if gate & STREAMING == 0 {
            return;
        }
        let middle = &self.mailbox.middle;
        if middle.load(Acquire) & DIRTY != 0 {
            self.index = middle.swap(self.index, AcqRel) & !DIRTY;
            let slot = &self.mailbox.slots[self.index];
            if slot.generation.load(Relaxed) == gate {
                *target = f64::from_bits(slot.velocity.load(Relaxed));
                self.remaining = slot.cycles.load(Relaxed);
            }
        }
        if self.remaining == 0 {
            *target = 0.;
        } else {
            self.remaining -= 1;
        }
    }
}

impl Drop for Reader {
    /**
     * Cover worker termination including HAL and scheduler failures.
     */
    fn drop(&mut self) {
        self.close();
    }
}

#[cfg(test)]
mod tests;
