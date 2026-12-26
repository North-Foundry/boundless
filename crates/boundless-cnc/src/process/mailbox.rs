//! A single latest observation, exchanged by pointer. No cyclic rendezvous.
use super::{Frame, Publisher};
use crossbeam_utils::atomic::AtomicCell;
use std::{
    sync::{
        Arc,
        atomic::{
            AtomicBool,
            Ordering::{Acquire, Release},
        },
    },
    thread::{self, JoinHandle},
};

// Reject platforms where AtomicCell would fall back to a lock.
const _: () = assert!(AtomicCell::<Box<Frame>>::is_lock_free());

struct Shared {
    latest: AtomicCell<Box<Frame>>,
    stopping: AtomicBool,
    ready: AtomicBool,
}

pub(super) struct Mailbox {
    shared: Arc<Shared>,
    spare: Option<Box<Frame>>,
    observer: Option<JoinHandle<()>>,
}

impl Mailbox {
    /** Prepare the writer and mailbox frames before entering the cycle. */
    pub(super) fn new(frame: &Frame) -> Self {
        Self {
            shared: Arc::new(Shared {
                latest: AtomicCell::new(Box::new(frame.clone())),
                stopping: false.into(),
                ready: false.into(),
            }),
            spare: Some(Box::new(frame.clone())),
            observer: None,
        }
    }

    /** The subscriber has no clock, device access or motion authority. */
    pub(super) fn start(
        &mut self,
        publisher: Arc<Publisher>,
        mut spare: Box<Frame>,
    ) -> Result<(), crate::Error> {
        let shared = self.shared.clone();
        self.observer = Some(
            thread::Builder::new()
                .name("process-observer".into())
                .spawn(move || {
                    loop {
                        // Other off-cycle libraries may consume a park token.
                        // Always check the predicate before going to sleep.
                        while !shared.ready.swap(false, Acquire) {
                            thread::park();
                        }
                        let stopping = shared.stopping.load(Acquire);
                        spare.acquired_for = 0;
                        spare = shared.latest.swap(spare);
                        if spare.acquired_for != 0 && publisher.observe(&mut spare).is_err() {
                            return;
                        }
                        if stopping {
                            return;
                        }
                    }
                })
                .map_err(|_| crate::Error::Unavailable)?,
        );
        Ok(())
    }

    /** Swap only owned frames and coalesce redundant notifications. */
    pub(super) fn publish(&mut self, fill: impl FnOnce(&mut Frame)) -> bool {
        let mut frame = self.spare.take().expect("writer frame");
        fill(&mut frame);
        self.spare = Some(self.shared.latest.swap(frame));
        if let Some(observer) = &self.observer {
            if !self.shared.ready.swap(true, Release) {
                observer.thread().unpark();
            }
            return !observer.is_finished();
        }
        true
    }

    #[cfg(test)]
    pub(super) fn swap(&self, mut spare: Box<Frame>) -> Box<Frame> {
        spare.acquired_for = 0;
        self.shared.latest.swap(spare)
    }
}

impl Drop for Mailbox {
    /** Drain the last success before terminal observation. Only called
     * outside the cycle, after hardware shutdown or failed startup. */
    fn drop(&mut self) {
        if let Some(observer) = self.observer.take() {
            self.shared.stopping.store(true, Release);
            self.shared.ready.store(true, Release);
            observer.thread().unpark();
            let _ = observer.join();
        }
    }
}
