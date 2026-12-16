use std::time::Duration;

use super::{StreamingPlanner, WindowStatus};
use crate::{ExecutionState, StreamingError};

impl StreamingPlanner<'_> {
    /**
     * Reclaim completed resources and freeze any newly active or imminent
     * movements. All destruction occurs here or during service, outside ticks.
     * A fault keeps its source metadata for diagnosis.
     */
    pub fn reclaim(&mut self) -> usize {
        let retired = self.executor.reclaim_retired();
        if self.state() == ExecutionState::Faulted {
            return retired;
        }
        let active = usize::from(self.executor.stream_active().is_some());
        let done = self.published.len() - self.executor.pending_count() - active;
        self.freeze(done + active);
        if done > 0 {
            self.stale = true;
            for _ in 0..done {
                let left = self.blocks.pop_front().expect("completed block");
                let published = self.published.pop_front().expect("completed movement");
                self.previous = Some((left, published.fit.realized[1]));
                self.committed -= 1;
                self.dirty = self.dirty.saturating_sub(1);
            }
        }
        self.freeze_horizon();
        retired
    }

    /**
     * Move the fixed boundary monotonically without moving remaining elements.
     * A tick can have crossed several formerly revisable blocks before service.
     */
    fn freeze(&mut self, through: usize) {
        if through <= self.committed {
            return;
        }
        self.stale = true;
        let removed = through - self.committed;
        self.stats.conservative_commitments = self
            .stats
            .conservative_commitments
            .saturating_add(removed.saturating_sub(self.published_certified) as u64);
        self.published_certified = self.published_certified.saturating_sub(removed);
        self.certified = self.certified.saturating_sub(removed);
        self.removed += removed.min(self.retained);
        self.retained = self.retained.saturating_sub(removed);
        self.segments.drain(..removed);
        self.caps.drain(..removed);
        self.caps[0] = self.published[through - 1].fit.pair[1];
        self.speeds.drain(..removed.min(self.speeds.len()));
        self.committed = through;
        self.dirty = self.dirty.max(through);
    }

    /**
     * Honor the time policy by committing whole validated movements only.
     */
    pub(super) fn freeze_horizon(&mut self) {
        if self.committed == self.published.len() {
            return;
        }
        let horizon = self.policy.commit_horizon(self.status());
        let now = self.executor.stream_time();
        let mut through = self.committed;
        while through < self.published.len()
            && through.checked_sub(1).map_or(Duration::ZERO, |i| {
                self.published[i].fit.end.saturating_sub(now)
            }) < horizon
        {
            through += 1;
        }
        self.freeze(through);
    }

    /**
     * Supply exact executable duration separately from the unpublished estimate.
     */
    pub(super) fn status(&self) -> WindowStatus {
        WindowStatus {
            capacity: self.config.capacity,
            buffered: self.len(),
            unpublished: self.len() - self.published.len(),
            committed: self.committed,
            certified_prefix: self.certified,
            remaining: self.published.back().map_or(Duration::ZERO, |p| {
                p.fit.end.saturating_sub(self.executor.stream_time())
            }),
            additional_seconds: self.additional_seconds,
            input: self.input,
        }
    }

    /**
     * Refuse new publication after an execution fault.
     */
    pub(super) fn check_state(&self) -> Result<(), StreamingError> {
        if self.state() == ExecutionState::Faulted {
            return Err(crate::PreparationError::InvalidState(self.state()).into());
        }
        Ok(())
    }
}
