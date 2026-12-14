use std::{rc::Rc, time::Duration};

use boundless_math::Scalar;

use super::super::{PlanningError, junction};
use super::{StreamInput, StreamingError, StreamingPlanner};
use crate::{ExecutionState, PrimitiveId, TimedMovement};

pub(super) struct Fit {
    pub movement: Rc<TimedMovement>,
    pub pair: [Scalar; 2],
    pub realized: [Scalar; 2],
    pub end: Duration,
}

pub(super) struct Published {
    pub id: PrimitiveId,
    pub fit: Fit,
}

/// Only one candidate can exist per session. It cannot be imported from
/// another metric, law, program generation or executor.
pub(super) struct Candidate {
    active: Option<PrimitiveId>,
    pending: usize,
    first_source: u64,
    committed: usize,
    retain: usize,
    fits: Vec<Fit>,
}

impl StreamingPlanner<'_> {
    /**
     * Replenish the executor outside interpolation. True indicates a newly
     * accepted stopping continuation. False leaves the current queue intact.
     */
    pub fn service(&mut self) -> Result<bool, StreamingError> {
        if !self.stage()? {
            return Ok(false);
        }
        self.publish()?;
        Ok(true)
    }

    /**
     * Prepare one replacement without touching executable entries.
     * Successful staging keeps the old continuation executable until publish.
     */
    pub fn stage(&mut self) -> Result<bool, StreamingError> {
        if self.candidate.is_some() && !self.stale {
            return Ok(true);
        }
        self.candidate = None;
        if self.len() == self.published.len() {
            self.check_state()?;
            self.reclaim();
            return Ok(false);
        }
        self.update()?;
        let status = self.status();
        if status.unpublished == 0
            || (status.input == StreamInput::Open
                && (self.remaining_capacity() != 0 || !self.published.is_empty())
                && !self.policy.publish(status))
        {
            return Ok(false);
        }

        let mut retain = if self.law.deterministic() {
            self.dirty.max(self.committed).min(self.published.len())
        } else {
            self.committed
        };
        while retain < self.published.len() && self.reusable(retain) {
            retain += 1;
        }
        let mut fits = Vec::new();
        fits.try_reserve_exact(self.len() - retain)
            .map_err(|_| StreamingError::Capacity)?;
        let mut end = retain.checked_sub(1).map_or_else(
            || self.executor.stream_time(),
            |i| self.published[i].fit.end,
        );
        let mut prior = if retain > 0 {
            let last = &self.published[retain - 1].fit;
            if last.pair[1] != self.speeds[retain - self.committed] {
                return Err(StreamingError::Stale);
            }
            Some((&self.blocks[retain - 1], last.realized[1]))
        } else {
            self.previous.as_ref().map(|(block, exit)| (block, *exit))
        };
        let mut reused = retain - self.committed;
        let zero = self.law.guarantees_zero_boundary_acceleration();
        for index in retain..self.len() {
            let local = index - self.committed;
            let block = &self.blocks[index];
            let pair = [self.speeds[local], self.speeds[local + 1]];
            let (movement, realized) = if self.reusable(index) {
                let old = &self.published[index].fit;
                reused += 1;
                (Rc::clone(&old.movement), old.realized)
            } else {
                let (movement, realized) =
                    self.segments[local].fit(block, self.law, index, pair, zero)?;
                self.stats.generated_profiles = self.stats.generated_profiles.saturating_add(1);
                (Rc::new(movement), realized)
            };
            // Geometry, units and caps were checked at admission. Here check
            // the actual post-quantization derivatives, including the splice.
            if let Some((left, exit)) = prior {
                if left.geometry().endpoints().1 != movement.start()
                    || (pair[0] == 0.0 && exit != 0.0)
                    || (pair[0] > 0.0
                        && !junction::velocities_match(
                            left.geometry(),
                            exit,
                            block.geometry(),
                            realized[0],
                        ))
                {
                    return Err(PlanningError::InvalidBoundary { index }.into());
                }
            } else if pair[0] != 0.0 || movement.start() != self.executor.stream_position() {
                return Err(PlanningError::InvalidBoundary { index }.into());
            }
            end = end
                .checked_add(movement.duration())
                .ok_or(PlanningError::UnrepresentableDuration)?;
            prior = Some((block, realized[1]));
            fits.push(Fit {
                movement,
                pair,
                realized,
                end,
            });
        }
        if fits
            .last()
            .is_none_or(|last| last.pair[1] != 0.0 || last.realized[1] != 0.0)
        {
            return Err(PlanningError::InvalidBoundary { index: self.len() }.into());
        }
        self.stats.reused_profiles = self.stats.reused_profiles.saturating_add(reused as u64);
        self.candidate = Some(Candidate {
            active: self.executor.stream_active(),
            pending: self.executor.pending_count(),
            committed: self.committed,
            first_source: self.source_id(retain).expect("nonempty suffix"),
            retain,
            fits,
        });
        self.stale = false;
        Ok(true)
    }

    /**
     * Geometry, limits, metric, feed and law are immutable for this source
     * slot. Compare both represented physical inputs before sharing its fit.
     */
    fn reusable(&self, index: usize) -> bool {
        let local = index - self.committed;
        self.law.deterministic()
            && self.published.get(index).is_some_and(|entry| {
                entry.fit.pair[0].to_bits() == self.speeds[local].to_bits()
                    && entry.fit.pair[1].to_bits() == self.speeds[local + 1].to_bits()
            })
    }

    /**
     * Atomically replace only the validated suffix. The candidate is a
     * single-use generation token, revoked by any push, tick or pin change.
     */
    pub fn publish(&mut self) -> Result<(), StreamingError> {
        let candidate = self.candidate.take().ok_or(StreamingError::Stale)?;
        if self.stale
            || candidate.committed != self.committed
            || candidate.retain < self.committed
            || candidate.retain + candidate.fits.len() != self.len()
            || self.source_id(candidate.retain) != Some(candidate.first_source)
        {
            return Err(StreamingError::Stale);
        }
        let mut movements = Vec::new();
        movements
            .try_reserve_exact(candidate.fits.len())
            .map_err(|_| StreamingError::Capacity)?;
        movements.extend(candidate.fits.iter().map(|fit| Rc::clone(&fit.movement)));
        let retained_pending = candidate
            .retain
            .checked_sub(usize::from(candidate.active.is_some()))
            .ok_or(StreamingError::Stale)?;
        let (ids, displaced) = self.executor.stream_replace(
            candidate.active,
            candidate.pending,
            retained_pending,
            movements,
        )?;
        // The metadata ring was reserved at construction. No fallible
        // validation, fitting or reservation remains after the queue swap.
        self.published.truncate(candidate.retain);
        self.published.extend(
            ids.into_iter()
                .zip(candidate.fits)
                .map(|(id, fit)| Published { id, fit }),
        );
        self.published_certified = self.certified;
        self.dirty = self.len();
        self.additional_seconds = 0.0;
        self.stats.publications = self.stats.publications.saturating_add(1);
        if matches!(
            self.state(),
            ExecutionState::Idle | ExecutionState::Completed
        ) {
            self.executor.start()?;
        }
        self.freeze_horizon();
        // Keep the last reference to displaced user profiles until both
        // metadata and executable queue describe the new continuation.
        drop(displaced);
        Ok(())
    }
}
