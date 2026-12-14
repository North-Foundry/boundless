use boundless_math::Scalar;

use super::super::{PlanningError, sequence::validate_boundaries};
use super::{BoundarySelection, LookAheadWindow, StreamingError, StreamingPlanner};

impl StreamingPlanner<'_> {
    /**
     * Reclaim past entries and solve the mutable window once, without
     * generating executable profiles. Return the certified prefix length
     * relative to the current fixed initial state.
     */
    pub fn update(&mut self) -> Result<usize, StreamingError> {
        self.check_state()?;
        self.reclaim();
        let count = self.segments.len();
        if count == 0 {
            self.certified = 0;
            return Ok(0);
        }
        if self.retained == count && self.removed == 0 {
            return Ok(self.certified);
        }
        let result = self.select();
        match result {
            Ok(certified) => {
                self.stats.certified_segments = self
                    .stats
                    .certified_segments
                    .saturating_add(certified.saturating_sub(self.certified) as u64);
                self.certified = certified;
                self.retained = count;
                self.removed = 0;
                Ok(certified)
            }
            Err(error) => {
                // A strategy may have written a partial suffix. Never use
                // those entries for another early exit, even on a retry.
                self.retained = 0;
                self.removed = 0;
                self.dirty = 0;
                self.speeds.clear();
                self.certified = 0;
                Err(error.into())
            }
        }
    }

    /**
     * Physical boundaries of the mutable window after successful update.
     * Entry zero is pinned by active or previously committed motion.
     */
    pub fn velocities(&self) -> &std::collections::VecDeque<Scalar> {
        &self.speeds
    }

    /**
     * Select through the optional incremental interface or linearize only
     * for the backwards-compatible finite strategy contract.
     */
    fn select(&mut self) -> Result<usize, PlanningError> {
        let count = self.segments.len();
        let certify = self.config.certification && self.law.deterministic();
        let certified = if let Some(strategy) = &mut self.incremental {
            self.speeds.resize(count + 1, Scalar::NAN);
            let window = LookAheadWindow {
                segments: &self.segments,
                caps: &self.caps,
                removed: self.removed,
                retained: self.retained,
                certification: certify,
                terminal_stop: self.blocks.back().is_some_and(|b| b.requires_stop()),
            };
            let mut dirty = self.dirty.saturating_sub(self.committed);
            let mut output = BoundarySelection {
                caps: &self.caps,
                speeds: &mut self.speeds,
                dirty: &mut dirty,
                stats: &mut self.stats,
            };
            let certified = strategy.update(window, self.law, &mut output)?;
            self.dirty = self.committed + dirty;
            // Checked writes cover the old interior. Only the two pins and
            // the former terminal and new slots may have different caps.
            for index in self.retained..=count {
                if !(0.0..=self.caps[index]).contains(&self.speeds[index]) {
                    return Err(PlanningError::InvalidBoundary { index });
                }
            }
            certified
        } else {
            let segments = self.segments.make_contiguous();
            let caps = self.caps.make_contiguous();
            let speeds = self.strategy.plan(segments, caps, self.law)?;
            validate_boundaries(&speeds, caps)?;
            let certified = if certify {
                self.strategy
                    .certified_prefix(segments, caps, &speeds, self.law)
            } else {
                0
            };
            self.speeds.clear();
            self.speeds.extend(speeds);
            self.dirty = self.committed;
            certified
        };
        if self.speeds[0] != self.caps[0] {
            return Err(PlanningError::UnreachableBoundary {
                endpoint: "initial",
                velocity: self.caps[0],
            });
        }
        if certified > count {
            return Err(PlanningError::InvalidBoundary { index: certified });
        }
        Ok(if certify { certified } else { 0 })
    }
}
