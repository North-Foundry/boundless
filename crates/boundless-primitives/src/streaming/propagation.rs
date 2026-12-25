use std::collections::VecDeque;

use boundless_sdk::{
    BoundarySelection, IncrementalLookAhead, LookAheadWindow, MotionLaw, PlanningError, Scalar,
};

pub(crate) struct IncrementalStops;

impl IncrementalLookAhead for IncrementalStops {
    /**
     * All previously selected zeros remain valid after any append.
     */
    fn update(
        &mut self,
        window: LookAheadWindow<'_>,
        law: &dyn MotionLaw,
        output: &mut BoundarySelection<'_>,
    ) -> Result<usize, PlanningError> {
        for index in window.retained..=window.segments.len() {
            output.set(index, 0.0)?;
        }
        Ok(if window.certification && law.deterministic() {
            window.segments.len()
        } else {
            0
        })
    }
}

/// Hot per-segment inputs and the backward state at the entrance. The
/// checked output ring holds the independent forward state.
#[derive(Default)]
struct Entry {
    domain: Scalar,
    cap: Scalar,
    backward: Scalar,
}

#[derive(Default)]
pub(crate) struct Propagation {
    entries: VecDeque<Entry>,
    barrier: usize,
}

impl IncrementalLookAhead for Propagation {
    /**
     * Keep all directional state in one preallocated ring.
     */
    fn prepare(&mut self, capacity: usize) -> Result<(), boundless_sdk::StreamingError> {
        self.entries
            .try_reserve_exact(capacity)
            .map_err(|_| boundless_sdk::StreamingError::Capacity)
    }

    /**
     * An append replaces the old terminal zero. Stop the reverse sweep
     * only after all new entries and the former terminal have been visited.
     * A newly pinned head is a separate dependency even on early exit.
     */
    fn update(
        &mut self,
        window: LookAheadWindow<'_>,
        law: &dyn MotionLaw,
        output: &mut BoundarySelection<'_>,
    ) -> Result<usize, PlanningError> {
        let count = window.segments.len();
        if window.retained == 0 {
            self.entries.clear();
            self.barrier = 0;
        } else {
            self.entries.drain(..window.removed);
            self.barrier = self.barrier.saturating_sub(window.removed);
        }
        for index in window.retained..count {
            let segment = &window.segments[index];
            let domain = segment.propagation_limit(law)?;
            let previous = self.entries.back().map_or(domain, |entry| entry.domain);
            let cap = window.caps[index].min(domain).min(previous);
            if window.certification && (cap == 0.0 || cap <= segment.guaranteed_entry(law)) {
                // Both backward envelopes clip to this same cap for every
                // representable successor. Earlier operations are identical.
                self.barrier = index;
            }
            self.entries.push_back(Entry {
                domain,
                cap,
                backward: 0.0,
            });
        }
        if window.certification && window.terminal_stop {
            self.barrier = count;
        }

        let pin = window.caps[0];
        let head_changed = window.retained == 0 || output.speeds()[0].to_bits() != pin.to_bits();
        self.entries[0].cap = pin.min(self.entries[0].domain);
        let mut first = window.retained;
        let mut visits = 0;
        let mut calls = 0;
        if window.retained < count {
            let mut exit = 0.0;
            for index in (0..count).rev() {
                let state = &mut self.entries[index];
                visits += 1;
                calls += 1;
                let bound = window.segments[index].reachable_entry(law, exit)?;
                let backward = state.cap.min(bound);
                if index < window.retained && state.backward.to_bits() == backward.to_bits() {
                    break;
                }
                state.backward = backward;
                first = index;
                exit = backward;
            }
        }
        if first > 0 && (window.removed > 0 || head_changed) {
            // An unchanged selected speed already lies below the old
            // backward bound. Clipping it to the new pin is exact. A higher
            // pin may instead require the previously clipped law result.
            visits += 1;
            if self.entries[0].cap <= self.entries[0].backward {
                self.entries[0].backward = self.entries[0].cap;
            } else {
                let exit = self.entries.get(1).map_or(0.0, |next| next.backward);
                self.entries[0].backward = self.entries[0]
                    .cap
                    .min(window.segments[0].reachable_entry(law, exit)?);
                calls += 1;
            }
        }
        if self.entries[0].backward != pin {
            return Err(PlanningError::UnreachableBoundary {
                endpoint: "initial",
                velocity: pin,
            });
        }
        output.set(0, pin)?;
        // Entry i depends on the forward output at i-1. A pin change may
        // travel right independently of a dirty suffix after a failed fit.
        let suffix = if first == count {
            count
        } else {
            first.saturating_sub(1)
        };
        let mut index = if head_changed { 0 } else { suffix };
        while index < count {
            let entry = output.speeds()[index];
            let backward = self
                .entries
                .get(index + 1)
                .map_or(0.0, |next| next.backward);
            let reachable = window.segments[index].reachable_exit(law, entry)?;
            let speed = backward.min(reachable);
            let stable = output.speeds()[index + 1].to_bits() == speed.to_bits();
            output.set(index + 1, speed)?;
            visits += 1;
            calls += 1;
            index += 1;
            if stable && index < suffix {
                index = suffix;
            }
        }
        output.record_work(visits, calls);
        Ok(self.barrier)
    }
}
