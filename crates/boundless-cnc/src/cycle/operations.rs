//! Settled, sequential handoffs on one cyclic worker.

mod source;
#[cfg(test)]
mod tests;

use super::{Action, MotionExecution, Sample, reactive::observation::Publisher};
use crate::{
    Axis, AxisOwnership, AxisOwnershipError, CycleContext, Error, Execution, Limits, MotionOutput,
    MotionSource, Setpoint, machine::MAX_AXES,
};
use boundless_runtime::Runtime;
use boundless_sdk::{MotionOperation, OperationKind};
use source::Source;
use std::time::Duration;

/// A single actor-published observation. An intermediate operation can be
/// completed while the program is still running or held at the boundary.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OperationStatus {
    /// Zero-based position in declaration order, retained at termination.
    pub index: usize,
    /// Number of operations, including the current one.
    pub total: usize,
    /// Current source strategy.
    pub kind: OperationKind,
    /// Child lifecycle, including settlement.
    pub state: Execution,
    /// Lifecycle of the complete program.
    pub overall: Execution,
    /// Latched motion or exchange failure.
    pub fault: Option<&'static str>,
}

struct Entry {
    origin: [Setpoint; MAX_AXES],
    source: Source,
}

#[derive(Clone, Copy)]
enum Boundary {
    Confirm,
    Advance,
    Paused,
    Stopped,
}

pub(crate) struct Operations {
    entries: Vec<Entry>,
    current: usize,
    ownership: AxisOwnership,
    publisher: Publisher,
    // Only the interval between settled sources needs a separate lifecycle.
    boundary: Option<Boundary>,
    fault: Option<&'static str>,
}

impl Operations {
    /**
     * Bind every entry once. Reuse across time is permitted, so certify each
     * source separately and reserve their ordered union for the whole run.
     */
    pub(crate) fn prepare(
        operations: Vec<MotionOperation>,
        mut compatible: impl FnMut(AxisOwnership) -> bool,
        axes: &[Axis],
        limits: Limits,
        sample: &Sample,
        publisher: Publisher,
        runtime: Option<&Runtime>,
    ) -> Result<Self, Error> {
        let count = axes.len();
        AxisOwnership::all(count).map_err(|_| Error::Configuration)?;
        let mut reference = sample.clone();
        let mut entries = Vec::with_capacity(operations.len());
        let mut claimed = [false; MAX_AXES];
        for operation in operations {
            let origin = reference.command;
            let source = Source::bind(operation, axes, limits, &mut reference, runtime)?;
            let slots = source
                .axis_ownership(count)
                .map_err(|_| Error::Configuration)?;
            if !compatible(slots) {
                return Err(Error::Configuration);
            }
            for index in slots.indices() {
                claimed[index] = true;
            }
            entries.push(Entry { origin, source });
        }
        let slots: Vec<_> = (0..count).filter(|&i| claimed[i]).collect();
        let ownership = AxisOwnership::new(count, &slots).map_err(|_| Error::Configuration)?;
        Ok(Self {
            entries,
            current: 0,
            ownership,
            publisher,
            boundary: None,
            fault: None,
        })
    }

    /**
     * Require the entire commanded reference, including unchanged axes.
     * Never correct a mismatch by issuing a repositioning command.
     */
    fn activate(&mut self, index: usize, sample: &Sample) {
        let count = self.ownership.axis_count();
        let entry = &mut self.entries[index];
        if sample.command[..count] != entry.origin[..count] || !sample.settled(count) {
            self.fault = Some("UNSETTLED_REFERENCE");
            return;
        }
        self.current = index;
        self.boundary = None;
        if let Source::Traversal(_, size) = &entry.source {
            self.publisher.select(index, *size);
        }
        entry.source.apply(Action::Start(()), sample);
    }

    /**
     * Read only constant-size state from the active entry.
     */
    pub(crate) fn operation_status(&self) -> OperationStatus {
        let source = &self.entries[self.current].source;
        let (overall, fault) = self.status();
        OperationStatus {
            index: self.current,
            total: self.entries.len(),
            kind: source.kind(),
            state: source.status().0,
            overall,
            fault,
        }
    }
}

impl MotionSource for Operations {
    /**
     * Reserve all slots that can receive commands at any point in this run.
     */
    fn axis_ownership(&self, count: usize) -> Result<AxisOwnership, AxisOwnershipError> {
        if self.ownership.axis_count() != count {
            return Err(AxisOwnershipError::AxisCountMismatch);
        }
        Ok(self.ownership)
    }

    /**
     * Only settlement can authorize advancement to another entry.
     */
    fn evaluate(&mut self, context: CycleContext<'_>) -> MotionOutput<'_> {
        if let Some(code) = self.fault {
            return MotionOutput::Fault(code);
        }
        if self.boundary.is_some() {
            return MotionOutput::Pending;
        }
        self.entries[self.current].source.evaluate(context)
    }
}

impl MotionExecution for Operations {
    type Start = ();

    /**
     * Reuse the preallocated report pool, including rejected-report recovery.
     */
    fn traversal_publisher(&mut self) -> Option<&mut Publisher> {
        self.publisher.operation(self.operation_status());
        Some(&mut self.publisher)
    }

    /**
     * Only the final child can complete the whole run.
     */
    fn status(&self) -> (Execution, Option<&'static str>) {
        if self.fault.is_some() {
            return (Execution::Faulted, self.fault);
        }
        if let Some(boundary) = self.boundary {
            return (
                match boundary {
                    Boundary::Confirm | Boundary::Advance => Execution::Running,
                    Boundary::Paused => Execution::Paused,
                    Boundary::Stopped => Execution::Stopped,
                },
                None,
            );
        }
        self.entries[self.current].source.status()
    }

    /**
     * Apply pause or stop before consuming a pending handoff. No child is
     * moving at a boundary, so an acknowledged hold needs no braking ramp.
     */
    fn apply(&mut self, action: Action<()>, sample: &Sample) {
        if self.fault.is_some() {
            return;
        }
        if let Some(state) = &mut self.boundary {
            match action {
                Action::Stop => *state = Boundary::Stopped,
                Action::Pause if !matches!(state, Boundary::Stopped) => *state = Boundary::Paused,
                Action::Resume if matches!(state, Boundary::Paused) => *state = Boundary::Advance,
                _ => {}
            }
        } else if matches!(action, Action::Start(())) {
            if self.status().0 == Execution::Empty {
                self.activate(0, sample);
            }
        } else {
            self.entries[self.current].source.apply(action, sample);
        }
    }

    /**
     * Exchange one stationary batch before the successor takes ownership.
     * At most one operation can start per tick.
     */
    fn prepare(&mut self, sample: &mut Sample, count: usize, period: Duration) {
        match self.boundary {
            Some(Boundary::Confirm) => {
                self.boundary = Some(Boundary::Advance);
                return;
            }
            Some(Boundary::Advance) => self.activate(self.current + 1, sample),
            Some(_) => return,
            None => {}
        }
        if self.fault.is_none() && self.status().0.active() {
            self.entries[self.current]
                .source
                .prepare(sample, count, period);
        }
    }

    /**
     * Defer selection until after the next action opportunity. Keep all
     * completed entries and their buffers alive until worker teardown.
     */
    fn settle(&mut self, sample: &Sample, count: usize, seconds: f64) {
        if self.boundary.is_some() || !self.status().0.active() {
            return;
        }
        let source = &mut self.entries[self.current].source;
        source.settle(sample, count, seconds, &mut self.publisher);
        if source.status() == (Execution::Completed, None) && self.current + 1 < self.entries.len()
        {
            self.boundary = Some(Boundary::Confirm);
        }
    }
}
