//! Settled, sequential handoffs on one cyclic worker.

mod instruction;
mod pipeline;
use std::sync::atomic::Ordering::{Acquire, Release};
mod source;
use pipeline::{Message, Pipeline};
use std::sync::Arc;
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
    /// First declaration of the current span, retained at termination.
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
    index: usize,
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
    pipeline: Pipeline,
    timed_out: bool,
    generation: usize,
    entry: Option<Box<Entry>>,
    kind: OperationKind,
    total: usize,
    current: usize,
    ownership: AxisOwnership,
    publisher: Publisher,
    // Only the interval between settled sources needs a separate lifecycle.
    boundary: Option<Boundary>,
    fault: Option<&'static str>,
}

impl Operations {
    /**
     * Wait for the first admission off-worker. Reserve the complete machine
     * because the future sequence of ownership sets need not be known yet.
     */
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn prepare(
        operations: boundless_sdk::OperationStream,
        compatible: Box<dyn FnMut(AxisOwnership) -> bool + Send>,
        axes: &[Axis],
        limits: Limits,
        sample: &Sample,
        publisher: Publisher,
        runtime: Option<Arc<Runtime>>,
        capacity: usize,
        process: Option<(boundless_state::Registry, Arc<crate::process::Publisher>)>,
    ) -> Result<Self, Error> {
        let ownership = AxisOwnership::all(axes.len()).map_err(|_| Error::Configuration)?;
        let total = operations.len();
        let pipeline = Pipeline::spawn(
            operations,
            compatible,
            axes,
            limits,
            sample.clone(),
            runtime,
            capacity,
            process,
        )?;
        let Ok(Message::Ready(entry)) = pipeline.ready.recv() else {
            return Err(Error::Configuration);
        };
        Ok(Self {
            current: 0,
            timed_out: false,
            generation: 0,
            kind: entry.source.kind(),
            entry: Some(entry),
            pipeline,
            total,
            ownership,
            publisher,
            boundary: None,
            fault: None,
        })
    }

    /**
     * Retire before accepting another entry. A saturated return path holds
     * the settled batch. Only an explicit End message completes the run.
     */
    fn advance(&mut self, sample: &Sample) {
        if let Some(entry) = self.entry.take()
            && let Err(error) = self.pipeline.retire(entry)
        {
            if error.is_disconnected() {
                self.fault = Some("PRODUCER_LOST");
            }
            self.entry = Some(error.into_inner());
            return;
        }
        match self.pipeline.ready.try_recv() {
            Ok(Message::Ready(entry)) => {
                self.entry = Some(entry);
                self.activate(sample);
            }
            Ok(Message::End) => self.boundary = None,
            Ok(Message::Fault(code)) => self.fault = Some(code),
            Err(crossbeam_channel::TryRecvError::Empty) => {}
            Err(_) => self.fault = Some("PRODUCER_LOST"),
        }
    }

    /**
     * Require the entire commanded reference, including unchanged axes.
     * Never correct a mismatch by issuing a repositioning command.
     */
    fn activate(&mut self, sample: &Sample) {
        let count = self.ownership.axis_count();
        let entry = self.entry.as_mut().unwrap();
        let index = entry.index;
        if sample.command[..count] != entry.origin[..count] || !sample.settled(count) {
            self.fault = Some("UNSETTLED_REFERENCE");
            return;
        }
        self.current = index;
        self.kind = entry.source.kind();
        self.boundary = None;
        if let Source::Traversal(_, size) = &entry.source {
            self.generation = self.generation.wrapping_add(1);
            self.publisher.select(self.generation, *size);
        }
        entry.source.apply(Action::Start(()), sample);
    }

    /**
     * Read only constant-size state from the active entry.
     */
    pub(crate) fn operation_status(&self) -> OperationStatus {
        let (overall, fault) = self.status();
        OperationStatus {
            index: self.current,
            total: self.total,
            kind: self.kind,
            state: self
                .entry
                .as_ref()
                .map_or(Execution::Completed, |e| e.source.status().0),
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
        self.entry
            .as_mut()
            .map_or(MotionOutput::Completed, |e| e.source.evaluate(context))
    }
}

impl MotionExecution for Operations {
    fn revoke(&self) {
        self.pipeline.cancel();
    }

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
        self.entry
            .as_ref()
            .map_or((Execution::Completed, None), |e| e.source.status())
    }

    /**
     * Apply pause or stop before consuming a pending handoff. No child is
     * moving at a boundary, so an acknowledged hold needs no braking ramp.
     */
    fn apply(&mut self, action: Action<()>, sample: &Sample) {
        if self.fault.is_some() {
            return;
        }
        match action {
            Action::Pause => self.pipeline.control.paused.store(true, Release),
            Action::Resume => self.pipeline.control.paused.store(false, Release),
            Action::Stop => self.pipeline.cancel(),
            Action::Start(()) => {}
        }
        if let Some(state) = &mut self.boundary {
            match action {
                Action::Stop => {
                    self.pipeline.cancel();
                    *state = Boundary::Stopped;
                }
                Action::Pause if !matches!(state, Boundary::Stopped) => *state = Boundary::Paused,
                Action::Resume if matches!(state, Boundary::Paused) => *state = Boundary::Advance,
                _ => {}
            }
        } else if matches!(action, Action::Start(())) {
            if self.status().0 == Execution::Empty {
                self.activate(sample);
            }
        } else if let Some(entry) = &mut self.entry {
            entry.source.apply(action, sample);
        }
    }

    /**
     * Exchange one stationary batch before the successor takes ownership.
     * At most one operation can start per tick.
     */
    fn prepare(&mut self, sample: &mut Sample, count: usize, period: Duration) {
        if self.timed_out && self.status().0 == Execution::Stopped {
            self.fault = Some("INSTRUCTION_TIMEOUT");
            return;
        }
        match self.boundary {
            Some(Boundary::Confirm) => {
                self.boundary = Some(Boundary::Advance);
                return;
            }
            Some(Boundary::Advance) => {
                self.advance(sample);
                if self.boundary.is_some() {
                    return;
                }
            }
            Some(_) => return,
            None => {}
        }
        if self.fault.is_none() && self.status().0.active() {
            self.entry
                .as_mut()
                .unwrap()
                .source
                .prepare(sample, count, period);
        }
    }

    /**
     * Defer selection until after the next action opportunity. Retire the
     * completed entry only after one confirming exchange.
     */
    fn settle(&mut self, sample: &Sample, count: usize, seconds: f64) {
        let control = &self.pipeline.control;
        if self.status().0 == Execution::Running
            && !control.paused.load(Acquire)
            && control.executing.load(Acquire)
        {
            let dt = Duration::from_secs_f64(seconds).as_nanos() as u64;
            let elapsed = control.elapsed.fetch_add(dt, Release).saturating_add(dt);
            if elapsed >= control.deadline.load(Acquire) {
                self.timed_out = true;
                self.apply(Action::Stop, sample);
                if self.status().0 == Execution::Stopped {
                    self.fault = Some("INSTRUCTION_TIMEOUT");
                }
            }
        }
        if self.boundary.is_some() || !self.status().0.active() {
            return;
        }
        let source = &mut self.entry.as_mut().unwrap().source;
        source.settle(sample, count, seconds, &mut self.publisher);
        if matches!(source.status().0, Execution::Stopped | Execution::Faulted) {
            self.pipeline.cancel();
            if self.timed_out && source.status().0 == Execution::Stopped {
                self.fault = Some("INSTRUCTION_TIMEOUT");
            }
        }
        if source.status() == (Execution::Completed, None) {
            self.boundary = Some(Boundary::Confirm);
        }
    }
}
