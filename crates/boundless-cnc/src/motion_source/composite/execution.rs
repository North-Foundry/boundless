//! Coordinate two execution lifecycles without re-evaluating either source.

use super::{Composite, valid_setpoint};
use crate::{
    AxisOwnership, Execution,
    cycle::{Action, MotionExecution, Sample},
};
use std::time::Duration;

impl<A: MotionExecution, B: MotionExecution> MotionExecution for Composite<A, B> {
    /** Supply both inputs once. A running update may omit either peer. */
    type Start = (Option<A::Start>, Option<B::Start>);

    /**
     * Preserve the first braking fault until both children settle.
     */
    fn status(&self) -> (Execution, Option<&'static str>) {
        (self.state, self.fault)
    }

    /**
     * Validate the entire input before the worker transfers either half.
     */
    fn admit(&mut self, input: &Self::Start, sample: &Sample) -> bool {
        if let Err(code) = self.validate_start(input, sample) {
            self.fault.get_or_insert(code);
            if self.state.active() {
                reconcile(self, sample);
            } else {
                self.state = Execution::Faulted;
            }
            return false;
        }
        true
    }

    /**
     * Only fresh pairs may activate. Updates never restart retired children.
     */
    fn validate_start(&self, input: &Self::Start, sample: &Sample) -> Result<(), &'static str> {
        if self.state == Execution::Empty {
            let count = self.ownership.axis_count();
            if sample.command[..count] != self.commands[..count]
                || !sample.settled_axes(self.ownership.indices())
            {
                return Err("UNSETTLED_REFERENCE");
            }
            if input.0.is_none()
                || input.1.is_none()
                || self.first.status() != (Execution::Empty, None)
                || self.second.status() != (Execution::Empty, None)
            {
                return Err("START_REJECTED");
            }
        } else if self.state != Execution::Running
            || input.0.is_some() && self.first.status().0 != Execution::Running
            || input.1.is_some() && self.second.status().0 != Execution::Running
        {
            return Err("START_REJECTED");
        }
        if let Some(value) = &input.0 {
            self.first.validate_start(value, sample)?;
        }
        if let Some(value) = &input.1 {
            self.second.validate_start(value, sample)?;
        }
        Ok(())
    }

    /**
     * Route actions only to eligible children, then reconcile any new fault.
     */
    fn apply(&mut self, action: Action<Self::Start>, sample: &Sample) {
        use Execution::*;
        let (first_state, second_state) = (self.first.status().0, self.second.status().0);
        match action {
            Action::Start((Some(first_input), Some(second_input))) if self.state == Empty => {
                self.first.start_composed(first_input, sample);
                self.second.start_composed(second_input, sample);
                for (state, fault) in [self.first.status(), self.second.status()] {
                    if state != Running || fault.is_some() {
                        self.state = Faulted;
                        self.fault = Some(fault.unwrap_or("START_REJECTED"));
                        return;
                    }
                }
                self.state = Running;
            }
            Action::Start((first_input, second_input)) if self.state == Running => {
                if let Some(first_input) = first_input
                    && first_state == Running
                {
                    self.first.apply(Action::Start(first_input), sample);
                }
                if let Some(second_input) = second_input
                    && second_state == Running
                {
                    self.second.apply(Action::Start(second_input), sample);
                }
            }
            Action::Pause if self.state == Running => {
                if first_state == Running {
                    self.first.apply(Action::Pause, sample);
                }
                if second_state == Running {
                    self.second.apply(Action::Pause, sample);
                }
                self.state = Pausing;
            }
            Action::Resume if self.state == Paused => {
                if first_state == Paused {
                    self.first.apply(Action::Resume, sample);
                }
                if second_state == Paused {
                    self.second.apply(Action::Resume, sample);
                }
                self.state = Running;
            }
            Action::Stop if self.state.active() => self.state = Stopping,
            _ => return,
        }
        if !failed_action(self, [first_state, second_state]) {
            reconcile(self, sample);
        }
    }

    /**
     * Prepare from identical snapshots. Commit only after both preparations
     * succeed. A newly latched braking fault stops the peer before its next
     * preparation, without losing either valid command from this tick.
     */
    fn prepare(&mut self, sample: &mut Sample, count: usize, period: Duration) {
        if !self.state.active() {
            return;
        }
        let mut next = sample.snapshot();
        match prepare_batch(self, sample, &mut next, count, period) {
            Ok(()) => {
                sample.command = next.command;
                sample.underruns = next.underruns;
            }
            Err(code) => {
                self.state = Execution::Faulted;
                self.fault = Some(code);
            }
        }
    }

    /**
     * Retire settled children and keep exchanging their last references.
     */
    fn settle(&mut self, sample: &Sample, count: usize, seconds: f64) {
        self.settle_pair(sample, count, seconds, false);
    }
}

impl<A, B> Composite<A, B> {
    /** The production pair may finish with an idle velocity source. Keep
     * that source receptive to updates until the entire batch has settled.
     */
    pub(super) fn settle_pair(
        &mut self,
        sample: &Sample,
        count: usize,
        seconds: f64,
        second_idle: bool,
    ) where
        A: MotionExecution,
        B: MotionExecution,
    {
        if count != self.ownership.axis_count() {
            self.state = Execution::Faulted;
            self.fault = Some("AXIS_COUNT");
            return;
        }
        if !self.state.active() {
            return;
        }
        if self.first.status().0.active() {
            self.first.settle(sample, count, seconds);
        }
        if self.second.status().0.active() {
            self.second.settle(sample, count, seconds);
        }
        reconcile(self, sample);
        if self.state == Execution::Faulted {
            return;
        }

        // A previously settled endpoint may have drifted while its peer ran.
        // Confirm the entire owned batch on the acknowledging exchange.
        use Execution::*;
        let states = [self.first.status().0, self.second.status().0];
        let terminal = match self.state {
            Stopping if states.iter().all(|s| !s.active()) => {
                if self.fault.is_some() {
                    Faulted
                } else {
                    Stopped
                }
            }
            _ if states == [Completed, Completed] => Completed,
            Running if second_idle && states == [Completed, Running] => Completed,
            Pausing if states.iter().all(|s| matches!(s, Paused | Completed)) => Paused,
            _ => {
                self.settling = 0;
                return;
            }
        };
        if !sample.settled_axes(self.ownership.indices())
            && ![self.first.status().1, self.second.status().1].contains(&Some("SETTLE_TIMEOUT"))
        {
            self.settling += 1;
            if self.settling as f64 * seconds < 2. {
                return;
            }
            self.fault.get_or_insert("SETTLE_TIMEOUT");
            self.state = Faulted;
            return;
        }
        self.settling = 0;
        self.state = terminal;
    }
}

/**
 * Stage one exchange. A failed stop action also invalidates the batch.
 */
fn prepare_batch<A: MotionExecution, B: MotionExecution>(
    pair: &mut Composite<A, B>,
    sample: &mut Sample,
    next: &mut Sample,
    count: usize,
    period: Duration,
) -> Result<(), &'static str> {
    if count != pair.ownership.axis_count() {
        return Err("AXIS_COUNT");
    }
    if period.is_zero() {
        return Err("CYCLE_PERIOD");
    }
    prepare_child(&mut pair.first, pair.assignments[0], sample, next, period)?;
    reconcile(pair, sample);
    if pair.state == Execution::Faulted {
        return Err(pair.fault.unwrap_or("MOTION_FAULT"));
    }
    prepare_child(&mut pair.second, pair.assignments[1], sample, next, period)?;
    reconcile(pair, sample);
    if pair.state == Execution::Faulted {
        return Err(pair.fault.unwrap_or("MOTION_FAULT"));
    }
    Ok(())
}

/**
 * Faulted during preparation invalidates the batch. Faulted after settling
 * a braking command leaves a stationary reference that the peer may hold.
 */
fn prepare_child<E: MotionExecution>(
    child: &mut E,
    axes: AxisOwnership,
    sample: &mut Sample,
    next: &mut Sample,
    period: Duration,
) -> Result<(), &'static str> {
    if !child.status().0.active() {
        return Ok(());
    }
    let mut scratch = sample.snapshot();
    // Lend the same preallocated acquisition to each child in turn.
    std::mem::swap(&mut sample.inputs, &mut scratch.inputs);
    child.prepare(&mut scratch, axes.axis_count(), period);
    std::mem::swap(&mut sample.inputs, &mut scratch.inputs);
    if let (Execution::Faulted, code) = child.status() {
        return Err(code.unwrap_or("MOTION_FAULT"));
    }
    for axis in axes.indices() {
        let point = scratch.command[axis];
        if !valid_setpoint(point) {
            return Err("INVALID_SETPOINT");
        }
        next.command[axis] = point;
    }
    next.underruns += scratch.underruns - sample.underruns;
    Ok(())
}

/**
 * First observed fault wins, in declaration order within a phase. A child
 * already braking must keep its own stop profile and feedback timeout.
 */
fn reconcile<A: MotionExecution, B: MotionExecution>(pair: &mut Composite<A, B>, sample: &Sample) {
    use Execution::*;
    let (first_state, first_fault) = pair.first.status();
    let (second_state, second_fault) = pair.second.status();
    pair.fault = pair.fault.or(first_fault).or(second_fault);
    if pair.fault.is_some() || pair.state == Stopping {
        if first_state.active() && first_state != Stopping {
            pair.first.apply(Action::Stop, sample);
        }
        if second_state.active() && second_state != Stopping {
            pair.second.apply(Action::Stop, sample);
        }
        pair.state = Stopping;
        failed_action(pair, [first_state, second_state]);
    }
}

/**
 * An action failure cannot authorize holding a previously moving command.
 */
fn failed_action<A: MotionExecution, B: MotionExecution>(
    pair: &mut Composite<A, B>,
    before: [Execution; 2],
) -> bool {
    for (previous, (state, code)) in before
        .into_iter()
        .zip([pair.first.status(), pair.second.status()])
    {
        if previous != Execution::Faulted && state == Execution::Faulted {
            pair.state = Execution::Faulted;
            pair.fault = Some(code.unwrap_or("MOTION_FAULT"));
            return true;
        }
    }
    false
}
