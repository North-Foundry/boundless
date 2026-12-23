//! Single-axis velocity requests owned by the cyclic worker.

use super::{Action, MotionExecution, Sample};
use crate::{
    AxisOwnership, AxisOwnershipError, CycleContext, DriveState, Error, Execution, Limits,
    MotionOutput, MotionSource, Setpoint, machine::MAX_AXES,
};
use boundless_runtime::OnlineMotion;
use std::time::Duration;

#[cfg(test)]
mod tests;

/**
 * Generate one axis and hold every other command at its initial reference.
 * The axis index is resolved once in configured machine order.
 */
pub(crate) struct Reactive {
    axis: usize,
    ownership: AxisOwnership,
    period: Duration,
    motion: OnlineMotion,
    commands: [Setpoint; MAX_AXES],
    target: f64,
    state: Execution,
    fault: Option<&'static str>,
    settling: usize,
    composed: bool,
    input: VelocityInput,
}

/**
 * Only one input authority is selected during startup. Direct worker
 * fixtures without a controller use ordinary actions alone.
 */
#[derive(Default)]
enum VelocityInput {
    #[default]
    Commands,
    Software(crate::velocity_stream::Reader),
    Process(usize),
}

impl Reactive {
    /**
     * Seed from the stationary command established by Owner::initialize.
     * Feedback must agree, but measurement noise must never move the origin.
     */
    pub(crate) fn new(
        axis: usize,
        count: usize,
        limits: Limits,
        sample: &Sample,
    ) -> Result<Self, Error> {
        let ownership = AxisOwnership::new(count, &[axis]).map_err(|_| Error::Configuration)?;
        if !sample.settled(count)
            || sample.feedback[..count]
                .iter()
                .any(|drive| drive.state != DriveState::Enabled || drive.velocity != 0.)
        {
            return Err(Error::Configuration);
        }
        Self::from_reference(axis, ownership, limits, sample)
    }

    /**
     * Bind a process channel or create the software mailbox before startup.
     */
    pub(crate) fn connect(
        &mut self,
        channel: Option<usize>,
    ) -> Option<std::sync::Arc<crate::velocity_stream::Mailbox>> {
        if let Some(channel) = channel {
            self.input = VelocityInput::Process(channel);
            return None;
        }
        let (reader, mailbox) = crate::velocity_stream::Reader::channel();
        self.input = VelocityInput::Software(reader);
        Some(mailbox)
    }

    /**
     * A suspended stream cannot supply a retained resume target.
     */
    pub(crate) fn close_stream(&mut self) {
        if let VelocityInput::Software(input) = &mut self.input
            && input.close()
        {
            self.target = 0.;
        }
    }

    /** Rebuild all integrator state from a settled command, without feedback noise. */
    pub(crate) fn restart(&mut self, limits: Limits, sample: &Sample) -> Result<Self, Error> {
        let mut next = Self::from_reference(self.axis, self.ownership, limits, sample)?;
        next.input = std::mem::take(&mut self.input);
        Ok(next)
    }

    /** A zero crossing with residual acceleration cannot finish the run. */
    pub(crate) fn idle(&self) -> bool {
        let reference = self.motion.state();
        self.state == Execution::Running
            && self.target == 0.
            && reference.velocity == 0.
            && reference.acceleration == 0.
    }

    fn from_reference(
        axis: usize,
        ownership: AxisOwnership,
        limits: Limits,
        sample: &Sample,
    ) -> Result<Self, Error> {
        let motion = limits
            .online_motion(sample.command[axis].position)
            .map_err(|_| Error::Configuration)?;
        Ok(Self {
            axis,
            ownership,
            period: limits.cycle,
            motion,
            commands: sample.command,
            target: 0.,
            state: Execution::Empty,
            fault: None,
            settling: 0,
            composed: false,
            input: VelocityInput::Commands,
        })
    }
}

impl MotionSource for Reactive {
    /**
     * Only the selected machine slot belongs to the generator, even at rest.
     */
    fn axis_ownership(&self, axis_count: usize) -> Result<AxisOwnership, AxisOwnershipError> {
        if axis_count != self.ownership.axis_count() {
            return Err(AxisOwnershipError::AxisCountMismatch);
        }
        Ok(self.ownership)
    }

    /**
     * Advance exactly once at the configured period. A zero target while
     * running remains receptive to the next request. Braking overrides it.
     */
    fn evaluate(&mut self, context: CycleContext<'_>) -> MotionOutput<'_> {
        let count = self.ownership.axis_count();
        if context.feedback.len() != count {
            return MotionOutput::Fault("AXIS_COUNT");
        }
        if context.period != self.period {
            return MotionOutput::Fault("CYCLE_PERIOD");
        }
        let target = match context.state {
            Execution::Running => {
                match &mut self.input {
                    VelocityInput::Commands => {}
                    VelocityInput::Software(input) => input.sample(&mut self.target),
                    VelocityInput::Process(channel) => {
                        self.target = context.inputs.numeric[*channel]
                            .filter(|value| value.is_finite())
                            .unwrap_or(0.);
                    }
                }
                self.target
            }
            Execution::Pausing | Execution::Stopping => 0.,
            _ => return MotionOutput::Pending,
        };
        let Ok(reference) = self.motion.tick(target, context.period) else {
            return MotionOutput::Fault("ONLINE_MOTION_FAILURE");
        };
        self.commands[self.axis] = Setpoint {
            position: reference.position,
            velocity: reference.velocity,
        };
        MotionOutput::Command(&self.commands[..count])
    }
}

impl MotionExecution for Reactive {
    type Start = f64;

    /**
     * A rejected request remains latched throughout controlled braking.
     */
    fn status(&self) -> (Execution, Option<&'static str>) {
        (self.state, self.fault)
    }

    /**
     * The peer owns its settling timeout and may still be moving.
     */
    fn start_composed(&mut self, input: f64, sample: &Sample) {
        self.composed = true;
        self.apply(Action::Start(input), sample);
    }

    /**
     * Reject invalid activation before a peer moves. Live updates still brake.
     */
    fn validate_start(&self, target: &f64, sample: &Sample) -> Result<(), &'static str> {
        if self.state == Execution::Empty {
            let count = self.ownership.axis_count();
            if !sample.settled(count) || sample.command[..count] != self.commands[..count] {
                return Err("UNSETTLED_REFERENCE");
            }
            if !target.is_finite() {
                return Err("INVALID_REQUEST");
            }
        }
        Ok(())
    }

    /**
     * Update a signed target without resetting the generator. Finite requests
     * saturate in OnlineMotion. Non-finite requests force a controlled stop.
     * Neither a new target nor repeated stops can cancel braking.
     */
    fn apply(&mut self, action: Action<f64>, sample: &Sample) {
        match action {
            Action::Start(target)
                if matches!(
                    self.state,
                    Execution::Empty | Execution::Stopped | Execution::Running
                ) =>
            {
                let count = self.ownership.axis_count();
                if self.state != Execution::Running
                    && (!sample.settled(count) || sample.command[..count] != self.commands[..count])
                {
                    self.fault = Some("UNSETTLED_REFERENCE");
                    self.state = Execution::Faulted;
                } else if !target.is_finite() {
                    self.fault = Some("INVALID_REQUEST");
                    self.state = Execution::Stopping;
                } else {
                    self.target = target;
                    self.state = Execution::Running;
                }
            }
            Action::Pause if self.state == Execution::Running => self.state = Execution::Pausing,
            Action::Resume if self.state == Execution::Paused => self.state = Execution::Running,
            Action::Stop if self.state.active() => self.state = Execution::Stopping,
            _ => return,
        }
        if self.state == Execution::Running {
            if let VelocityInput::Software(input) = &mut self.input {
                input.begin();
            }
        } else {
            self.close_stream();
        }
    }

    /**
     * Commit a full setpoint batch only after a successful evaluation.
     * Numerical failure terminates the worker before another bus exchange.
     */
    fn prepare(&mut self, sample: &mut Sample, count: usize, period: Duration) {
        if let MotionOutput::Fault(code) = sample.prepare_motion(self, count, period, self.state) {
            self.fault = Some(code);
            self.state = Execution::Faulted;
        }
    }

    /**
     * Start the feedback timeout only once the generated axis is at rest.
     * A zero crossing with nonzero acceleration is still moving.
     */
    fn settle(&mut self, sample: &Sample, count: usize, seconds: f64) {
        if !matches!(self.state, Execution::Pausing | Execution::Stopping) {
            return;
        }
        let reference = self.motion.state();
        if reference.velocity != 0. || reference.acceleration != 0. {
            return;
        }
        let settled = if self.composed {
            sample.settled_axes(self.ownership.indices())
        } else {
            sample.settled(count)
        };
        if !settled {
            self.settling += 1;
            if self.settling as f64 * seconds < 2. {
                return;
            }
            self.fault = Some("SETTLE_TIMEOUT");
        }
        self.settling = 0;
        self.state = if self.fault.is_some() {
            Execution::Faulted
        } else if self.state == Execution::Pausing {
            Execution::Paused
        } else {
            Execution::Stopped
        };
    }
}
