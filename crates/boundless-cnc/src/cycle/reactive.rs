//! Signed velocity requests owned by the cyclic worker.

use super::{Action, MotionExecution, Sample};
use crate::{
    AxisOwnership, AxisOwnershipError, CycleContext, DriveState, Error, Execution, Limits,
    MotionOutput, MotionSource, Setpoint, machine::MAX_AXES,
};
use boundless_runtime::{OnlineMotion, OnlineMotionState};

pub(crate) mod control;
mod finite;
pub(crate) use finite::FinitePath;
pub(crate) mod observation;
pub(crate) mod sequence;
pub(crate) mod traversal;
use control::{Authority, Cyclic, VelocityInput};
mod path;
pub(crate) use path::{PathStatus, ReactivePath};
use std::time::Duration;

#[cfg(test)]
mod tests;

/**
 * Share input authority and lifecycle across statically selected generators.
 */
pub(crate) struct Reactive<G = SingleAxis, I = VelocityInput> {
    ownership: AxisOwnership,
    period: Duration,
    motion: G,
    commands: [Setpoint; MAX_AXES],
    target: f64,
    state: Execution,
    fault: Option<&'static str>,
    settling: usize,
    composed: bool,
    input: I,
    numeric_channels: usize,
}

/** Prepared machine mapping and scalar dynamics for one velocity source. */
pub(crate) trait Generator {
    /** Scalar reference used for coordinated settling. */
    fn state(&self) -> OnlineMotionState;

    /** Update owned slots only. */
    fn advance(
        &mut self,
        target: f64,
        period: Duration,
        commands: &mut [Setpoint; MAX_AXES],
    ) -> Result<(), &'static str>;

    /** A bounded path may require a particular origin on activation. */
    fn accepts_start(&self, _feedback: &[crate::Feedback]) -> bool {
        true
    }
}

pub(crate) struct SingleAxis {
    axis: usize,
    tracker: OnlineMotion,
}

impl Generator for SingleAxis {
    /** Read the sole axis directly. */
    fn state(&self) -> OnlineMotionState {
        self.tracker.state()
    }

    /** Advance the standalone velocity tracker once. */
    fn advance(
        &mut self,
        target: f64,
        period: Duration,
        commands: &mut [Setpoint; MAX_AXES],
    ) -> Result<(), &'static str> {
        let reference = self
            .tracker
            .tick(target, period)
            .map_err(|_| "ONLINE_MOTION_FAILURE")?;
        commands[self.axis] = Setpoint {
            position: reference.position,
            velocity: reference.velocity,
        };
        Ok(())
    }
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

    /** Rebuild all integrator state from a settled command, without feedback noise. */
    pub(crate) fn restart(&mut self, limits: Limits, sample: &Sample) -> Result<Self, Error> {
        let mut next = Self::from_reference(self.motion.axis, self.ownership, limits, sample)?;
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

    /** Restore the one-axis tracker at its retained stationary position. */
    fn from_reference(
        axis: usize,
        ownership: AxisOwnership,
        limits: Limits,
        sample: &Sample,
    ) -> Result<Self, Error> {
        let motion = limits
            .online_motion(sample.command[axis].position)
            .map_err(|_| Error::Configuration)?;
        Ok(Self::seed(
            SingleAxis {
                axis,
                tracker: motion,
            },
            ownership,
            limits.cycle,
            sample,
        ))
    }
}

impl<G> Reactive<G> {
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
        <VelocityInput as Authority<G>>::suspend(&mut self.input, &mut self.target);
    }

    /**
     * Select a single required numeric channel and a bounded stateful law
     * before activation. Only explicit unit starts can activate this source.
     * The law must never block, allocate, perform I/O or panic.
     */
    pub(crate) fn with_control<F>(
        self,
        channel: usize,
        update: F,
    ) -> Result<Reactive<G, Cyclic<F>>, Error>
    where
        F: FnMut(f64, CycleContext<'_>) -> Result<f64, &'static str>,
    {
        self.bind_input(channel, Cyclic { channel, update })
    }

    /**
     * Check exclusive input authority before reserving any result slots.
     */
    fn check_binding(&self, channel: usize) -> Result<(), Error> {
        if channel >= self.numeric_channels
            || self.state != Execution::Empty
            || !matches!(self.input, VelocityInput::Commands)
        {
            return Err(Error::Configuration);
        }
        Ok(())
    }

    /**
     * Commit a prepared controller only to an unused command source.
     */
    fn bind_input<I>(self, channel: usize, input: I) -> Result<Reactive<G, I>, Error> {
        self.check_binding(channel)?;
        Ok(Reactive::prepared(
            self.motion,
            self.ownership,
            self.period,
            self.commands,
            self.numeric_channels,
            input,
        ))
    }

    /** Hold the entire stationary batch until the first request. */
    fn seed(motion: G, ownership: AxisOwnership, period: Duration, sample: &Sample) -> Self {
        Self::prepared(
            motion,
            ownership,
            period,
            sample.command,
            sample.inputs.channels().numeric,
            VelocityInput::Commands,
        )
    }
}

impl<G, I> Reactive<G, I> {
    /**
     * Initialize a stationary source with exactly one velocity authority.
     */
    fn prepared(
        motion: G,
        ownership: AxisOwnership,
        period: Duration,
        commands: [Setpoint; MAX_AXES],
        numeric_channels: usize,
        input: I,
    ) -> Self {
        Self {
            ownership,
            period,
            motion,
            commands,
            target: 0.,
            state: Execution::Empty,
            fault: None,
            settling: 0,
            composed: false,
            numeric_channels,
            input,
        }
    }
}

impl<G: Generator, I> Reactive<G, I> {
    /** A fresh activation must agree with the complete retained command. */
    fn ready(&self, sample: &Sample) -> bool {
        let count = self.ownership.axis_count();
        sample.settled(count)
            && sample.command[..count] == self.commands[..count]
            && self.motion.accepts_start(&sample.feedback[..count])
    }
}

impl<G: Generator, I: Authority<G>> MotionSource for Reactive<G, I> {
    /**
     * The generator retains its selected machine slots, even at rest.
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
        if self.input.complete() {
            return MotionOutput::Completed;
        }
        let target = match context.state {
            Execution::Running => {
                match self.input.request(&mut self.motion, context, self.target) {
                    Ok(value) => self.target = value,
                    Err(code) => {
                        self.fault = Some(code);
                        self.state = Execution::Stopping;
                        self.target = 0.;
                    }
                }
                self.target
            }
            Execution::Pausing | Execution::Stopping => 0.,
            _ => return MotionOutput::Pending,
        };
        if let Err(code) = self
            .motion
            .advance(target, context.period, &mut self.commands)
        {
            return MotionOutput::Fault(code);
        }
        if I::SINGLE_RUN
            && context.state == Execution::Running
            && self.fault.is_none()
            && let Err(code) = self.input.advanced(&mut self.motion, context.period)
        {
            // The trigger tick already produced a valid reference. Exchange it
            // once, then brake through the usual controlled-stop lifecycle.
            self.fault = Some(code);
            self.state = Execution::Stopping;
            self.target = 0.;
        }
        MotionOutput::Command(&self.commands[..count])
    }
}

impl<G: Generator, I: Authority<G>> MotionExecution for Reactive<G, I> {
    type Start = I::Start;

    /**
     * A rejected request remains latched throughout controlled braking.
     */
    fn status(&self) -> (Execution, Option<&'static str>) {
        (self.state, self.fault)
    }

    /**
     * The peer owns its settling timeout and may still be moving.
     */
    fn start_composed(&mut self, input: Self::Start, sample: &Sample) {
        self.composed = true;
        self.apply(Action::Start(input), sample);
    }

    /**
     * Reject invalid activation before a peer moves. Live updates still brake.
     */
    fn validate_start(&self, target: &Self::Start, sample: &Sample) -> Result<(), &'static str> {
        if matches!(self.state, Execution::Empty | Execution::Stopped) {
            if !self.ready(sample) {
                return Err("UNSETTLED_REFERENCE");
            }
            if !I::initial(target).is_finite() {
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
    fn apply(&mut self, action: Action<Self::Start>, sample: &Sample) {
        match action {
            Action::Start(_) if I::SINGLE_RUN && self.state != Execution::Empty => return,
            Action::Start(target)
                if matches!(
                    self.state,
                    Execution::Empty | Execution::Stopped | Execution::Running
                ) =>
            {
                let target = I::initial(&target);
                if self.state != Execution::Running && !self.ready(sample) {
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
            Action::Resume if self.state == Execution::Paused => {
                if I::SINGLE_RUN
                    && let Err(code) = self.input.advanced(&mut self.motion, Duration::ZERO)
                {
                    self.fault = Some(code);
                    self.state = Execution::Stopping;
                    return;
                }
                self.state = Execution::Running;
            }
            Action::Stop if self.state.active() => self.state = Execution::Stopping,
            _ => return,
        }
        if self.state == Execution::Running {
            self.input.begin();
        } else {
            self.input.suspend(&mut self.target);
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
        if self.state == Execution::Running
            && self.input.complete()
            && let Err(code) = self.input.validate_settlement(&sample.inputs)
        {
            self.fault = Some(code);
            self.state = Execution::Stopping;
        }
        let completing = self.state == Execution::Running && self.input.complete();
        let temporary = self.state == Execution::Running && self.input.awaiting_reference();
        if !temporary
            && !completing
            && !matches!(self.state, Execution::Pausing | Execution::Stopping)
        {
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
            self.fault.get_or_insert("SETTLE_TIMEOUT");
        }
        self.settling = 0;
        self.state = if self.fault.is_some() {
            Execution::Faulted
        } else if temporary {
            self.input.confirm_reference();
            Execution::Running
        } else if completing {
            Execution::Completed
        } else if self.state == Execution::Pausing {
            Execution::Paused
        } else {
            Execution::Stopped
        };
    }
}
