//! Single-use timed traversal of an already mapped, reversible path.

use super::{
    Reactive, ReactivePath,
    control::{Authority, Scale, required_input},
    path::MappedPath,
};
use crate::{CycleContext, Error};
use boundless_runtime::OnlineMotionState;
use std::time::Duration;

#[derive(Clone, Copy, Debug)]
pub(crate) struct PeriodicRetractionConfig {
    pub interval: Duration,
    pub dwell: Duration,
    pub return_velocity: f64,
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct TimedTraversalConfig {
    pub periodic: Option<PeriodicRetractionConfig>,
    pub channel: usize,
    pub max_duration: Duration,
    pub max_advance_velocity: f64,
    pub max_retract_velocity: f64,
    pub return_velocity: f64,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum TraversalPhase {
    #[default]
    Idle,
    Reactive,
    PeriodicReturning,
    Settling,
    Dwell,
    Returning,
    Completed,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum TraversalOutcome {
    ReachedEnd,
    TimedOut,
}

/**
 * Caller-owned result retained after the worker releases its source.
 * Phase describes the generated reference. CNC state separately confirms
 * feedback settlement and reports interruptions or faults.
 */
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct TraversalStatus {
    pub phase: TraversalPhase,
    pub outcome: Option<TraversalOutcome>,
    pub elapsed: Duration,
    pub periodic_elapsed: Duration,
    pub dwell_elapsed: Duration,
}

pub(crate) struct TimedTraversal<'a> {
    channel: usize,
    scale: Scale,
    limit: Duration,
    periodic: Option<PeriodicRetractionConfig>,
    return_velocity: f64,
    length: f64,
    status: &'a mut TraversalStatus,
}

impl PeriodicRetractionConfig {
    /**
     * Charge one successful reactive step and test the temporary deadline.
     */
    pub(crate) fn due(&self, elapsed: &mut Duration, period: Duration) -> bool {
        *elapsed = charge(*elapsed, period);
        *elapsed >= self.interval
    }

    /**
     * Accept partial ticks only if the next whole period fits in Duration.
     * Nanosecond counts for any two Durations fit comfortably in u128.
     */
    fn validate(self, period: Duration) -> Result<(), Error> {
        let tick = period.as_nanos();
        if tick == 0
            || self.interval.is_zero()
            || !self.return_velocity.is_finite()
            || self.return_velocity <= 0.
            || [self.interval, self.dwell].into_iter().any(|duration| {
                duration.as_nanos().div_ceil(tick) > Duration::MAX.as_nanos() / tick
            })
        {
            return Err(Error::Configuration);
        }
        Ok(())
    }
}

impl TimedTraversalConfig {
    /**
     * Validate the logical budget and all velocity magnitudes at setup.
     */
    pub(super) fn scale(self, period: Duration) -> Result<Scale, Error> {
        if self.max_duration.is_zero()
            || !self.return_velocity.is_finite()
            || self.return_velocity <= 0.
        {
            return Err(Error::Configuration);
        }
        if let Some(policy) = self.periodic {
            policy.validate(period)?;
        }
        Scale::new(self.max_advance_velocity, self.max_retract_velocity)
    }
}

impl TimedTraversal<'_> {
    /**
     * A sequence requires a healthy input through the settling exchange.
     */
    pub(super) fn external(&self, inputs: &crate::ProcessInputs) -> Result<f64, &'static str> {
        self.scale.velocity(required_input(inputs, self.channel)?)
    }
}

impl ReactivePath {
    /**
     * Bind external demand and programmed return to the same tracker.
     * Reserve the output slot only after all setup checks have succeeded.
     */
    pub(crate) fn with_timed_traversal(
        self,
        config: TimedTraversalConfig,
        status: &mut TraversalStatus,
    ) -> Result<Reactive<MappedPath, TimedTraversal<'_>>, Error> {
        let policy = TimedTraversal {
            channel: config.channel,
            scale: config.scale(self.period)?,
            periodic: config.periodic,
            limit: config.max_duration,
            return_velocity: config.return_velocity,
            length: self.motion.length,
            status,
        };
        let source = self.bind_input(config.channel, policy)?;
        *source.input.status = TraversalStatus::default();
        Ok(source)
    }
}

/**
 * Count whole logical periods. Saturation keeps even Duration::MAX finite.
 */
pub(crate) fn charge(elapsed: Duration, period: Duration) -> Duration {
    elapsed.saturating_add(period)
}

impl Authority for TimedTraversal<'_> {
    type Start = ();
    const SINGLE_RUN: bool = true;

    /**
     * Activation carries no velocity.
     */
    fn initial(_: &()) -> f64 {
        0.
    }

    /**
     * Only the first activation starts the timer. Resume keeps the phase.
     */
    fn begin(&mut self) {
        if self.status.phase == TraversalPhase::Idle {
            self.status.phase = TraversalPhase::Reactive;
        }
    }

    /**
     * Even during programmed return the channel must remain healthy.
     * No demand can redirect a returning tracker.
     */
    fn request(&mut self, context: CycleContext<'_>, _: f64) -> Result<f64, &'static str> {
        let external = self.external(context.inputs)?;
        match self.status.phase {
            TraversalPhase::Reactive => Ok(external),
            TraversalPhase::PeriodicReturning => {
                Ok(-self.periodic.ok_or("TRAVERSAL_STATE")?.return_velocity)
            }
            TraversalPhase::Settling => Ok(0.),
            TraversalPhase::Dwell => {
                if self.status.dwell_elapsed < self.periodic.ok_or("TRAVERSAL_STATE")?.dwell {
                    return Ok(0.);
                }
                self.status.periodic_elapsed = Duration::ZERO;
                self.status.dwell_elapsed = Duration::ZERO;
                self.status.phase = TraversalPhase::Reactive;
                Ok(external)
            }
            TraversalPhase::Returning => Ok(-self.return_velocity),
            _ => Err("START_REJECTED"),
        }
    }

    /**
     * Charge only a successful Running step. Test the resulting terminal
     * reference before expiry, even on the last permitted period. The last
     * command must still be exchanged before execution can settle.
     */
    fn advanced(&mut self, state: OnlineMotionState, period: Duration) {
        let at_rest = state.velocity == 0. && state.acceleration == 0.;
        let status = &mut self.status;
        if status.phase == TraversalPhase::Dwell {
            status.dwell_elapsed = charge(status.dwell_elapsed, period);
            return;
        }
        if status.phase == TraversalPhase::Reactive {
            status.elapsed = charge(status.elapsed, period);
            let due = self
                .periodic
                .as_ref()
                .is_some_and(|policy| policy.due(&mut status.periodic_elapsed, period));
            if at_rest && state.position == self.length {
                status.outcome = Some(TraversalOutcome::ReachedEnd);
            } else if status.elapsed >= self.limit {
                status.outcome = Some(TraversalOutcome::TimedOut);
            } else if !due {
                return;
            }
            status.phase = if status.outcome.is_some() {
                TraversalPhase::Returning
            } else {
                TraversalPhase::PeriodicReturning
            };
        }
        // A resume probe has no new validated input or exchanged reference.
        if !period.is_zero() && at_rest && state.position == 0. {
            status.phase = match status.phase {
                TraversalPhase::Returning => TraversalPhase::Completed,
                TraversalPhase::PeriodicReturning => TraversalPhase::Settling,
                other => other,
            };
        }
    }

    /**
     * Wait for the worker to exchange and confirm the stationary origin.
     */
    fn awaiting_origin(&self) -> bool {
        self.status.phase == TraversalPhase::Settling
    }

    /**
     * Start holding at the confirmed origin. The next valid request can
     * immediately resume for zero dwell, using that exchange's input.
     */
    fn confirm_origin(&mut self) {
        self.status.phase = TraversalPhase::Dwell;
    }

    /**
     * A terminal reference holds indefinitely without another activation.
     */
    fn complete(&self) -> bool {
        self.status.phase == TraversalPhase::Completed
    }

    /**
     * Never replay a target across a lifecycle interruption.
     */
    fn suspend(&mut self, target: &mut f64) {
        *target = 0.;
    }
}

impl Reactive<MappedPath, TimedTraversal<'_>> {
    /**
     * Read the current logical progress without waiting for worker teardown.
     */
    pub(crate) fn traversal_status(&self) -> TraversalStatus {
        *self.input.status
    }
}

impl Reactive<MappedPath, TimedTraversal<'_>> {
    /**
     * Only the sequence may enter a prepared path from a settled common
     * origin. A retry requires an acknowledged timeout at scalar rest.
     * Keep the tracker and its command batch intact.
     */
    pub(super) fn begin_sequence_attempt(&mut self, composed: bool) -> bool {
        use super::Generator;
        use crate::Execution;
        let state = self.motion.state();
        let fresh =
            self.state == Execution::Empty && self.input.status.phase == TraversalPhase::Idle;
        let retry = self.state == Execution::Completed
            && self.input.complete()
            && self.input.status.outcome == Some(TraversalOutcome::TimedOut);
        if !(fresh || retry)
            || self.fault.is_some()
            || state.position != 0.
            || state.velocity != 0.
            || state.acceleration != 0.
        {
            self.state = Execution::Faulted;
            self.fault = Some(self.fault.unwrap_or("TRAVERSAL_STATE"));
            return false;
        }
        *self.input.status = TraversalStatus::default();
        self.input.begin();
        self.target = 0.;
        self.composed = composed;
        self.state = Execution::Running;
        true
    }
}
