//! Single-use timed traversal of an already mapped, reversible path.

use super::{
    Generator, Reactive, ReactivePath,
    control::{Authority, Scale, required_input},
    path::MappedPath,
};
use crate::{CycleContext, Error};
use boundless_runtime::ReactivePathError;
use std::time::Duration;

pub(crate) use boundless_sdk::{
    InfeasibleRetractionPolicy, PeriodicRetractionConfig, RetractionDestination, RetractionStatus,
    TraversalConfig as TimedTraversalConfig, TraversalOutcome, TraversalPhase, TraversalStatus,
};

pub(crate) struct TimedTraversal<'a> {
    channel: usize,
    scale: Scale,
    limit: Duration,
    periodic: Option<PeriodicRetractionConfig>,
    return_velocity: f64,
    length: f64,
    status: TraversalStatus,
    output: Option<&'a mut TraversalStatus>,
}

/// Controller operations for a periodic retraction policy.
pub(crate) trait RetractionPolicyExt {
    /**
     * Resolve the nominal lower bound from the trigger position.
     */
    fn target(&self, trigger: f64) -> Result<f64, &'static str>;
    /**
     * Apply the lower bound to the tracker or apply the configured fallback.
     */
    fn start(
        &self,
        motion: &mut MappedPath,
        trigger: f64,
    ) -> Result<RetractionStatus, &'static str>;
    /**
     * Charge a period and report whether retraction is due.
     */
    fn due(&self, elapsed: &mut Duration, period: Duration) -> bool;
    /**
     * Check retraction settings against the logical cycle period.
     */
    fn validate(self, period: Duration) -> Result<(), Error>;
}

impl RetractionPolicyExt for PeriodicRetractionConfig {
    /**
     * Measure once from the last reactive reference, before any braking.
     * Reject a positive displacement lost to rounding at this scale.
     */
    fn target(&self, trigger: f64) -> Result<f64, &'static str> {
        match self.destination {
            RetractionDestination::Origin => Ok(0.),
            RetractionDestination::Distance(distance) if distance >= trigger => Ok(0.),
            RetractionDestination::Distance(distance) => {
                let target = trigger - distance;
                if target > 0. && target < trigger {
                    Ok(target)
                } else {
                    Err("RETRACTION_NUMERICAL")
                }
            }
        }
    }

    /**
     * Only an infeasible stop can opt into a full return. The tracker
     * remains unrestricted on rejection, including in the fault branch.
     */
    fn start(
        &self,
        motion: &mut MappedPath,
        trigger: f64,
    ) -> Result<RetractionStatus, &'static str> {
        let nominal = self.target(trigger)?;
        let fallback = if nominal == 0. {
            false
        } else {
            match motion.try_set_lower_bound(nominal) {
                Ok(()) => false,
                Err(ReactivePathError::InfeasibleLowerBound) => match self.infeasible {
                    InfeasibleRetractionPolicy::Fault => return Err("RETRACTION_INFEASIBLE"),
                    InfeasibleRetractionPolicy::ReturnToOrigin => true,
                },
                Err(ReactivePathError::InvalidLowerBound) => return Err("RETRACTION_INVALID"),
                Err(_) => return Err("RETRACTION_NUMERICAL"),
            }
        };
        Ok(RetractionStatus {
            trigger,
            nominal,
            effective: if fallback { 0. } else { nominal },
            fallback,
            dwell_complete: false,
        })
    }

    /**
     * Charge one successful reactive step and test the temporary deadline.
     */
    fn due(&self, elapsed: &mut Duration, period: Duration) -> bool {
        *elapsed = charge(*elapsed, period);
        *elapsed >= self.interval
    }

    /**
     * Accept partial ticks only if the next whole period fits in Duration.
     * Nanosecond counts for any two Durations fit comfortably in u128.
     */
    fn validate(self, period: Duration) -> Result<(), Error> {
        let tick = period.as_nanos();
        if matches!(self.destination, RetractionDestination::Distance(d) if !d.is_finite() || d <= 0.)
            || tick == 0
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

/// Controller validation for traversal configuration.
pub(crate) trait TraversalConfigExt {
    /**
     * Validate the configuration and construct directional velocity scales.
     */
    fn scale(self, period: Duration) -> Result<Scale, Error>;
}

impl TraversalConfigExt for TimedTraversalConfig {
    /**
     * Validate the logical budget and all velocity magnitudes at setup.
     */
    fn scale(self, period: Duration) -> Result<Scale, Error> {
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
     * Prepare a traversal and copy its final status to the caller on drop.
     */
    pub(crate) fn with_timed_traversal(
        self,
        config: TimedTraversalConfig,
        status: &mut TraversalStatus,
    ) -> Result<Reactive<MappedPath, TimedTraversal<'_>>, Error> {
        self.prepare_traversal(config, Some(status))
    }

    /**
     * Prepare a traversal whose observation is owned by the worker.
     */
    pub(crate) fn with_owned_traversal(
        self,
        config: TimedTraversalConfig,
    ) -> Result<Reactive<MappedPath, TimedTraversal<'static>>, Error> {
        self.prepare_traversal(config, None)
    }

    /**
     * Validate the configuration and bind its process channel to the tracker.
     * An optional output receives the final status when the source is dropped.
     */
    fn prepare_traversal<'a>(
        self,
        config: TimedTraversalConfig,
        output: Option<&'a mut TraversalStatus>,
    ) -> Result<Reactive<MappedPath, TimedTraversal<'a>>, Error> {
        let policy = TimedTraversal {
            channel: config.channel,
            scale: config.scale(self.period)?,
            periodic: config.periodic,
            limit: config.max_duration,
            return_velocity: config.return_velocity,
            length: self.motion.length,
            status: TraversalStatus::default(),
            output: None,
        };
        let mut source = self.bind_input(config.channel, policy)?;
        source.input.output = output;
        Ok(source)
    }
}

impl Drop for TimedTraversal<'_> {
    /**
     * Copy the final observation to the legacy output slot when present.
     */
    fn drop(&mut self) {
        if let Some(output) = self.output.as_deref_mut() {
            *output = self.status;
        }
    }
}

/**
 * Count whole logical periods. Saturation keeps even Duration::MAX finite.
 */
pub(crate) fn charge(elapsed: Duration, period: Duration) -> Duration {
    elapsed.saturating_add(period)
}

impl Authority<MappedPath> for TimedTraversal<'_> {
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
    fn request(
        &mut self,
        motion: &mut MappedPath,
        context: CycleContext<'_>,
        _: f64,
    ) -> Result<f64, &'static str> {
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
                let retraction = self.status.retraction.as_mut().ok_or("TRAVERSAL_STATE")?;
                if retraction.effective > 0. {
                    motion.clear_lower_bound();
                }
                retraction.dwell_complete = true;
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
    fn advanced(&mut self, motion: &mut MappedPath, period: Duration) -> Result<(), &'static str> {
        let state = motion.state();
        let at_rest = state.velocity == 0. && state.acceleration == 0.;
        let status = &mut self.status;
        if status.phase == TraversalPhase::Dwell {
            status.dwell_elapsed = charge(status.dwell_elapsed, period);
            return Ok(());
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
                return Ok(());
            }
            status.phase = if status.outcome.is_some() {
                TraversalPhase::Returning
            } else {
                let policy = self.periodic.ok_or("TRAVERSAL_STATE")?;
                status.retraction = Some(policy.start(motion, state.position)?);
                TraversalPhase::PeriodicReturning
            };
        }
        // A resume probe has no new validated input or exchanged reference.
        if !period.is_zero() && at_rest && motion.at_lower_bound() {
            status.phase = match status.phase {
                TraversalPhase::Returning => TraversalPhase::Completed,
                TraversalPhase::PeriodicReturning => {
                    let retraction = status.retraction.as_mut().ok_or("TRAVERSAL_STATE")?;
                    // A local floor can round up when projected onto the global path.
                    if retraction.effective > 0. && state.position >= retraction.trigger {
                        return Err("RETRACTION_NUMERICAL");
                    }
                    retraction.effective = state.position;
                    TraversalPhase::Settling
                }
                other => other,
            };
        }
        Ok(())
    }

    /**
     * Wait for the worker to exchange and confirm the stationary reference.
     */
    fn awaiting_reference(&self) -> bool {
        self.status.phase == TraversalPhase::Settling
    }

    /**
     * Start holding at the confirmed reference. The next valid request can
     * immediately resume for zero dwell, using that exchange's input.
     */
    fn confirm_reference(&mut self) {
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
        self.input.status
    }
}

impl Reactive<MappedPath, TimedTraversal<'_>> {
    /**
     * Only the sequence may enter a prepared path from a settled common
     * origin. A retry requires an acknowledged timeout at scalar rest.
     * Keep the tracker and its command batch intact.
     */
    pub(super) fn begin_sequence_attempt(&mut self, composed: bool) -> bool {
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
        self.input.status = TraversalStatus::default();
        self.input.begin();
        self.target = 0.;
        self.composed = composed;
        self.state = Execution::Running;
        true
    }
}
