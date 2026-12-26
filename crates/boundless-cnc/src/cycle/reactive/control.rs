//! Statically selected velocity authority for a reactive source.

use crate::{CycleContext, Error};

use std::time::Duration;

/**
 * Nonnegative directional speeds in path units per second.
 */
#[derive(Clone, Copy, Debug)]
pub struct Scale {
    max_advance_velocity: f64,
    max_retract_velocity: f64,
}

impl Scale {
    /**
     * Validate the two independent full-scale magnitudes at setup.
     */
    pub fn new(max_advance_velocity: f64, max_retract_velocity: f64) -> Result<Self, Error> {
        if ![max_advance_velocity, max_retract_velocity]
            .into_iter()
            .all(|v| v.is_finite() && v >= 0.)
        {
            return Err(Error::Configuration);
        }
        Ok(Self {
            max_advance_velocity,
            max_retract_velocity,
        })
    }

    /**
     * Reject a corrupt demand before multiplication. A zero scale disables
     * only its direction and never changes the sign of a valid request.
     */
    pub fn velocity(self, demand: f64) -> Result<f64, &'static str> {
        if !(-1.0..=1.0).contains(&demand) {
            return Err("INVALID_INPUT");
        }
        Ok(demand
            * if demand >= 0. {
                self.max_advance_velocity
            } else {
                self.max_retract_velocity
            })
    }
}

/**
 * Only one input authority is selected during startup. Direct worker
 * fixtures without a controller use ordinary actions alone.
 */
#[derive(Default)]
pub(crate) enum VelocityInput {
    #[default]
    Commands,
    Software(crate::velocity_stream::Reader),
    Process(usize),
}

/**
 * Start payload and per-tick velocity belong to the same authority.
 */
pub(crate) trait Authority<G> {
    type Start;

    /**
     * Ordinary velocity sources can be restarted and never complete on their own.
     */
    const SINGLE_RUN: bool = false;

    /**
     * Observe the generated reference after an authorized step. Zero elapsed
     * time reconciles an endpoint reached while braking for Pause.
     */
    fn advanced(&mut self, _motion: &mut G, _elapsed: Duration) -> Result<(), &'static str> {
        Ok(())
    }

    /**
     * Signal that the final command is ready for feedback settlement.
     */
    fn complete(&self) -> bool {
        false
    }

    /**
     * Check any input required while a terminal reference settles.
     */
    fn validate_settlement(&self, _inputs: &crate::ProcessInputs) -> Result<(), &'static str> {
        Ok(())
    }

    /**
     * A nonterminal reference can also need confirmation from the drives.
     */
    fn awaiting_reference(&self) -> bool {
        false
    }

    /**
     * Acknowledge the exchanged reference without ending the active run.
     */
    fn confirm_reference(&mut self) {}

    /**
     * Supply the initial command before the first running evaluation.
     */
    fn initial(start: &Self::Start) -> f64;
    /**
     * Return a finite velocity or a fault requiring controlled braking.
     */
    fn request(
        &mut self,
        _motion: &mut G,
        context: CycleContext<'_>,
        previous: f64,
    ) -> Result<f64, &'static str>;
    /**
     * Open any external stream on activation and resume.
     */
    fn begin(&mut self) {}
    /**
     * Discard any target that must not survive suspension.
     */
    fn suspend(&mut self, target: &mut f64);
}

impl<G> Authority<G> for VelocityInput {
    type Start = f64;
    /**
     * Ordinary commands supply their own signed target.
     */
    fn initial(start: &f64) -> f64 {
        *start
    }

    /**
     * Preserve the existing direct process mode's zero-on-loss policy.
     */
    fn request(
        &mut self,
        _motion: &mut G,
        context: CycleContext<'_>,
        mut previous: f64,
    ) -> Result<f64, &'static str> {
        match self {
            Self::Commands => {}
            Self::Software(input) => input.sample(&mut previous),
            Self::Process(channel) => {
                previous = context
                    .inputs
                    .numeric(*channel)
                    .ok()
                    .and_then(boundless_hal::Sample::value)
                    .unwrap_or(0.)
            }
        }
        Ok(previous)
    }

    /**
     * Resume mailbox sampling for software-controlled sources.
     */
    fn begin(&mut self) {
        if let Self::Software(input) = self {
            input.begin();
        }
    }

    /**
     * A suspended stream cannot supply a retained resume target.
     */
    fn suspend(&mut self, target: &mut f64) {
        if let Self::Software(input) = self
            && input.close()
        {
            *target = 0.;
        }
    }
}

/**
 * Prepared control law retained in place across holds and stops.
 */
pub(crate) struct Cyclic<F> {
    pub(super) channel: usize,
    pub(super) update: F,
}

impl<G, F: FnMut(f64, CycleContext<'_>) -> Result<f64, &'static str>> Authority<G> for Cyclic<F> {
    type Start = ();
    /**
     * Activation carries no velocity. The first evaluation reads fresh input.
     */
    fn initial(_: &()) -> f64 {
        0.
    }

    /**
     * The bus owner already clears stale snapshots before evaluation.
     */
    fn request(
        &mut self,
        _motion: &mut G,
        context: CycleContext<'_>,
        _: f64,
    ) -> Result<f64, &'static str> {
        let value = required_input(context.inputs, self.channel)?;
        let target = (self.update)(value, context)?;
        if !target.is_finite() {
            return Err("INVALID_REQUEST");
        }
        Ok(target)
    }

    /**
     * Keep controller memory frozen and invalidate the last request.
     */
    fn suspend(&mut self, target: &mut f64) {
        *target = 0.;
    }
}

/**
 * Only fresh, valid channels may drive a required source. Both cyclic
 * authorities require a valid numeric sample on every active evaluation.
 */
pub(super) fn required_input(
    inputs: &crate::ProcessInputs,
    channel: usize,
) -> Result<f64, &'static str> {
    inputs
        .numeric(channel)
        .ok()
        .and_then(boundless_hal::Sample::value)
        .ok_or("INVALID_INPUT")
}
