//! A finite reactive run that settles at the programmed endpoint.

use super::{
    Reactive, ReactivePath,
    control::{Authority, Scale, required_input},
    path::MappedPath,
};
use crate::{CycleContext, Error};
use std::time::Duration;

/**
 * A single-use reactive path driven by a normalized process channel.
 */
pub(crate) type FinitePath = Reactive<MappedPath, Finite>;

pub(crate) struct Finite {
    channel: usize,
    scale: Scale,
    length: f64,
    complete: bool,
}

impl ReactivePath {
    /**
     * Bind a normalized process input to a finite path before activation.
     * Directional speeds are independent nonnegative magnitudes.
     */
    pub(crate) fn finite(
        self,
        channel: usize,
        advance: f64,
        retract: f64,
    ) -> Result<FinitePath, Error> {
        let scale = Scale::new(advance, retract)?;
        let length = self.motion.length;
        self.bind_input(
            channel,
            Finite {
                channel,
                scale,
                length,
                complete: false,
            },
        )
    }
}

impl Authority<MappedPath> for Finite {
    type Start = ();
    const SINGLE_RUN: bool = true;

    /**
     * Start without a retained demand.
     */
    fn initial(_: &()) -> f64 {
        0.
    }

    /**
     * Require a fresh normalized input on each running cycle.
     */
    fn request(
        &mut self,
        _motion: &mut MappedPath,
        context: CycleContext<'_>,
        _: f64,
    ) -> Result<f64, &'static str> {
        self.scale
            .velocity(required_input(context.inputs, self.channel)?)
    }

    /**
     * Complete only at the final scalar reference with both derivatives zero.
     * A zero-time resume reconciles an endpoint reached while pausing.
     */
    fn advanced(&mut self, motion: &mut MappedPath, _: Duration) -> Result<(), &'static str> {
        use super::Generator;
        let state = motion.state();
        self.complete =
            state.position == self.length && state.velocity == 0. && state.acceleration == 0.;
        Ok(())
    }

    /**
     * Keep the process channel valid until the endpoint is confirmed.
     */
    fn validate_settlement(&self, inputs: &crate::ProcessInputs) -> Result<(), &'static str> {
        self.scale.velocity(required_input(inputs, self.channel)?)?;
        Ok(())
    }

    /**
     * Hold the terminal reference for the existing feedback settlement gate.
     */
    fn complete(&self) -> bool {
        self.complete
    }

    /**
     * Discard demand during pause, stop and fault braking.
     */
    fn suspend(&mut self, target: &mut f64) {
        *target = 0.;
    }
}
