//! Explicit lifecycle operations and updates for the configured velocity axis.

use super::Controller;
use crate::{Error, actor::Request};

/**
 * Inputs admitted together with a new execution. Defaults leave any
 * software-controlled reactive axis at zero velocity. A process-controlled
 * axis always reads its configured channel when running.
 */
#[derive(Clone, Copy, Debug, Default)]
pub struct StartInputs {
    reactive_velocity: Option<f64>,
}

impl StartInputs {
    /**
     * Request an initial signed velocity in mm/s on the reactive axis.
     * The controller validates the target before starting either source.
     */
    pub fn reactive_velocity(target: f64) -> Self {
        Self {
            reactive_velocity: Some(target),
        }
    }
}

/**
 * Commands for the controller's configured reactive axis. A handle can
 * span multiple runs. The actor checks admission separately on each call.
 */
#[derive(Clone, Copy)]
pub struct ReactiveCommands<'a> {
    controller: &'a Controller,
}

impl ReactiveCommands<'_> {
    /**
     * Open one stream during a running execution. Clone it for more writers.
     * Missing input requests zero. Each consumed value is valid for exactly
     * `cycles` running evaluations including the first. Fresh input can
     * restore motion while still running. Pause, stop, completion, fault
     * and synchronous velocity commands revoke the stream. Resume after
     * streaming retains zero and requires a fresh stream for publication.
     *
     * # Errors
     *
     * Zero cycles returns [`Error::Configuration`]. Outside a running interval
     * or with an existing stream this returns [`Error::Inhibited`].
     */
    pub fn velocity_stream(&self, cycles: usize) -> Result<crate::VelocityStream, Error> {
        self.controller
            .velocity
            .as_ref()
            .ok_or(Error::Inhibited)?
            .open(cycles)
    }

    /**
     * Update a running target in signed mm/s. Finite values saturate at
     * the configured limit. Zero permits a finished composite to settle.
     * This call waits for acknowledgement, not for the target to be reached.
     *
     * # Errors
     *
     * Returns [`Error::Inhibited`] unless running without a pending command.
     * A nonfinite live target causes braking and [`Error::Fault`].
     * A closed or unavailable worker can return [`Error::Unavailable`].
     */
    pub fn set_velocity(&self, target: f64) -> Result<(), Error> {
        self.controller.request(Request::UpdateVelocity(target))
    }
}

impl Controller {
    /**
     * Start a new execution with default inputs. Planned and composite
     * controllers require a selected program. Standalone reactive execution
     * starts at zero velocity unless a process channel supplies the target.
     *
     * # Errors
     *
     * See [`Self::start_with`]. A paused run requires [`Self::resume`].
     */
    pub fn start(&self) -> Result<(), Error> {
        self.start_with(StartInputs::default())
    }

    /**
     * Start from idle or after a settled stop or completion for replayable
     * modes. A traversal sequence accepts only one start, without velocity
     * overrides, and requires fresh preparation after stop or completion.
     * Initial inputs and any program stream travel in one worker action.
     * A composite's reactive axis may move while the planner buffers samples.
     *
     * # Errors
     *
     * Returns [`Error::Configuration`] for a nonfinite initial target,
     * [`Error::Inhibited`] for unsupported inputs or transitions, or
     * [`Error::Empty`] for a missing selected program. Producer and worker
     * errors propagate as for [`Self::play`].
     */
    pub fn start_with(&self, inputs: StartInputs) -> Result<(), Error> {
        self.request(Request::Start(inputs.reactive_velocity))
    }

    /**
     * Resume only a confirmed hold, retaining the program and any synchronous target.
     *
     * # Errors
     *
     * Returns [`Error::Inhibited`] outside a settled pause. Worker and
     * submission failures are reported as for [`Self::play`].
     */
    pub fn resume(&self) -> Result<(), Error> {
        self.request(Request::Resume)
    }

    /**
     * Access update-only commands for a standalone or composite reactive axis.
     *
     * # Errors
     *
     * Returns [`Error::Inhibited`] if no software-controlled reactive axis exists.
     */
    pub fn reactive(&self) -> Result<ReactiveCommands<'_>, Error> {
        if self.velocity.is_none() {
            return Err(Error::Inhibited);
        }
        Ok(ReactiveCommands { controller: self })
    }
}
