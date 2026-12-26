//! Source-specific lifecycle for a single cyclic worker.

use super::Sample;
use crate::{Execution, MotionSource};
use std::time::Duration;

/**
 * Commands delivered to the cyclic motion owner.
 */
pub(crate) enum Action<StartInput> {
    /**
     * Begin execution with the input required by this source. A reactive
     * execution may also accept a new target while running.
     */
    Start(StartInput),
    /**
     * Decelerate to a resumable hold.
     */
    Pause,
    /**
     * Resume a held execution.
     */
    Resume,
    /**
     * Decelerate and terminate the execution.
     */
    Stop,
}

/**
 * Own the motion lifecycle on the cyclic thread. All operations must be
 * bounded and nonblocking, with storage prepared before the cycle.
 */
pub(crate) trait MotionExecution: MotionSource {
    /** Revoke asynchronous capabilities before potentially slow bus shutdown. */
    fn revoke(&self) {}
    /** Input transferred to the cyclic owner when execution starts. */
    type Start;

    /**
     * Optional sparse observations transferred with exchanged commands.
     */
    fn traversal_publisher(&mut self) -> Option<&mut super::reactive::observation::Publisher> {
        None
    }

    /**
     * Return the current state and any latched fault. A fault may be latched
     * during braking and must be present when the state becomes faulted.
     */
    fn status(&self) -> (Execution, Option<&'static str>);

    /**
     * Reject a worker input before moving any resources. On failure the
     * execution must fault or brake to a fault. The worker keeps the
     * rejected payload until shutdown and accepts no further actions.
     */
    fn admit(&mut self, _: &Self::Start, _: &Sample) -> bool {
        true
    }

    /**
     * Check a coordinated activation before either child takes ownership.
     * Running children may reject replacements that cannot be retired in-cycle.
     */
    fn validate_start(&self, _: &Self::Start, _: &Sample) -> Result<(), &'static str> {
        Ok(())
    }

    /**
     * Bind resources for the lifetime of a coordinated run. Standalone
     * workers retain their ordinary start and retirement policy.
     */
    fn start_composed(&mut self, input: Self::Start, sample: &Sample) {
        self.apply(Action::Start(input), sample);
    }

    /**
     * Apply one action after the current exchange has been reported.
     * Stop may be repeated during shutdown.
     */
    fn apply(&mut self, action: Action<Self::Start>, sample: &Sample);

    /**
     * Prepare the next command, including source-specific braking and holds.
     * Enter Faulted only when no further command may be exchanged.
     */
    fn prepare(&mut self, sample: &mut Sample, count: usize, period: Duration);

    /**
     * Reconcile the exchanged command with valid feedback. Acknowledge a
     * hold, stop or completion only after the required feedback has settled.
     */
    fn settle(&mut self, sample: &Sample, count: usize, seconds: f64);
}
