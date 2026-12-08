use boundless_math::Scalar;

use crate::CommandedVelocity;

/// Optional diagnostic values from the most recent committed primitive invocation.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MotionDiagnostics {
    commanded_velocity: Option<CommandedVelocity>,
    progress: Option<Scalar>,
}

impl MotionDiagnostics {
    /**
     * Make a report with all measurements unavailable.
     */
    pub fn new() -> Self {
        Self::default()
    }

    /**
     * Attach commanded axis velocities and optional path velocity.
     */
    pub fn with_commanded_velocity(mut self, velocity: CommandedVelocity) -> Self {
        self.commanded_velocity = Some(velocity);
        self
    }

    /**
     * Attach normalized progress. Submission validates the value.
     */
    pub fn with_progress(mut self, progress: Scalar) -> Self {
        self.progress = Some(progress);
        self
    }

    /**
     * Return the supplied velocity diagnostics.
     */
    pub fn commanded_velocity(&self) -> Option<&CommandedVelocity> {
        self.commanded_velocity.as_ref()
    }

    /**
     * Return the supplied normalized progress.
     */
    pub fn progress(&self) -> Option<Scalar> {
        self.progress
    }
}
