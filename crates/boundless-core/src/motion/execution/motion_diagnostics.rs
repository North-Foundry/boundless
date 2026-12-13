use std::fmt;

use boundless_math::Scalar;

use crate::CommandedVelocity;

/// Optional diagnostic values from the most recent committed primitive invocation.
#[derive(Default)]
pub struct MotionDiagnostics {
    commanded_velocity: Option<CommandedVelocity>,
    velocity_available: bool,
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
        self.velocity_available = true;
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
        if self.velocity_available {
            self.commanded_velocity.as_ref()
        } else {
            None
        }
    }

    /**
     * Return the supplied normalized progress.
     */
    pub fn progress(&self) -> Option<Scalar> {
        self.progress
    }

    /**
     * Reserve backing storage without reporting velocity until it is supplied.
     */
    pub(super) fn reusable(dimension: usize) -> Self {
        Self {
            commanded_velocity: Some(CommandedVelocity::reusable(dimension)),
            ..Self::default()
        }
    }

    /**
     * Update visible measurements while preserving storage for unavailable velocity.
     */
    pub(super) fn write_prepared(
        &mut self,
        progress: Option<Scalar>,
        velocity: Option<&CommandedVelocity>,
    ) {
        self.progress = progress;
        self.velocity_available =
            if let (Some(output), Some(input)) = (&mut self.commanded_velocity, velocity) {
                output.copy_values_from(input);
                true
            } else {
                false
            };
    }

    /**
     * Clear path metadata before releasing the primitive that owns its unit.
     */
    pub(super) fn clear_prepared(&mut self) {
        self.write_prepared(None, None);
        if let Some(velocity) = &mut self.commanded_velocity {
            velocity.set_path_value(None, None);
        }
    }
}

impl Clone for MotionDiagnostics {
    /**
     * Clone the reported values, leaving any reserved storage with the original.
     */
    fn clone(&self) -> Self {
        let commanded_velocity = self.commanded_velocity().cloned();
        Self {
            velocity_available: commanded_velocity.is_some(),
            commanded_velocity,
            progress: self.progress,
        }
    }
}

impl fmt::Debug for MotionDiagnostics {
    /**
     * Display only the reported measurements.
     */
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("MotionDiagnostics")
            .field("commanded_velocity", &self.commanded_velocity())
            .field("progress", &self.progress)
            .finish()
    }
}

impl PartialEq for MotionDiagnostics {
    /**
     * Compare the reported measurements irrespective of reserved storage.
     */
    fn eq(&self, other: &Self) -> bool {
        self.commanded_velocity() == other.commanded_velocity() && self.progress == other.progress
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /**
     * Hide unavailable velocity while preserving its prepared axis storage for a later report.
     */
    #[test]
    fn prepared_velocity_storage_survives_an_unavailable_report() {
        let stationary = CommandedVelocity::stationary(3);
        let mut diagnostics = MotionDiagnostics::reusable(3);
        diagnostics.write_prepared(Some(0.0), Some(&stationary));
        let storage = diagnostics
            .commanded_velocity()
            .unwrap()
            .axis_velocities()
            .as_ptr();

        diagnostics.write_prepared(None, None);
        assert_eq!(diagnostics, MotionDiagnostics::default());
        assert_eq!(diagnostics.clone(), MotionDiagnostics::default());

        diagnostics.write_prepared(Some(1.0), Some(&stationary));
        let velocity = diagnostics.commanded_velocity().unwrap();
        assert_eq!(velocity.axis_velocities(), &[Some(0.0); 3]);
        assert_eq!(velocity.axis_velocities().as_ptr(), storage);
        assert_eq!(diagnostics.progress(), Some(1.0));
    }
}
