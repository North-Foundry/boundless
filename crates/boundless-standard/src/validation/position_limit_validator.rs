use std::time::Duration;

use boundless_core::{
    AxisLimits, AxisLimitsCheckError, FaultDetails, MotionFault, MotionValidator, Position,
    ProposedMotion, ValidationContext, ValidationError,
};

/// Built-in validation for configured axes and inclusive coordinate limits.
#[derive(Clone, Debug)]
pub struct PositionLimitValidator {
    limits: AxisLimits,
}

impl PositionLimitValidator {
    /**
     * Validate positions against limits bound to one ordered axis space.
     */
    pub fn new(limits: AxisLimits) -> Self {
        Self { limits }
    }

    /**
     * Borrow the configured limits used by this validator.
     */
    pub fn limits(&self) -> &AxisLimits {
        &self.limits
    }

    /**
     * Turn a typed position check error into a structured motion fault.
     */
    fn fault(error: AxisLimitsCheckError) -> ValidationError {
        let (code, details) = match &error {
            AxisLimitsCheckError::IncompatibleAxisSpace => {
                ("boundless.axis.incompatible_space", FaultDetails::new())
            }
            AxisLimitsCheckError::Violation(violation) => (
                "boundless.axis.position_limit",
                FaultDetails::new().with_position_violation(violation.clone()),
            ),
        };
        ValidationError::new(
            MotionFault::new(
                code,
                "validator",
                error.to_string(),
                None,
                Duration::ZERO,
                details,
            )
            .with_cause(error),
        )
    }

    /**
     * Reject a position that uses unconfigured axes or exceeds a bound.
     */
    fn check(&self, position: &Position) -> Result<(), ValidationError> {
        self.limits.check_position(position).map_err(Self::fault)
    }
}

impl MotionValidator for PositionLimitValidator {
    /**
     * Check the start and every explicit endpoint of the piecewise-linear path.
     */
    fn validate(
        &self,
        _context: &ValidationContext<'_>,
        proposed: &ProposedMotion<'_>,
    ) -> Result<(), ValidationError> {
        self.check(proposed.start_position())?;
        for waypoint in proposed.waypoints() {
            self.check(waypoint)?;
        }
        Ok(())
    }

    /**
     * Check the configured axis space and initial coordinate bounds.
     */
    fn validate_initial(&self, initial_position: &Position) -> Result<(), ValidationError> {
        self.check(initial_position)
    }
}
