use crate::Position;

use super::{ProposedMotion, ValidationContext, ValidationError};

/// A custom motion rule evaluated by a validation pipeline.
pub trait MotionValidator {
    /**
     * Validate one proposed movement before it is accepted for execution.
     */
    fn validate(
        &self,
        context: &ValidationContext<'_>,
        proposed: &ProposedMotion<'_>,
    ) -> Result<(), ValidationError>;

    /**
     * Validate configuration and the initial position before execution starts.
     */
    fn validate_initial(&self, _initial_position: &Position) -> Result<(), ValidationError> {
        Ok(())
    }
}
