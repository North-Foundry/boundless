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
     * Prepare reusable state for the executor's bounded validation path.
     *
     * Validators that do not need preparation can keep this default. The
     * executor calls this outside its execution cycle.
     */
    fn prepare(&mut self) {}

    /**
     * Validate one proposal using state prepared before execution.
     *
     * The default preserves the ordinary validator contract. Implementations
     * may override this method to reuse prepared storage; custom callbacks are
     * responsible for their own allocation and execution bounds.
     */
    fn validate_prepared(
        &mut self,
        context: &ValidationContext<'_>,
        proposed: &ProposedMotion<'_>,
    ) -> Result<(), ValidationError> {
        self.validate(context, proposed)
    }

    /**
     * Validate configuration and the initial position before execution starts.
     */
    fn validate_initial(&self, _initial_position: &Position) -> Result<(), ValidationError> {
        Ok(())
    }
}
