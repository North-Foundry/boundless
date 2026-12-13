use std::time::Duration;

use crate::{ExecutionContext, PrimitiveError, PrimitiveResult};

/// Public lifecycle for native and external motion behaviors.
pub trait MotionPrimitive {
    /**
     * Return a descriptive name for diagnostics.
     */
    fn name(&self) -> &str;

    /**
     * Opt into bounded execution. All hooks and nested callbacks must avoid
     * allocation and blocking, use reusable submissions and respect configured
     * capacities. This declaration is trusted, not a proof of those properties.
     */
    fn supports_prepared(&self) -> bool {
        false
    }

    /**
     * Initialize once at activation from the committed state.
     */
    fn initialize(&mut self, _context: &ExecutionContext<'_>) -> Result<(), PrimitiveError> {
        Ok(())
    }

    /**
     * Propose at most one position or chain of positions and account for the supplied budget.
     */
    fn tick(
        &mut self,
        context: &mut ExecutionContext<'_>,
        available_time: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError>;

    /**
     * Finalize once after a completing result and its proposal pass validation.
     * The read-only context shows the candidate state. An error rejects that invocation.
     */
    fn finalize(&mut self, _context: &ExecutionContext<'_>) -> Result<(), PrimitiveError> {
        Ok(())
    }

    /**
     * Observe abnormal termination after a failure or explicit reset of a paused primitive.
     * The read-only context shows the last committed state, including after failed initialization.
     */
    fn abort(&mut self, _context: &ExecutionContext<'_>) {}
}
