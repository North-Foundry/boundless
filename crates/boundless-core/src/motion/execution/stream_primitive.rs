use std::{rc::Rc, time::Duration};

use crate::{ExecutionContext, MotionPrimitive, PrimitiveError, PrimitiveResult, TimedMovement};

pub(super) struct StreamPrimitive {
    movement: Rc<TimedMovement>,
    elapsed: Duration,
}

impl StreamPrimitive {
    pub(super) const NAME: &'static str = "timed movement";

    /**
     * Own the validated movement with a fresh playback clock.
     */
    pub(super) fn new(movement: Rc<TimedMovement>) -> Self {
        Self {
            movement,
            elapsed: Duration::ZERO,
        }
    }
}

impl MotionPrimitive for StreamPrimitive {
    /**
     * Identify the primitive in execution observations.
     */
    fn name(&self) -> &str {
        Self::NAME
    }

    /**
     * Use the executor's reusable proposal and diagnostic storage.
     */
    fn supports_prepared(&self) -> bool {
        true
    }

    /**
     * Verify the start against the committed position before playback.
     */
    fn initialize(&mut self, context: &ExecutionContext<'_>) -> Result<(), PrimitiveError> {
        context.check_movement_start(&self.movement)
    }

    /**
     * Sample one advancement using the shared timed-movement playback.
     */
    fn tick(
        &mut self,
        context: &mut ExecutionContext<'_>,
        budget: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        context.advance_movement(&self.movement, &mut self.elapsed, budget)
    }
}
