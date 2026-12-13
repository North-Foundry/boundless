use std::time::Duration;

use boundless_sdk::*;

/// Execute a preplanned timed movement, borrowed or owned.
pub struct TimedMovementPrimitive<'movement> {
    movement: Movement<'movement>,
    elapsed: Duration,
}

enum Movement<'movement> {
    Borrowed(&'movement TimedMovement),
    Owned(Box<TimedMovement>),
}

impl Movement<'_> {
    /**
     * Borrow the movement stored by either ownership variant.
     */
    fn get(&self) -> &TimedMovement {
        match self {
            Self::Borrowed(movement) => movement,
            Self::Owned(movement) => movement,
        }
    }
}

impl<'movement> TimedMovementPrimitive<'movement> {
    /**
     * Atomically enqueue every movement from a plan in order while borrowing the plan.
     * Return the assigned identities in movement order for event correlation.
     */
    pub fn enqueue_plan(
        executor: &mut MotionExecutor<'movement>,
        plan: &'movement MotionPlan,
    ) -> Result<Vec<PrimitiveId>, ExecutionError> {
        executor.enqueue_group(plan.movements().iter().map(Self::borrowed))
    }

    /**
     * Borrow an existing movement for the lifetime of a simulation or sequence.
     */
    pub fn borrowed(movement: &'movement TimedMovement) -> Self {
        Self {
            movement: Movement::Borrowed(movement),
            elapsed: Duration::ZERO,
        }
    }

    /**
     * Own a movement selected or constructed at runtime.
     */
    pub fn new(movement: TimedMovement) -> Self {
        Self {
            movement: Movement::Owned(Box::new(movement)),
            elapsed: Duration::ZERO,
        }
    }

    /**
     * Borrow the movement this primitive executes.
     */
    pub fn movement(&self) -> &TimedMovement {
        self.movement.get()
    }
}

impl MotionPrimitive for TimedMovementPrimitive<'_> {
    /**
     * Identify the primitive in execution events.
     */
    fn name(&self) -> &str {
        "timed movement"
    }

    /**
     * Use executor-provided position and diagnostic storage when prepared.
     */
    fn supports_prepared(&self) -> bool {
        true
    }

    /**
     * Reset execution to the validated beginning of the movement.
     */
    fn initialize(&mut self, context: &ExecutionContext<'_>) -> Result<(), PrimitiveError> {
        context.check_movement_start(self.movement())?;
        self.elapsed = Duration::ZERO;
        Ok(())
    }

    /**
     * Advance by the available budget and submit the interpolated position and diagnostics.
     */
    fn tick(
        &mut self,
        context: &mut ExecutionContext<'_>,
        available_time: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        let duration = self.movement().duration();
        let remaining = duration - self.elapsed;
        let consumed = available_time.min(remaining);
        self.elapsed += consumed;
        context.command_movement(self.movement(), self.elapsed)?;
        Ok(if self.elapsed == duration {
            PrimitiveResult::completed(consumed)
        } else {
            PrimitiveResult::running(consumed)
        })
    }
}
