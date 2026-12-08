use std::time::Duration;

use crate::{
    ExecutionContext, MotionDiagnostics, MotionPrimitive, PrimitiveError, PrimitiveResult,
    TimedMovement, motion::progress::elapsed_progress,
};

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
     * Reset execution to the validated beginning of the movement.
     */
    fn initialize(&mut self, context: &ExecutionContext<'_>) -> Result<(), PrimitiveError> {
        if !context
            .axis_space()
            .is_compatible(self.movement().axis_space())
        {
            return Err(PrimitiveError::new(
                "boundless.motion.incompatible_axis_space",
                "the timed movement uses an incompatible axis space",
            ));
        }
        if context.commanded_position() != self.movement().start() {
            return Err(PrimitiveError::new(
                "boundless.motion.discontinuous_path",
                "the timed movement start must match the current commanded position",
            ));
        }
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
        let position = self.movement().position_at(self.elapsed)?;
        let progress = if self.elapsed.is_zero() {
            0.0
        } else if self.elapsed == duration {
            1.0
        } else {
            elapsed_progress(self.elapsed, duration)
        };
        let mut diagnostics = MotionDiagnostics::new().with_progress(progress);
        if let Some(velocity) = self.movement().commanded_velocity() {
            diagnostics = diagnostics.with_commanded_velocity(velocity.clone());
        }
        context.command_position_with_diagnostics(position, diagnostics)?;
        Ok(if self.elapsed == duration {
            PrimitiveResult::completed(consumed)
        } else {
            PrimitiveResult::running(consumed)
        })
    }
}
