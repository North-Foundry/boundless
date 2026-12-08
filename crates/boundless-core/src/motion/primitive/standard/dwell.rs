use std::time::Duration;

use crate::{
    CommandedVelocity, ExecutionContext, MotionDiagnostics, MotionPrimitive, PrimitiveError,
    PrimitiveResult,
};

/// Hold the current commanded position for a fixed positive duration.
pub struct Dwell {
    duration: Duration,
    remaining: Duration,
    velocity: Option<CommandedVelocity>,
}

impl Dwell {
    /**
     * Create a dwell that holds the current position for a positive duration.
     */
    pub fn new(duration: Duration) -> Result<Self, PrimitiveError> {
        if duration.is_zero() {
            return Err(PrimitiveError::new(
                "boundless.motion.primitive.zero_duration",
                "a dwell duration must be positive",
            ));
        }
        Ok(Self {
            duration,
            remaining: duration,
            velocity: None,
        })
    }

    /**
     * Return the requested dwell duration.
     */
    pub fn duration(&self) -> Duration {
        self.duration
    }
}

impl MotionPrimitive for Dwell {
    /**
     * Identify the primitive in execution events.
     */
    fn name(&self) -> &str {
        "dwell"
    }

    /**
     * Start the dwell clock from zero at activation.
     */
    fn initialize(&mut self, context: &ExecutionContext<'_>) -> Result<(), PrimitiveError> {
        self.remaining = self.duration;
        self.velocity = Some(CommandedVelocity::stationary(
            context.axis_space().dimension(),
        ));
        Ok(())
    }

    /**
     * Consume available time while holding the current position.
     */
    fn tick(
        &mut self,
        context: &mut ExecutionContext<'_>,
        available_time: Duration,
    ) -> Result<PrimitiveResult, PrimitiveError> {
        let consumed = available_time.min(self.remaining);
        let velocity = self.velocity.as_ref().ok_or_else(|| {
            PrimitiveError::new(
                "boundless.motion.primitive.not_initialized",
                "dwell must be initialized before it can tick",
            )
        })?;
        context.report_diagnostics(
            MotionDiagnostics::new().with_commanded_velocity(velocity.clone()),
        )?;
        self.remaining -= consumed;
        Ok(if self.remaining.is_zero() {
            PrimitiveResult::completed(consumed)
        } else {
            PrimitiveResult::running(consumed)
        })
    }
}
