use std::time::Duration;

use boundless_gcode::{
    Arguments, Instruction, InstructionDefinition, InstructionError, Parameter, SchemaError,
};

use super::diagnostics::argument_error;
use boundless_sdk::motion_context::MotionContext;

/// Standard timed dwell without axis motion, with `P` expressed in seconds.
#[derive(Clone, Debug)]
pub struct G04 {
    definition: InstructionDefinition,
}

impl G04 {
    /**
     * Build the non-modal G04 dwell instruction using decimal seconds.
     */
    pub fn new() -> Result<Self, SchemaError> {
        Ok(Self {
            definition: InstructionDefinition::builder("G04")
                .description("dwell for P seconds")
                .parameter(Parameter::decimal("P").required())
                .build()?,
        })
    }
}

impl<C: MotionContext> Instruction<C> for G04 {
    /**
     * Borrow the instruction's declarative metadata.
     */
    fn definition(&self) -> &InstructionDefinition {
        &self.definition
    }

    /**
     * Execute the instruction against the supplied context.
     */
    fn execute(&self, arguments: &Arguments, context: &mut C) -> Result<(), InstructionError> {
        let seconds = arguments.decimal("P").map_err(argument_error)?;
        let duration = Duration::try_from_secs_f64(seconds).map_err(|error| {
            InstructionError::new(
                "boundless.gcode.invalid_dwell_time",
                "dwell time P must be finite, positive, and representable in seconds",
            )
            .with_source(error)
        })?;
        if duration.is_zero() {
            return Err(InstructionError::new(
                "boundless.gcode.invalid_dwell_time",
                "dwell time P must be finite, positive, and representable in seconds",
            ));
        }
        context.submit_dwell(duration).map_err(|error| {
            InstructionError::new("boundless.gcode.dwell_failed", "dwell could not be queued")
                .with_source(error)
        })
    }
}
