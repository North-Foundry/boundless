use boundless_gcode::{
    Arguments, Block, Instruction, InstructionDefinition, InstructionError, Parameter, SchemaError,
    SourceSpan,
};
use boundless_sdk::{AxisTarget, FeedRate, motion_context::MotionContext};

use super::ProgrammableCoordinates;
use super::diagnostics::argument_error;

/// Standard linear interpolation with dynamically generated coordinate parameters.
#[derive(Clone, Debug)]
pub struct G01 {
    definition: InstructionDefinition,
    coordinates: ProgrammableCoordinates,
}

impl G01 {
    /**
     * Build G01 for an explicit set of programmable coordinates.
     */
    pub fn new(coordinates: ProgrammableCoordinates) -> Result<Self, SchemaError> {
        let mut builder = InstructionDefinition::builder("G01")
            .description("linear interpolation")
            .modal_group("motion")
            .implicit_modal()
            .execution_priority(0);
        if !coordinates.is_empty() {
            let parameters = coordinates.iter().map(|coordinate| {
                Parameter::decimal_address(coordinate.address().clone()).optional()
            });
            builder = builder.parameter_group("coordinates", parameters);
        }
        builder = builder.parameter(Parameter::decimal("F").optional());
        Ok(Self {
            definition: builder.build()?,
            coordinates,
        })
    }

    /**
     * Borrow the effective schema for this machine configuration.
     */
    pub fn definition(&self) -> &InstructionDefinition {
        &self.definition
    }

    /**
     * Borrow the address-to-coordinate mapping.
     */
    pub fn coordinates(&self) -> &ProgrammableCoordinates {
        &self.coordinates
    }
}

impl<C: MotionContext> Instruction<C> for G01 {
    /**
     * Borrow the instruction's declarative metadata.
     */
    fn definition(&self) -> &InstructionDefinition {
        &self.definition
    }

    /**
     * Reject a non-finite or non-positive feed at its F word before execution.
     */
    fn validate(
        &self,
        arguments: &Arguments,
        block: &Block,
    ) -> Result<(), (&'static str, SourceSpan)> {
        if arguments
            .optional_decimal("F")
            .ok()
            .flatten()
            .is_some_and(|feed| !feed.is_finite() || feed <= 0.0)
        {
            let span = block
                .words()
                .iter()
                .find(|word| word.address().as_str() == "F")
                .map_or(block.span(), |word| word.span());
            return Err(("boundless.gcode.invalid_feed_rate", span));
        }
        Ok(())
    }

    /**
     * Execute the instruction against the supplied context.
     */
    fn execute(&self, arguments: &Arguments, context: &mut C) -> Result<(), InstructionError> {
        let mut targets = Vec::new();
        for coordinate in self.coordinates.iter() {
            let value = arguments
                .optional_decimal(coordinate.address().as_str())
                .map_err(argument_error)?;
            if let Some(value) = value {
                targets.push(AxisTarget::new(coordinate.axis_name(), value));
            }
        }

        let requested_feed = arguments
            .optional_decimal("F")
            .map_err(argument_error)?
            .map(|value| {
                FeedRate::new(value, context.feed_unit()).map_err(|error| {
                    InstructionError::new(
                        "boundless.gcode.invalid_feed_rate",
                        format!("feed rate {value} must be finite and positive"),
                    )
                    .with_source(error)
                })
            })
            .transpose()?;

        if targets.is_empty() {
            if let Some(feed) = requested_feed {
                context.set_feed_rate(Some(feed));
            }
            return Ok(());
        }

        let target = context.resolve_targets(&targets).map_err(|error| {
            InstructionError::new(
                "boundless.gcode.target_resolution",
                "cannot resolve the programmed coordinate target",
            )
            .with_source(error)
        })?;
        if target == *context.programmed_position() {
            if let Some(feed) = requested_feed {
                context.set_feed_rate(Some(feed));
            }
            return Ok(());
        }

        let feed = requested_feed
            .or_else(|| context.feed_rate())
            .ok_or_else(|| {
                InstructionError::new(
                    "boundless.gcode.missing_feed_rate",
                    "linear movement requires an F value or a previously established feed rate",
                )
            })?;
        let previous_feed = context.feed_rate();
        if requested_feed.is_some() {
            context.set_feed_rate(Some(feed));
        }
        if let Err(error) = context.submit_linear(target, feed) {
            if requested_feed.is_some() {
                context.set_feed_rate(previous_feed);
            }
            return Err(InstructionError::new(
                "boundless.gcode.linear_motion_failed",
                "linear movement could not be planned or queued",
            )
            .with_source(error));
        }
        Ok(())
    }
}
