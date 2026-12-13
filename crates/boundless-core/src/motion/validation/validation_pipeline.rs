use crate::Position;

use super::{MotionValidator, ProposedMotion, ValidationContext, ValidationError};

/// Ordered collection of motion rules with short-circuit validation.
pub struct ValidationPipeline<'execution> {
    validators: Vec<Box<dyn MotionValidator + 'execution>>,
}

impl<'execution> ValidationPipeline<'execution> {
    /**
     * Create an empty validation pipeline.
     */
    pub fn new() -> Self {
        Self {
            validators: Vec::new(),
        }
    }

    /**
     * Append a validator, preserving its order and borrowed lifetime.
     */
    pub fn push(&mut self, validator: impl MotionValidator + 'execution) {
        self.validators.push(Box::new(validator));
    }

    /**
     * Prepare every validator for reusable execution-time validation.
     */
    pub(crate) fn prepare(&mut self) {
        for validator in &mut self.validators {
            validator.prepare();
        }
    }

    /**
     * Validate the initial position with each configured validator.
     */
    pub fn validate_initial(&self, initial_position: &Position) -> Result<(), ValidationError> {
        for validator in &self.validators {
            validator.validate_initial(initial_position)?;
        }
        Ok(())
    }

    /**
     * Validate a proposal in registration order and stop at its first fault.
     */
    pub fn validate(
        &self,
        context: &ValidationContext<'_>,
        proposed: &ProposedMotion<'_>,
    ) -> Result<(), ValidationError> {
        for validator in &self.validators {
            validator.validate(context, proposed)?;
        }
        Ok(())
    }

    /**
     * Validate a proposal through each prepared validator in registration order.
     */
    pub(crate) fn validate_prepared(
        &mut self,
        context: &ValidationContext<'_>,
        proposed: &ProposedMotion<'_>,
    ) -> Result<(), ValidationError> {
        for validator in &mut self.validators {
            validator.validate_prepared(context, proposed)?;
        }
        Ok(())
    }
}

impl Default for ValidationPipeline<'_> {
    /**
     * Create an empty validation pipeline.
     */
    fn default() -> Self {
        Self::new()
    }
}
