use crate::{ExecutionError, MotionExecutor, MotionValidator, Position, ValidationPipeline};

/// Configure a starting position and an ordered set of motion validators.
#[derive(Default)]
pub struct MotionExecutorBuilder<'execution> {
    initial_position: Option<Position>,
    validation_pipeline: ValidationPipeline<'execution>,
}

impl<'execution> MotionExecutorBuilder<'execution> {
    /**
     * Supply the commanded position at logical time zero.
     */
    pub fn initial_position(mut self, position: Position) -> Self {
        self.initial_position = Some(position);
        self
    }

    /**
     * Append a validator in execution order.
     */
    pub fn validator(mut self, validator: impl MotionValidator + 'execution) -> Self {
        self.validation_pipeline.push(validator);
        self
    }

    /**
     * Build an idle executor after checking the initial position against the validation policy.
     */
    pub fn build(self) -> Result<MotionExecutor<'execution>, ExecutionError> {
        let position = self
            .initial_position
            .ok_or(ExecutionError::MissingInitialPosition)?;
        MotionExecutor::configured(position, self.validation_pipeline)
    }
}
