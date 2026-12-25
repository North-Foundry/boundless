use boundless_gcode::{
    Arguments, Instruction, InstructionDefinition, InstructionError, SchemaError,
};
use boundless_sdk::{DistanceMode, motion_context::MotionContext};

/// Standard absolute-coordinate programming mode.
#[derive(Clone, Debug)]
pub struct G90 {
    definition: InstructionDefinition,
}

impl G90 {
    /**
     * Build the G90 modal instruction.
     */
    pub fn new() -> Result<Self, SchemaError> {
        Ok(Self {
            definition: InstructionDefinition::builder("G90")
                .description("absolute coordinate programming")
                .modal_group("distance")
                .execution_priority(-10)
                .build()?,
        })
    }
}

impl<C: MotionContext> Instruction<C> for G90 {
    /**
     * Borrow the instruction's declarative metadata.
     */
    fn definition(&self) -> &InstructionDefinition {
        &self.definition
    }

    /**
     * Apply the initial distance mode when selected by the dialect.
     */
    fn initialize(&self, context: &mut C) {
        context.set_distance_mode(DistanceMode::Absolute);
    }

    /**
     * Execute the instruction against the supplied context.
     */
    fn execute(&self, _arguments: &Arguments, context: &mut C) -> Result<(), InstructionError> {
        self.initialize(context);
        Ok(())
    }
}
