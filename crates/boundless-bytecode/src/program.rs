use crate::limits::{u32_index_out_of_bounds, validate_constant_count, validate_instruction_count};
use crate::{Instruction, ProgramBuilder, ValidationError, Value};

/// An immutable, structurally validated bytecode program.
///
/// Programs can only be created through [`Program::new`] or
/// [`ProgramBuilder::build`], both of which enforce structural validity.
#[derive(Clone, Debug, PartialEq)]
pub struct Program {
    instructions: Vec<Instruction>,
    constants: Vec<Value>,
    local_count: u32,
}

impl Program {
    /**
     * Create and validate a program from its constituent owned parts.
     *
     * Returns a [`ValidationError`] when the instruction sequence is empty,
     * does not end with [`Instruction::Halt`], contains a collection larger
     * than a `u32` index can address, or contains an out-of-range constant,
     * local, or jump reference. The supplied vectors move into the program.
     */
    pub fn new(
        instructions: Vec<Instruction>,
        constants: Vec<Value>,
        local_count: u32,
    ) -> Result<Self, ValidationError> {
        let program = Self {
            instructions,
            constants,
            local_count,
        };
        program.validate()?;
        Ok(program)
    }

    /**
     * Start an empty program builder.
     */
    pub fn builder() -> ProgramBuilder {
        ProgramBuilder::new()
    }

    /**
     * Borrow the ordered instruction sequence.
     */
    pub fn instructions(&self) -> &[Instruction] {
        &self.instructions
    }

    /**
     * Borrow the constant pool in registration order.
     */
    pub fn constants(&self) -> &[Value] {
        &self.constants
    }

    /**
     * Return the number of declared local variable slots.
     */
    pub fn local_count(&self) -> u32 {
        self.local_count
    }

    /**
     * Check every structural constraint owned by this representation.
     */
    fn validate(&self) -> Result<(), ValidationError> {
        validate_instruction_count(self.instructions.len())?;
        validate_constant_count(self.constants.len())?;

        if self.instructions.is_empty() {
            return Err(ValidationError::EmptyProgram);
        }

        if !matches!(self.instructions.last(), Some(Instruction::Halt)) {
            return Err(ValidationError::MissingHalt {
                instruction_count: self.instructions.len(),
            });
        }

        for (instruction_index, instruction) in self.instructions.iter().enumerate() {
            match *instruction {
                Instruction::PushConstant(constant_index)
                    if u32_index_out_of_bounds(constant_index, self.constants.len()) =>
                {
                    return Err(ValidationError::ConstantIndexOutOfBounds {
                        instruction_index,
                        constant_index,
                        constant_count: self.constants.len(),
                    });
                }
                Instruction::LoadLocal(local_index) | Instruction::StoreLocal(local_index)
                    if local_index >= self.local_count =>
                {
                    return Err(ValidationError::LocalIndexOutOfBounds {
                        instruction_index,
                        local_index,
                        local_count: self.local_count,
                    });
                }
                Instruction::Jump(target_index) | Instruction::JumpIfFalse(target_index)
                    if u32_index_out_of_bounds(target_index, self.instructions.len()) =>
                {
                    return Err(ValidationError::JumpTargetOutOfBounds {
                        instruction_index,
                        target_index,
                        instruction_count: self.instructions.len(),
                    });
                }
                _ => {}
            }
        }

        Ok(())
    }
}
