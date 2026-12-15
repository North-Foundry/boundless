use crate::host::HostImport;
use crate::limits::{
    u32_index_out_of_bounds, validate_constant_count, validate_host_import_count,
    validate_instruction_count,
};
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
    host_imports: Vec<HostImport>,
}

impl Program {
    /**
     * Create and validate a program without host imports.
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
        Self::new_with_host_imports(instructions, constants, local_count, Vec::new())
    }

    /**
     * Create and validate a program with an immutable host import table.
     *
     * Returns a [`ValidationError`] when the instruction sequence is empty,
     * does not end with [`Instruction::Halt`], contains a collection larger
     * than a `u32` index can address, contains an empty host function name, or
     * contains an out-of-range constant, local, jump, or host import reference.
     * The supplied vectors move into the program.
     */
    pub fn new_with_host_imports(
        instructions: Vec<Instruction>,
        constants: Vec<Value>,
        local_count: u32,
        host_imports: Vec<HostImport>,
    ) -> Result<Self, ValidationError> {
        let program = Self {
            instructions,
            constants,
            local_count,
            host_imports,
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
    pub const fn instructions(&self) -> &[Instruction] {
        self.instructions.as_slice()
    }

    /**
     * Borrow the constant pool in registration order.
     */
    pub const fn constants(&self) -> &[Value] {
        self.constants.as_slice()
    }

    /**
     * Return the number of declared local variable slots.
     */
    pub const fn local_count(&self) -> u32 {
        self.local_count
    }

    /**
     * Borrow the program-local host function import table in declaration order.
     */
    pub const fn host_imports(&self) -> &[HostImport] {
        self.host_imports.as_slice()
    }

    /**
     * Check every structural constraint owned by this representation.
     */
    fn validate(&self) -> Result<(), ValidationError> {
        validate_instruction_count(self.instructions.len())?;
        validate_constant_count(self.constants.len())?;
        validate_host_import_count(self.host_imports.len())?;

        if self.instructions.is_empty() {
            return Err(ValidationError::EmptyProgram);
        }

        if !matches!(self.instructions.last(), Some(Instruction::Halt)) {
            return Err(ValidationError::MissingHalt {
                instruction_count: self.instructions.len(),
            });
        }

        for (import_index, import) in self.host_imports.iter().enumerate() {
            if import.name().is_empty() {
                return Err(ValidationError::EmptyHostFunctionName { import_index });
            }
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
                Instruction::CallHost(host_import_index)
                    if u32_index_out_of_bounds(host_import_index, self.host_imports.len()) =>
                {
                    return Err(ValidationError::HostImportIndexOutOfBounds {
                        instruction_index,
                        host_import_index,
                        host_import_count: self.host_imports.len(),
                    });
                }
                _ => {}
            }
        }

        Ok(())
    }
}
