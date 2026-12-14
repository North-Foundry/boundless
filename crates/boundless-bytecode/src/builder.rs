use crate::{Instruction, Program, ValidationError, Value};

/// Mutable construction state for a [`Program`].
#[derive(Clone, Debug, Default)]
pub struct ProgramBuilder {
    instructions: Vec<Instruction>,
    constants: Vec<Value>,
    local_count: u32,
}

impl ProgramBuilder {
    /**
     * Create a builder with no instructions, constants, or local slots.
     */
    pub fn new() -> Self {
        Self::default()
    }

    /**
     * Register a constant and return its pool index.
     *
     * Constants are never deduplicated. Each call appends one value and returns
     * the next sequential index in the constant pool.
     */
    pub fn add_constant(&mut self, value: Value) -> Result<u32, ValidationError> {
        let index = checked_constant_index(self.constants.len())?;
        self.constants.push(value);
        Ok(index)
    }

    /**
     * Declare one local variable slot and return its index.
     */
    pub fn declare_local(&mut self) -> Result<u32, ValidationError> {
        let index = self.local_count;
        self.local_count = self
            .local_count
            .checked_add(1)
            .ok_or(ValidationError::LocalIndexOverflow { count: index })?;
        Ok(index)
    }

    /**
     * Append an instruction and return its absolute index.
     */
    pub fn push(&mut self, instruction: Instruction) -> Result<u32, ValidationError> {
        let index = self.next_instruction_index()?;
        self.instructions.push(instruction);
        Ok(index)
    }

    /**
     * Return the index that the next appended instruction will receive.
     *
     * Use this value to emit a forward jump to an instruction that has not been
     * appended yet. Final validation accepts it once the target exists.
     */
    pub fn next_instruction_index(&self) -> Result<u32, ValidationError> {
        checked_instruction_index(self.instructions.len())
    }

    /**
     * Consume the builder and validate the resulting program.
     */
    pub fn build(self) -> Result<Program, ValidationError> {
        Program::new(self.instructions, self.constants, self.local_count)
    }
}

/**
 * Convert an instruction count to a bytecode index without truncation.
 */
fn checked_instruction_index(count: usize) -> Result<u32, ValidationError> {
    u32::try_from(count).map_err(|_| ValidationError::InstructionIndexOverflow { count })
}

/**
 * Convert a constant count to a bytecode index without truncation.
 */
fn checked_constant_index(count: usize) -> Result<u32, ValidationError> {
    u32::try_from(count).map_err(|_| ValidationError::ConstantIndexOverflow { count })
}

#[cfg(test)]
mod tests {
    use super::*;

    /**
     * Verifies the largest representable index is accepted.
     */
    #[test]
    fn checked_index_accepts_u32_maximum() {
        assert_eq!(checked_instruction_index(u32::MAX as usize), Ok(u32::MAX));
    }

    /**
     * Verifies an index beyond the u32 range is rejected instead of truncated.
     */
    #[cfg(target_pointer_width = "64")]
    #[test]
    fn checked_index_rejects_values_beyond_u32() {
        let count = u32::MAX as usize + 1;
        assert_eq!(
            checked_instruction_index(count),
            Err(ValidationError::InstructionIndexOverflow { count })
        );
    }

    /**
     * Verifies constant index overflow is reported separately.
     */
    #[cfg(target_pointer_width = "64")]
    #[test]
    fn checked_constant_index_rejects_values_beyond_u32() {
        let count = u32::MAX as usize + 1;
        assert_eq!(
            checked_constant_index(count),
            Err(ValidationError::ConstantIndexOverflow { count })
        );
    }

    /**
     * Verifies local declaration overflow is reported without wrapping.
     */
    #[test]
    fn local_declaration_rejects_overflow() {
        let mut builder = ProgramBuilder::new();
        builder.local_count = u32::MAX;
        assert_eq!(
            builder.declare_local(),
            Err(ValidationError::LocalIndexOverflow { count: u32::MAX })
        );
        assert_eq!(builder.local_count, u32::MAX);
    }
}
