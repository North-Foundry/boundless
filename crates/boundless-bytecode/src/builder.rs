use crate::limits::{checked_constant_index, checked_instruction_index};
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
     * Create an empty builder with preallocated instruction and constant storage.
     *
     * Zero capacities do not allocate. Local slots are represented by a count
     * and never allocate builder storage.
     *
     * # Panics
     *
     * Follows [`Vec::with_capacity`](std::vec::Vec::with_capacity): a capacity
     * that exceeds `isize::MAX` bytes for its element type panics, and
     * allocation failure may panic or abort the process.
     */
    pub fn with_capacity(instruction_capacity: usize, constant_capacity: usize) -> Self {
        Self {
            instructions: Vec::with_capacity(instruction_capacity),
            constants: Vec::with_capacity(constant_capacity),
            local_count: 0,
        }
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
     *
     * Ownership of the instruction and constant storage transfers to the
     * program without copying.
     */
    pub fn build(self) -> Result<Program, ValidationError> {
        Program::new(self.instructions, self.constants, self.local_count)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
