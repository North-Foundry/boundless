use std::fmt::{Display, Formatter};

use thiserror::Error;

use crate::state::VmStatus;

/// The runtime category of a bytecode value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ValueKind {
    /// Boolean value.
    Bool,
    /// Signed 64-bit integer value.
    Integer,
    /// Double-precision floating-point value.
    Float,
}

impl Display for ValueKind {
    /**
     * Format the value category as a stable lowercase label.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Bool => formatter.write_str("boolean"),
            Self::Integer => formatter.write_str("integer"),
            Self::Float => formatter.write_str("floating-point"),
        }
    }
}

/// A VM-owned storage area that could not be initialized.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VmResource {
    /// Operand-stack storage.
    Stack,
    /// Local-variable storage.
    Locals,
}

impl Display for VmResource {
    /**
     * Format the storage area as a stable lowercase label.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Stack => formatter.write_str("operand stack"),
            Self::Locals => formatter.write_str("local storage"),
        }
    }
}

/// A failure while initializing a virtual machine.
#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum VmInitError {
    /// The program declares more locals than the configuration permits.
    #[error(
        "program declares {local_count} locals, exceeding the configured limit of {max_locals}"
    )]
    LocalLimitExceeded {
        /// Number of locals declared by the program.
        local_count: u32,
        /// Configured local-slot limit.
        max_locals: usize,
    },
    /// Initial storage could not be reserved.
    #[error("could not reserve {requested} slots for {resource}")]
    AllocationFailed {
        /// Storage area whose reservation failed.
        resource: VmResource,
        /// Requested number of slots.
        requested: usize,
    },
}

/// A failure during virtual-machine execution.
#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum VmError {
    /// An instruction required a value from an empty operand stack.
    #[error("instruction {program_counter} requires a value from an empty operand stack")]
    StackUnderflow {
        /// Program counter of the failing instruction.
        program_counter: usize,
    },
    /// An instruction would exceed the configured stack limit.
    #[error(
        "instruction {program_counter} would exceed the operand-stack limit of {max_stack_depth}"
    )]
    StackOverflow {
        /// Program counter of the failing instruction.
        program_counter: usize,
        /// Configured maximum stack depth.
        max_stack_depth: usize,
    },
    /// An instruction read a local that has not been initialized.
    #[error("instruction {program_counter} reads uninitialized local {local_index}")]
    UninitializedLocal {
        /// Program counter of the failing instruction.
        program_counter: usize,
        /// Referenced local-slot index.
        local_index: u32,
    },
    /// A conditional jump received a non-boolean operand.
    #[error("instruction {program_counter} requires a boolean condition, received {actual}")]
    InvalidConditionType {
        /// Program counter of the failing instruction.
        program_counter: usize,
        /// Actual runtime value category.
        actual: ValueKind,
    },
    /// Execution was requested in a state that does not permit it.
    #[error("cannot execute while the VM is {status}")]
    InvalidExecutionState {
        /// Current VM status.
        status: VmStatus,
    },
    /// The program counter does not address an existing instruction.
    #[error(
        "program counter {program_counter} is outside the instruction sequence of {instruction_count} instructions"
    )]
    InvalidProgramCounter {
        /// Invalid program counter.
        program_counter: usize,
        /// Number of instructions in the program.
        instruction_count: usize,
    },
    /// A constant operand does not address the program constant pool.
    #[error(
        "instruction {program_counter} references constant {constant_index}, but the pool contains {constant_count} constants"
    )]
    InvalidConstantReference {
        /// Program counter of the failing instruction.
        program_counter: usize,
        /// Referenced constant-pool index.
        constant_index: u32,
        /// Number of constants in the program.
        constant_count: usize,
    },
    /// A local operand does not address the allocated local storage.
    #[error(
        "instruction {program_counter} references local {local_index}, but the VM has {local_count} local slots"
    )]
    InvalidLocalReference {
        /// Program counter of the failing instruction.
        program_counter: usize,
        /// Referenced local-slot index.
        local_index: u32,
        /// Number of allocated local slots.
        local_count: usize,
    },
    /// A jump target does not address an existing instruction.
    #[error(
        "instruction {program_counter} jumps to {target_index}, but the program contains {instruction_count} instructions"
    )]
    InvalidJumpTarget {
        /// Program counter of the failing jump instruction.
        program_counter: usize,
        /// Absolute target instruction index.
        target_index: u32,
        /// Number of instructions in the program.
        instruction_count: usize,
    },
}
