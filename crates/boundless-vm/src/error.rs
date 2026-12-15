use std::fmt::{Display, Formatter};

use boundless_bytecode::ValueType;
use thiserror::Error;

use crate::host::HostError;
use crate::state::VmStatus;

/**
 * Backward-compatible alias for the canonical bytecode [`ValueType`] descriptor.
 *
 * VM conditions and host signatures classify values with the same type enum
 * owned by `boundless-bytecode`; no separate VM value-category enum exists.
 */
pub type ValueKind = ValueType;

/// A VM-owned storage area that could not be initialized.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VmResource {
    /// Operand-stack storage.
    Stack,
    /// Local-variable storage.
    Locals,
    /// Reusable host result storage.
    HostResults,
}

impl Display for VmResource {
    /**
     * Format the storage area as a stable lowercase label.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Stack => formatter.write_str("operand stack"),
            Self::Locals => formatter.write_str("local storage"),
            Self::HostResults => formatter.write_str("host result storage"),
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
    /// A host function declares more results than the configured stack limit can hold.
    #[error(
        "host result count {result_count} exceeds the configured stack limit of {max_stack_depth}"
    )]
    HostResultLimitExceeded {
        /// Maximum declared return count across the import table.
        result_count: usize,
        /// Configured maximum stack depth.
        max_stack_depth: usize,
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
    /// A host call references an import outside the program import table.
    #[error(
        "instruction {program_counter} references host import {function_index}, but the program contains {host_import_count} imports"
    )]
    InvalidHostImport {
        /// Program counter of the failing instruction.
        program_counter: usize,
        /// Referenced program-local host import index.
        function_index: u32,
        /// Number of imports in the program.
        host_import_count: usize,
    },
    /// A host call has fewer operands than its declared arguments.
    #[error(
        "host call at instruction {program_counter} requires {required} arguments, but the stack contains {available}"
    )]
    InsufficientHostArguments {
        /// Program counter of the failing instruction.
        program_counter: usize,
        /// Program-local host import index.
        function_index: u32,
        /// Required number of arguments.
        required: usize,
        /// Available number of operand-stack values.
        available: usize,
    },
    /// A host call argument has a type different from its signature.
    #[error(
        "host call at instruction {program_counter} argument {argument_index} expected {expected:?}, received {actual:?}"
    )]
    InvalidHostArgumentType {
        /// Program counter of the failing instruction.
        program_counter: usize,
        /// Program-local host import index.
        function_index: u32,
        /// Zero-based argument position.
        argument_index: usize,
        /// Declared parameter type.
        expected: ValueType,
        /// Actual operand type.
        actual: ValueType,
    },
    /// A host call returned a value with the wrong declared type.
    #[error(
        "host call at instruction {program_counter} result {result_index} expected {expected:?}, received {actual:?}"
    )]
    InvalidHostResultType {
        /// Program counter of the failing instruction.
        program_counter: usize,
        /// Program-local host import index.
        function_index: u32,
        /// Zero-based result position.
        result_index: usize,
        /// Declared return type.
        expected: ValueType,
        /// Actual returned value type.
        actual: ValueType,
    },
    /// A host reported completion without initializing every declared result.
    #[error(
        "host call at instruction {program_counter} left result {result_index} uninitialized for import {function_index}"
    )]
    UninitializedHostResult {
        /// Program counter of the failing instruction.
        program_counter: usize,
        /// Program-local host import index.
        function_index: u32,
        /// Zero-based index of the uninitialized result slot.
        result_index: usize,
    },
    /// Host result storage is smaller than a validated import signature requires.
    #[error(
        "host call at instruction {program_counter} requires {required} result slots, but only {capacity} are available"
    )]
    InvalidHostResultStorage {
        /// Program counter of the failing instruction.
        program_counter: usize,
        /// Required result-buffer length.
        required: usize,
        /// Available result-buffer capacity.
        capacity: usize,
    },
    /// A host call was executed without a host implementation.
    #[error(
        "instruction {program_counter} calls host import {function_index}, but no host is available"
    )]
    MissingHost {
        /// Program counter of the failing instruction.
        program_counter: usize,
        /// Program-local host import index.
        function_index: u32,
    },
    /// A host function reported a typed failure.
    #[error("host function {function_index} failed at instruction {program_counter}: {error}")]
    HostFailed {
        /// Program counter of the failing instruction.
        program_counter: usize,
        /// Program-local host import index.
        function_index: u32,
        /// Host-defined typed error.
        error: HostError,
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
