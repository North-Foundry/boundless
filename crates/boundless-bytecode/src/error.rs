use thiserror::Error;

/// A structural defect or unrepresentable index in a bytecode program.
#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum ValidationError {
    /// A program must contain at least one instruction.
    #[error("program must contain at least one instruction")]
    EmptyProgram,
    /// The final instruction must terminate execution.
    #[error("program with {instruction_count} instructions does not end with halt")]
    MissingHalt {
        /// Number of instructions in the rejected program.
        instruction_count: usize,
    },
    /// The instruction collection exceeds the addressable `u32` index range.
    #[error("instruction count {count} exceeds the u32-indexed collection limit")]
    InstructionCollectionTooLarge {
        /// Number of instructions in the rejected collection.
        count: usize,
    },
    /// The constant collection exceeds the addressable `u32` index range.
    #[error("constant count {count} exceeds the u32-indexed collection limit")]
    ConstantCollectionTooLarge {
        /// Number of constants in the rejected collection.
        count: usize,
    },
    /// The host import collection exceeds the addressable `u32` index range.
    #[error("host import count {count} exceeds the u32-indexed collection limit")]
    HostImportCollectionTooLarge {
        /// Number of host imports in the rejected collection.
        count: usize,
    },
    /// A constant operand refers outside the constant pool.
    #[error(
        "instruction {instruction_index} references constant {constant_index}, but the pool contains {constant_count} constants"
    )]
    ConstantIndexOutOfBounds {
        /// Index of the instruction containing the reference.
        instruction_index: usize,
        /// Referenced constant-pool index.
        constant_index: u32,
        /// Number of constants in the pool.
        constant_count: usize,
    },
    /// A host call refers outside the program host import table.
    #[error(
        "instruction {instruction_index} references host import {host_import_index}, but the table contains {host_import_count} imports"
    )]
    HostImportIndexOutOfBounds {
        /// Index of the instruction containing the reference.
        instruction_index: usize,
        /// Referenced program-local host import index.
        host_import_index: u32,
        /// Number of host imports in the program.
        host_import_count: usize,
    },
    /// A host function import has an empty symbolic name.
    #[error("host import {import_index} has an empty function name")]
    EmptyHostFunctionName {
        /// Index of the invalid import in the host import table.
        import_index: usize,
    },
    /// A local operand refers outside the declared local slots.
    #[error(
        "instruction {instruction_index} references local {local_index}, but only {local_count} locals are declared"
    )]
    LocalIndexOutOfBounds {
        /// Index of the instruction containing the reference.
        instruction_index: usize,
        /// Referenced local-slot index.
        local_index: u32,
        /// Number of declared local slots.
        local_count: u32,
    },
    /// A jump target refers outside the instruction sequence.
    #[error(
        "instruction {instruction_index} jumps to {target_index}, but the program contains {instruction_count} instructions"
    )]
    JumpTargetOutOfBounds {
        /// Index of the jump instruction.
        instruction_index: usize,
        /// Absolute target instruction index.
        target_index: u32,
        /// Number of instructions in the program.
        instruction_count: usize,
    },
    /// The builder cannot assign another instruction index representable as `u32`.
    #[error("cannot represent instruction index {count} as u32")]
    InstructionIndexOverflow {
        /// Number of instructions already stored.
        count: usize,
    },
    /// The builder cannot assign another constant index representable as `u32`.
    #[error("cannot represent constant index {count} as u32")]
    ConstantIndexOverflow {
        /// Number of constants already stored.
        count: usize,
    },
    /// The builder cannot assign another host import index representable as `u32`.
    #[error("cannot represent host import index {count} as u32")]
    HostImportIndexOverflow {
        /// Number of host imports already stored.
        count: usize,
    },
    /// The builder cannot declare another local slot.
    #[error("cannot declare another local slot after {count} slots")]
    LocalIndexOverflow {
        /// Number of local slots already declared.
        count: u32,
    },
}
