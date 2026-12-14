use std::sync::Arc;

use boundless_bytecode::{Instruction, Program, Value};
use boundless_vm::{VirtualMachine, VmConfig};

/**
 * Build a structurally validated test program.
 */
pub fn program(instructions: Vec<Instruction>, constants: Vec<Value>, local_count: u32) -> Program {
    Program::new(instructions, constants, local_count).expect("test program should be valid")
}

/**
 * Build a VM configuration with explicit resource limits.
 */
pub fn config(max_stack_depth: usize, max_locals: usize) -> VmConfig {
    VmConfig {
        max_stack_depth,
        max_locals,
    }
}

/**
 * Build a VM around a test program.
 */
pub fn machine(program: Program, config: VmConfig) -> VirtualMachine {
    VirtualMachine::new(Arc::new(program), config).expect("test VM should initialize")
}
