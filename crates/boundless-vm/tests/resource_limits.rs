mod support;

use std::sync::Arc;

use boundless_bytecode::{Instruction, Value};
use boundless_vm::{VirtualMachine, VmError, VmInitError, VmResource, VmStatus};

use support::{config, machine, program};

/**
 * Verifies a zero local limit supports a program declaring no locals.
 */
#[test]
fn zero_local_limit_supports_empty_locals() {
    let mut vm = machine(
        program(vec![Instruction::Nop, Instruction::Halt], Vec::new(), 0),
        config(1, 0),
    );

    assert!(vm.locals().is_empty());
    assert_eq!(vm.run(2).unwrap().executed_instructions, 2);
    assert_eq!(vm.status(), VmStatus::Halted);
}

/**
 * Verifies a local count exactly equal to the configured limit is accepted.
 */
#[test]
fn local_count_equal_to_limit_is_accepted() {
    let mut vm = machine(
        program(vec![Instruction::Halt], Vec::new(), 3),
        config(0, 3),
    );

    assert_eq!(vm.locals(), &[None, None, None]);
    assert_eq!(vm.run(1).unwrap().executed_instructions, 1);
}

/**
 * Verifies local limits are checked before potential stack allocation failure.
 */
#[test]
fn local_limit_is_checked_before_stack_allocation() {
    let program = Arc::new(program(vec![Instruction::Halt], Vec::new(), 1));
    let error = VirtualMachine::new(program, config(usize::MAX, 0))
        .err()
        .expect("initialization should fail");

    assert_eq!(
        error,
        VmInitError::LocalLimitExceeded {
            local_count: 1,
            max_locals: 0,
        }
    );
}

/**
 * Verifies a zero stack limit still permits instructions that do not push.
 */
#[test]
fn zero_stack_limit_supports_non_pushing_program() {
    let mut vm = machine(
        program(vec![Instruction::Nop, Instruction::Halt], Vec::new(), 0),
        config(0, 0),
    );

    assert_eq!(vm.run(2).unwrap().executed_instructions, 2);
    assert_eq!(vm.status(), VmStatus::Halted);
}

/**
 * Verifies stack depth exactly equal to its configured limit is accepted.
 */
#[test]
fn stack_depth_equal_to_limit_is_accepted() {
    let mut vm = machine(
        program(
            vec![
                Instruction::PushConstant(0),
                Instruction::PushConstant(0),
                Instruction::Halt,
            ],
            vec![Value::Integer(9)],
            0,
        ),
        config(2, 0),
    );

    let outcome = vm.run(3).unwrap();

    assert_eq!(outcome.executed_instructions, 3);
    assert_eq!(outcome.reason, boundless_vm::StopReason::Halted);
    assert_eq!(vm.stack(), &[Value::Integer(9), Value::Integer(9)]);
}

/**
 * Verifies `PushConstant` reports overflow without mutating execution data.
 */
#[test]
fn push_constant_overflow_is_atomic() {
    let mut vm = machine(
        program(
            vec![Instruction::PushConstant(0), Instruction::Halt],
            vec![Value::Bool(true)],
            0,
        ),
        config(0, 0),
    );

    assert_eq!(
        vm.step(),
        Err(VmError::StackOverflow {
            program_counter: 0,
            max_stack_depth: 0,
        })
    );
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert_eq!(vm.program_counter(), 0);
    assert!(vm.stack().is_empty());
}

/**
 * Verifies `LoadLocal` reports overflow without popping or altering locals.
 */
#[test]
fn load_local_overflow_is_atomic() {
    let mut vm = machine(
        program(
            vec![
                Instruction::PushConstant(0),
                Instruction::StoreLocal(0),
                Instruction::PushConstant(0),
                Instruction::LoadLocal(0),
                Instruction::Halt,
            ],
            vec![Value::Integer(4)],
            1,
        ),
        config(1, 1),
    );
    vm.run(3).unwrap();

    assert_eq!(
        vm.step(),
        Err(VmError::StackOverflow {
            program_counter: 3,
            max_stack_depth: 1,
        })
    );
    assert_eq!(vm.program_counter(), 3);
    assert_eq!(vm.stack(), &[Value::Integer(4)]);
    assert_eq!(vm.locals(), &[Some(Value::Integer(4))]);
    assert_eq!(vm.status(), VmStatus::Faulted);
}

/**
 * Verifies allocation failure is reported as a typed initialization error.
 */
#[test]
fn impossible_stack_reservation_is_reported() {
    let program = Arc::new(program(vec![Instruction::Halt], Vec::new(), 0));
    let error = VirtualMachine::new(program, config(usize::MAX, 0))
        .err()
        .expect("initialization should fail");

    assert_eq!(
        error,
        VmInitError::AllocationFailed {
            resource: VmResource::Stack,
            requested: usize::MAX,
        }
    );
}
