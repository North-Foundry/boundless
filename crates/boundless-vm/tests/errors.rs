mod support;

use boundless_bytecode::{Instruction, Value};
use boundless_vm::{StepOutcome, ValueKind, VmError, VmStatus};

use support::{config, machine, program};

/**
 * Verifies `StoreLocal` underflow faults without changing locals or stack.
 */
#[test]
fn store_local_underflow_is_atomic() {
    let mut vm = machine(
        program(
            vec![Instruction::StoreLocal(0), Instruction::Halt],
            Vec::new(),
            1,
        ),
        config(1, 1),
    );

    assert_eq!(
        vm.step(),
        Err(VmError::StackUnderflow { program_counter: 0 })
    );
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert_eq!(vm.program_counter(), 0);
    assert!(vm.stack().is_empty());
    assert_eq!(vm.locals(), &[None]);
}

/**
 * Verifies `JumpIfFalse` underflow faults without moving the program counter.
 */
#[test]
fn jump_if_false_underflow_is_atomic() {
    let mut vm = machine(
        program(
            vec![Instruction::JumpIfFalse(1), Instruction::Halt],
            Vec::new(),
            0,
        ),
        config(1, 0),
    );

    assert_eq!(
        vm.step(),
        Err(VmError::StackUnderflow { program_counter: 0 })
    );
    assert_eq!(vm.program_counter(), 0);
    assert!(vm.stack().is_empty());
    assert_eq!(vm.status(), VmStatus::Faulted);
}

/**
 * Verifies reading an uninitialized local fails with the local index.
 */
#[test]
fn uninitialized_local_is_reported() {
    let mut vm = machine(
        program(
            vec![Instruction::LoadLocal(0), Instruction::Halt],
            Vec::new(),
            1,
        ),
        config(1, 1),
    );

    assert_eq!(
        vm.step(),
        Err(VmError::UninitializedLocal {
            program_counter: 0,
            local_index: 0,
        })
    );
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert_eq!(vm.program_counter(), 0);
    assert!(vm.stack().is_empty());
}

/**
 * Verify a failing condition preserves stack and local execution data.
 */
fn assert_invalid_condition_preserves_data(condition: Value, expected: ValueKind) {
    let mut vm = machine(
        program(
            vec![
                Instruction::PushConstant(0),
                Instruction::JumpIfFalse(2),
                Instruction::Halt,
            ],
            vec![condition],
            0,
        ),
        config(2, 0),
    );
    vm.step().unwrap();

    assert_eq!(
        vm.step(),
        Err(VmError::InvalidConditionType {
            program_counter: 1,
            actual: expected,
        })
    );
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert_eq!(vm.program_counter(), 1);
    assert_eq!(vm.stack(), &[condition]);
}

/**
 * Verifies integer conditions are rejected without implicit conversion.
 */
#[test]
fn integer_condition_is_rejected() {
    assert_invalid_condition_preserves_data(Value::Integer(1), ValueKind::Integer);
}

/**
 * Verifies floating-point conditions are rejected without implicit conversion.
 */
#[test]
fn floating_point_condition_is_rejected() {
    assert_invalid_condition_preserves_data(Value::Float(1.0), ValueKind::Float);
}

/**
 * Verifies a faulted VM refuses further execution without state changes.
 */
#[test]
fn execution_after_fault_is_rejected() {
    let mut vm = machine(
        program(
            vec![
                Instruction::PushConstant(0),
                Instruction::JumpIfFalse(2),
                Instruction::Halt,
            ],
            vec![Value::Integer(1)],
            0,
        ),
        config(2, 0),
    );
    vm.step().unwrap();
    assert!(vm.step().is_err());
    let program_counter = vm.program_counter();
    let stack = vm.stack().to_vec();
    let locals = vm.locals().to_vec();

    assert_eq!(
        vm.step(),
        Err(VmError::InvalidExecutionState {
            status: VmStatus::Faulted,
        })
    );
    assert_eq!(
        vm.run(0),
        Err(VmError::InvalidExecutionState {
            status: VmStatus::Faulted,
        })
    );
    assert_eq!(
        vm.run(1),
        Err(VmError::InvalidExecutionState {
            status: VmStatus::Faulted,
        })
    );
    assert_eq!(vm.program_counter(), program_counter);
    assert_eq!(vm.stack(), stack.as_slice());
    assert_eq!(vm.locals(), locals.as_slice());
    assert_eq!(vm.status(), VmStatus::Faulted);
}

/**
 * Verifies a later fault preserves work completed by earlier instructions.
 */
#[test]
fn fault_preserves_previously_completed_instructions() {
    let mut vm = machine(
        program(
            vec![
                Instruction::PushConstant(0),
                Instruction::StoreLocal(0),
                Instruction::PushConstant(1),
                Instruction::JumpIfFalse(4),
                Instruction::Halt,
            ],
            vec![Value::Integer(50), Value::Integer(9)],
            1,
        ),
        config(2, 1),
    );
    assert_eq!(vm.step(), Ok(StepOutcome::Advanced));
    assert_eq!(vm.step(), Ok(StepOutcome::Advanced));
    assert_eq!(vm.step(), Ok(StepOutcome::Advanced));

    assert_eq!(
        vm.step(),
        Err(VmError::InvalidConditionType {
            program_counter: 3,
            actual: ValueKind::Integer,
        })
    );
    assert_eq!(vm.locals(), &[Some(Value::Integer(50))]);
    assert_eq!(vm.stack(), &[Value::Integer(9)]);
    assert_eq!(vm.program_counter(), 3);
    assert_eq!(vm.status(), VmStatus::Faulted);
}

/**
 * Verifies a single `run` call reports stack underflow after committing earlier work.
 */
#[test]
fn run_reports_stack_underflow_and_preserves_prior_work() {
    let mut vm = machine(
        program(
            vec![
                Instruction::PushConstant(0),
                Instruction::StoreLocal(0),
                Instruction::StoreLocal(1),
                Instruction::PushConstant(0),
                Instruction::Halt,
            ],
            vec![Value::Integer(50)],
            2,
        ),
        config(1, 2),
    );

    assert_eq!(
        vm.run(10),
        Err(VmError::StackUnderflow { program_counter: 2 })
    );
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert_eq!(vm.program_counter(), 2);
    assert!(vm.stack().is_empty());
    assert_eq!(vm.locals(), &[Some(Value::Integer(50)), None]);
}

/**
 * Verifies a single `run` call reports stack overflow and preserves the operand.
 */
#[test]
fn run_reports_stack_overflow_and_preserves_prior_work() {
    let mut vm = machine(
        program(
            vec![
                Instruction::PushConstant(0),
                Instruction::PushConstant(0),
                Instruction::Halt,
            ],
            vec![Value::Integer(7)],
            0,
        ),
        config(1, 0),
    );

    assert_eq!(
        vm.run(10),
        Err(VmError::StackOverflow {
            program_counter: 1,
            max_stack_depth: 1,
        })
    );
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert_eq!(vm.program_counter(), 1);
    assert_eq!(vm.stack(), &[Value::Integer(7)]);
}

/**
 * Verify a single `run` call rejects an invalid condition while preserving data.
 */
fn assert_run_rejects_condition(condition: Value, expected: ValueKind) {
    let mut vm = machine(
        program(
            vec![
                Instruction::PushConstant(0),
                Instruction::StoreLocal(0),
                Instruction::PushConstant(1),
                Instruction::JumpIfFalse(4),
                Instruction::Halt,
            ],
            vec![Value::Integer(5), condition],
            1,
        ),
        config(2, 1),
    );

    assert_eq!(
        vm.run(10),
        Err(VmError::InvalidConditionType {
            program_counter: 3,
            actual: expected,
        })
    );
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert_eq!(vm.program_counter(), 3);
    assert_eq!(vm.stack(), &[condition]);
    assert_eq!(vm.locals(), &[Some(Value::Integer(5))]);
}

/**
 * Verifies `run` rejects an integer condition without implicit conversion.
 */
#[test]
fn run_reports_invalid_integer_condition() {
    assert_run_rejects_condition(Value::Integer(1), ValueKind::Integer);
}

/**
 * Verifies `run` rejects a floating-point condition without implicit conversion.
 */
#[test]
fn run_reports_invalid_float_condition() {
    assert_run_rejects_condition(Value::Float(1.0), ValueKind::Float);
}

/**
 * Verifies a single `run` call reports an uninitialized local after prior work.
 */
#[test]
fn run_reports_uninitialized_local_and_preserves_prior_work() {
    let mut vm = machine(
        program(
            vec![
                Instruction::PushConstant(0),
                Instruction::StoreLocal(0),
                Instruction::LoadLocal(1),
                Instruction::Halt,
            ],
            vec![Value::Integer(9)],
            2,
        ),
        config(1, 2),
    );

    assert_eq!(
        vm.run(10),
        Err(VmError::UninitializedLocal {
            program_counter: 2,
            local_index: 1,
        })
    );
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert_eq!(vm.program_counter(), 2);
    assert!(vm.stack().is_empty());
    assert_eq!(vm.locals(), &[Some(Value::Integer(9)), None]);
}
