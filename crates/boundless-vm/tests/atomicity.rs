#[path = "common/snapshot.rs"]
mod snapshot;

use std::sync::Arc;

use boundless_bytecode::{Instruction, Program, Value};
use boundless_vm::{StepOutcome, ValueKind, VirtualMachine, VmConfig, VmError, VmStatus};
use snapshot::{snapshot_locals, snapshot_values};

struct FailureCase {
    name: &'static str,
    program: Program,
    config: VmConfig,
    pre_steps: usize,
    expected_error: VmError,
    expected_program_counter: usize,
    expected_stack: Vec<Value>,
    expected_locals: Vec<Option<Value>>,
}

/**
 * Verify every runtime failure preserves execution data through step and run.
 */
fn assert_failure_is_atomic(case: FailureCase) {
    let FailureCase {
        name,
        program,
        config,
        pre_steps,
        expected_error,
        expected_program_counter,
        expected_stack,
        expected_locals,
    } = case;
    let program = Arc::new(program);
    let expected_stack = snapshot_values(&expected_stack);
    let expected_locals = snapshot_locals(&expected_locals);

    let mut step_vm = VirtualMachine::new(Arc::clone(&program), config).unwrap();
    for _ in 0..pre_steps {
        assert_eq!(
            step_vm.step(),
            Ok(StepOutcome::Advanced),
            "{}: pre-step should succeed",
            name
        );
    }
    assert_eq!(
        step_vm.program_counter(),
        expected_program_counter,
        "{}",
        name
    );
    assert_eq!(snapshot_values(step_vm.stack()), expected_stack);
    assert_eq!(snapshot_locals(step_vm.locals()), expected_locals);

    let step_error = step_vm.step().unwrap_err();
    assert_eq!(step_error, expected_error, "{name}");
    assert_eq!(step_vm.status(), VmStatus::Faulted);
    assert_eq!(step_vm.program_counter(), expected_program_counter);
    assert_eq!(snapshot_values(step_vm.stack()), expected_stack);
    assert_eq!(snapshot_locals(step_vm.locals()), expected_locals);
    assert_post_fault_rejection(
        &mut step_vm,
        name,
        expected_program_counter,
        &expected_stack,
        &expected_locals,
    );

    let mut run_vm = VirtualMachine::new(program, config).unwrap();
    let run_error = run_vm
        .run(pre_steps + 10)
        .expect_err("failing run should return an error");
    assert_eq!(run_error, expected_error, "{name}");
    assert_eq!(run_vm.status(), VmStatus::Faulted);
    assert_eq!(run_vm.program_counter(), expected_program_counter);
    assert_eq!(snapshot_values(run_vm.stack()), expected_stack);
    assert_eq!(snapshot_locals(run_vm.locals()), expected_locals);
    assert_post_fault_rejection(
        &mut run_vm,
        name,
        expected_program_counter,
        &expected_stack,
        &expected_locals,
    );
}

/**
 * Verify execution after a fault is rejected without changing preserved state.
 */
fn assert_post_fault_rejection(
    vm: &mut VirtualMachine,
    name: &str,
    expected_program_counter: usize,
    expected_stack: &[snapshot::BitValue],
    expected_locals: &[Option<snapshot::BitValue>],
) {
    let expected_state = VmError::InvalidExecutionState {
        status: VmStatus::Faulted,
    };
    assert_eq!(vm.step(), Err(expected_state.clone()), "{name}");
    assert_eq!(vm.run(0), Err(expected_state.clone()), "{name}");
    assert_eq!(vm.run(10), Err(expected_state), "{name}");
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert_eq!(vm.program_counter(), expected_program_counter);
    assert_eq!(snapshot_values(vm.stack()), expected_stack);
    assert_eq!(snapshot_locals(vm.locals()), expected_locals);
}

/**
 * Verify all reachable runtime failures are atomic through both execution APIs.
 */
#[test]
fn runtime_failures_are_systematically_atomic() {
    let cases = vec![
        FailureCase {
            name: "push constant overflow",
            program: Program::new(
                vec![
                    Instruction::PushConstant(0),
                    Instruction::PushConstant(0),
                    Instruction::Halt,
                ],
                vec![Value::Integer(7)],
                0,
            )
            .unwrap(),
            config: VmConfig {
                max_stack_depth: 1,
                max_locals: 0,
            },
            pre_steps: 1,
            expected_error: VmError::StackOverflow {
                program_counter: 1,
                max_stack_depth: 1,
            },
            expected_program_counter: 1,
            expected_stack: vec![Value::Integer(7)],
            expected_locals: Vec::new(),
        },
        FailureCase {
            name: "load local overflow",
            program: Program::new(
                vec![
                    Instruction::PushConstant(0),
                    Instruction::StoreLocal(0),
                    Instruction::PushConstant(0),
                    Instruction::LoadLocal(0),
                    Instruction::Halt,
                ],
                vec![Value::Integer(4)],
                1,
            )
            .unwrap(),
            config: VmConfig {
                max_stack_depth: 1,
                max_locals: 1,
            },
            pre_steps: 3,
            expected_error: VmError::StackOverflow {
                program_counter: 3,
                max_stack_depth: 1,
            },
            expected_program_counter: 3,
            expected_stack: vec![Value::Integer(4)],
            expected_locals: vec![Some(Value::Integer(4))],
        },
        FailureCase {
            name: "load uninitialized local",
            program: Program::new(
                vec![
                    Instruction::Nop,
                    Instruction::LoadLocal(0),
                    Instruction::Halt,
                ],
                Vec::new(),
                1,
            )
            .unwrap(),
            config: VmConfig {
                max_stack_depth: 1,
                max_locals: 1,
            },
            pre_steps: 1,
            expected_error: VmError::UninitializedLocal {
                program_counter: 1,
                local_index: 0,
            },
            expected_program_counter: 1,
            expected_stack: Vec::new(),
            expected_locals: vec![None],
        },
        FailureCase {
            name: "store local underflow",
            program: Program::new(
                vec![
                    Instruction::Nop,
                    Instruction::StoreLocal(0),
                    Instruction::Halt,
                ],
                Vec::new(),
                1,
            )
            .unwrap(),
            config: VmConfig {
                max_stack_depth: 1,
                max_locals: 1,
            },
            pre_steps: 1,
            expected_error: VmError::StackUnderflow { program_counter: 1 },
            expected_program_counter: 1,
            expected_stack: Vec::new(),
            expected_locals: vec![None],
        },
        FailureCase {
            name: "conditional jump underflow",
            program: Program::new(
                vec![
                    Instruction::Nop,
                    Instruction::JumpIfFalse(2),
                    Instruction::Halt,
                ],
                Vec::new(),
                0,
            )
            .unwrap(),
            config: VmConfig {
                max_stack_depth: 1,
                max_locals: 0,
            },
            pre_steps: 1,
            expected_error: VmError::StackUnderflow { program_counter: 1 },
            expected_program_counter: 1,
            expected_stack: Vec::new(),
            expected_locals: Vec::new(),
        },
        FailureCase {
            name: "integer condition",
            program: Program::new(
                vec![
                    Instruction::PushConstant(0),
                    Instruction::StoreLocal(0),
                    Instruction::PushConstant(1),
                    Instruction::JumpIfFalse(4),
                    Instruction::Halt,
                ],
                vec![Value::Integer(5), Value::Integer(1)],
                1,
            )
            .unwrap(),
            config: VmConfig {
                max_stack_depth: 2,
                max_locals: 1,
            },
            pre_steps: 3,
            expected_error: VmError::InvalidConditionType {
                program_counter: 3,
                actual: ValueKind::Integer,
            },
            expected_program_counter: 3,
            expected_stack: vec![Value::Integer(1)],
            expected_locals: vec![Some(Value::Integer(5))],
        },
        FailureCase {
            name: "float condition",
            program: Program::new(
                vec![
                    Instruction::PushConstant(0),
                    Instruction::StoreLocal(0),
                    Instruction::PushConstant(1),
                    Instruction::JumpIfFalse(4),
                    Instruction::Halt,
                ],
                vec![Value::Integer(5), Value::Float(1.0)],
                1,
            )
            .unwrap(),
            config: VmConfig {
                max_stack_depth: 2,
                max_locals: 1,
            },
            pre_steps: 3,
            expected_error: VmError::InvalidConditionType {
                program_counter: 3,
                actual: ValueKind::Float,
            },
            expected_program_counter: 3,
            expected_stack: vec![Value::Float(1.0)],
            expected_locals: vec![Some(Value::Integer(5))],
        },
    ];

    for case in cases {
        assert_failure_is_atomic(case);
    }
}
