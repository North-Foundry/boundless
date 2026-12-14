mod support;

use std::sync::Arc;

use boundless_bytecode::{Instruction, Program, Value};
use boundless_vm::{StopReason, VirtualMachine, VmConfig, VmStatus};

use support::{config, machine, program};

/**
 * Verifies the initialized execution context and shared program accessor.
 */
#[test]
fn initialization_exposes_empty_execution_context() {
    assert_eq!(VmConfig::default(), config(1024, 4096));
    let program = Arc::new(program(vec![Instruction::Halt], Vec::new(), 2));
    let config = config(4, 2);
    let vm = VirtualMachine::new(Arc::clone(&program), config).unwrap();

    assert_eq!(vm.status(), VmStatus::Ready);
    assert_eq!(vm.program_counter(), 0);
    assert!(vm.stack().is_empty());
    assert_eq!(vm.locals(), &[None, None]);
    assert!(std::ptr::eq(vm.program(), program.as_ref()));
    assert_eq!(vm.config(), &config);
}

/**
 * Verifies a single `Halt` counts as one instruction and remains at index zero.
 */
#[test]
fn halt_only_program_counts_one_instruction() {
    let mut vm = machine(
        program(vec![Instruction::Halt], Vec::new(), 0),
        config(0, 0),
    );

    let outcome = vm.run(1).unwrap();

    assert_eq!(outcome.executed_instructions, 1);
    assert_eq!(outcome.reason, StopReason::Halted);
    assert_eq!(vm.program_counter(), 0);
    assert_eq!(vm.status(), VmStatus::Halted);

    vm.reset();
    let huge_budget = vm.run(usize::MAX).unwrap();
    assert_eq!(huge_budget.executed_instructions, 1);
    assert_eq!(huge_budget.reason, StopReason::Halted);
    assert_eq!(vm.program_counter(), 0);
}

/**
 * Verifies multiple VMs share one program with independent mutable context.
 */
#[test]
fn shared_program_instances_are_independent() {
    let program = Arc::new(program(
        vec![
            Instruction::PushConstant(0),
            Instruction::StoreLocal(0),
            Instruction::Halt,
        ],
        vec![Value::Integer(11)],
        1,
    ));
    let config = VmConfig::default();
    let mut first = VirtualMachine::new(Arc::clone(&program), config).unwrap();
    let second = VirtualMachine::new(Arc::clone(&program), config).unwrap();

    first.run(2).unwrap();

    assert_eq!(first.locals(), &[Some(Value::Integer(11))]);
    assert_eq!(first.program_counter(), 2);
    assert_eq!(second.locals(), &[None]);
    assert_eq!(second.program_counter(), 0);
    assert_eq!(second.status(), VmStatus::Ready);
}

/**
 * Verifies the documented partial-execution example across three calls.
 */
#[test]
fn incremental_execution_preserves_context() {
    let mut vm = machine(
        program(
            vec![
                Instruction::PushConstant(0),
                Instruction::StoreLocal(0),
                Instruction::LoadLocal(0),
                Instruction::StoreLocal(1),
                Instruction::Halt,
            ],
            vec![Value::Integer(50)],
            2,
        ),
        config(2, 2),
    );

    let first = vm.run(2).unwrap();
    assert_eq!(first.executed_instructions, 2);
    assert_eq!(first.reason, StopReason::BudgetExhausted);
    assert_eq!(vm.program_counter(), 2);
    assert!(vm.stack().is_empty());
    assert_eq!(vm.locals(), &[Some(Value::Integer(50)), None]);
    assert_eq!(vm.status(), VmStatus::Suspended);

    let second = vm.run(1).unwrap();
    assert_eq!(second.executed_instructions, 1);
    assert_eq!(second.reason, StopReason::BudgetExhausted);
    assert_eq!(vm.program_counter(), 3);
    assert_eq!(vm.stack(), &[Value::Integer(50)]);
    assert_eq!(vm.locals(), &[Some(Value::Integer(50)), None]);

    let third = vm.run(100).unwrap();
    assert_eq!(third.executed_instructions, 2);
    assert_eq!(third.reason, StopReason::Halted);
    assert_eq!(vm.program_counter(), 4);
    assert!(vm.stack().is_empty());
    assert_eq!(
        vm.locals(),
        &[Some(Value::Integer(50)), Some(Value::Integer(50))]
    );
    assert_eq!(vm.status(), VmStatus::Halted);
}

/**
 * Verifies `step` and `run` can be mixed without losing execution context.
 */
#[test]
fn step_and_run_can_be_mixed() {
    let mut vm = machine(
        program(
            vec![
                Instruction::Nop,
                Instruction::Nop,
                Instruction::Nop,
                Instruction::Halt,
            ],
            Vec::new(),
            0,
        ),
        config(1, 0),
    );

    vm.step().unwrap();
    assert_eq!(vm.program_counter(), 1);
    assert_eq!(vm.run(1).unwrap().executed_instructions, 1);
    assert_eq!(vm.program_counter(), 2);
    vm.step().unwrap();
    assert_eq!(vm.program_counter(), 3);
    assert_eq!(vm.run(1).unwrap().reason, StopReason::Halted);
    assert_eq!(vm.status(), VmStatus::Halted);
}

/**
 * Verifies zero budgets leave ready and suspended states unchanged.
 */
#[test]
fn zero_budget_preserves_state() {
    let mut vm = machine(
        program(vec![Instruction::Nop, Instruction::Halt], Vec::new(), 0),
        config(1, 0),
    );

    let ready = vm.run(0).unwrap();
    assert_eq!(ready.executed_instructions, 0);
    assert_eq!(ready.reason, StopReason::BudgetExhausted);
    assert_eq!(vm.status(), VmStatus::Ready);
    assert_eq!(vm.program_counter(), 0);

    vm.run(1).unwrap();
    assert_eq!(vm.status(), VmStatus::Suspended);
    let suspended = vm.run(0).unwrap();
    assert_eq!(suspended.executed_instructions, 0);
    assert_eq!(vm.status(), VmStatus::Suspended);
    assert_eq!(vm.program_counter(), 1);
}

/**
 * Verifies budgets smaller than, equal to, and greater than the remaining work.
 */
#[test]
fn instruction_budget_stops_at_exact_boundaries() {
    let program = || {
        program(
            vec![
                Instruction::Nop,
                Instruction::Nop,
                Instruction::Nop,
                Instruction::Halt,
            ],
            Vec::new(),
            0,
        )
    };
    let mut vm = machine(program(), config(1, 0));

    let one = vm.run(1).unwrap();
    assert_eq!(one.executed_instructions, 1);
    assert_eq!(one.reason, StopReason::BudgetExhausted);
    assert_eq!(vm.program_counter(), 1);

    let smaller = vm.run(1).unwrap();
    assert_eq!(smaller.executed_instructions, 1);
    assert_eq!(smaller.reason, StopReason::BudgetExhausted);

    let equal = vm.run(2).unwrap();
    assert_eq!(equal.executed_instructions, 2);
    assert_eq!(equal.reason, StopReason::Halted);
    assert_eq!(vm.program_counter(), 3);

    let mut vm = machine(program(), config(1, 0));
    let greater = vm.run(100).unwrap();
    assert_eq!(greater.executed_instructions, 4);
    assert_eq!(greater.reason, StopReason::Halted);
}

/**
 * Verifies exhaustion immediately before `Halt` and repeated halted calls.
 */
#[test]
fn halt_boundary_and_repeated_calls() {
    let mut vm = machine(
        program(vec![Instruction::Nop, Instruction::Halt], Vec::new(), 0),
        config(1, 0),
    );

    let before_halt = vm.run(1).unwrap();
    assert_eq!(before_halt.reason, StopReason::BudgetExhausted);
    assert_eq!(vm.program_counter(), 1);
    assert_eq!(vm.status(), VmStatus::Suspended);

    let halted = vm.run(1).unwrap();
    assert_eq!(halted.executed_instructions, 1);
    assert_eq!(halted.reason, StopReason::Halted);
    let pc = vm.program_counter();

    let repeated_run = vm.run(10).unwrap();
    assert_eq!(repeated_run.executed_instructions, 0);
    assert_eq!(repeated_run.reason, StopReason::Halted);
    let repeated_zero = vm.run(0).unwrap();
    assert_eq!(repeated_zero.executed_instructions, 0);
    assert_eq!(repeated_zero.reason, StopReason::Halted);
    assert_eq!(vm.step().unwrap(), boundless_vm::StepOutcome::Halted);
    assert_eq!(vm.program_counter(), pc);
    assert_eq!(vm.status(), VmStatus::Halted);
}

/**
 * Verify a VM is reset to the initial state while preserving identity and config.
 */
fn assert_reset_state(vm: &VirtualMachine, program: &Program, config: VmConfig) {
    let local_count = usize::try_from(program.local_count()).expect("test locals fit usize");
    assert_eq!(vm.status(), VmStatus::Ready);
    assert_eq!(vm.program_counter(), 0);
    assert!(vm.stack().is_empty());
    assert_eq!(vm.locals(), vec![None; local_count]);
    assert!(std::ptr::eq(vm.program(), program));
    assert_eq!(vm.config(), &config);
}

/**
 * Verifies reset works from ready, suspended, halted, and faulted states.
 */
#[test]
fn reset_works_from_every_state() {
    let config = config(2, 1);
    let runnable = Arc::new(program(
        vec![
            Instruction::PushConstant(0),
            Instruction::StoreLocal(0),
            Instruction::Halt,
        ],
        vec![Value::Integer(7)],
        1,
    ));

    let mut ready = VirtualMachine::new(Arc::clone(&runnable), config).unwrap();
    ready.reset();
    assert_reset_state(&ready, runnable.as_ref(), config);

    let mut suspended = VirtualMachine::new(Arc::clone(&runnable), config).unwrap();
    suspended.run(1).unwrap();
    suspended.reset();
    assert_reset_state(&suspended, runnable.as_ref(), config);

    let mut halted = VirtualMachine::new(Arc::clone(&runnable), config).unwrap();
    halted.run(10).unwrap();
    halted.reset();
    assert_reset_state(&halted, runnable.as_ref(), config);

    let faulting = Arc::new(program(
        vec![Instruction::LoadLocal(0), Instruction::Halt],
        Vec::new(),
        1,
    ));
    let mut faulted = VirtualMachine::new(Arc::clone(&faulting), config).unwrap();
    assert!(faulted.step().is_err());
    faulted.reset();
    assert_reset_state(&faulted, faulting.as_ref(), config);
}

/**
 * Verifies resetting a halted VM allows deterministic repeated execution.
 */
#[test]
fn reset_allows_program_reuse_with_identical_results() {
    let mut vm = machine(
        program(
            vec![
                Instruction::PushConstant(0),
                Instruction::StoreLocal(0),
                Instruction::PushConstant(1),
                Instruction::JumpIfFalse(5),
                Instruction::StoreLocal(0),
                Instruction::LoadLocal(0),
                Instruction::StoreLocal(1),
                Instruction::Halt,
            ],
            vec![Value::Integer(10), Value::Bool(false)],
            2,
        ),
        config(2, 2),
    );

    let first = vm.run(100).unwrap();
    assert_eq!(first.executed_instructions, 7);
    assert_eq!(first.reason, StopReason::Halted);
    let expected = (
        vm.program_counter(),
        vm.status(),
        vm.stack().to_vec(),
        vm.locals().to_vec(),
    );
    assert_eq!(expected.0, 7);
    assert_eq!(
        expected.3,
        vec![Some(Value::Integer(10)), Some(Value::Integer(10))]
    );

    vm.reset();
    assert_eq!(vm.status(), VmStatus::Ready);
    assert_eq!(vm.program_counter(), 0);
    assert!(vm.stack().is_empty());
    assert_eq!(vm.locals(), &[None, None]);

    let second = vm.run(100).unwrap();
    assert_eq!(second, first);
    assert_eq!(
        (
            vm.program_counter(),
            vm.status(),
            vm.stack().to_vec(),
            vm.locals().to_vec(),
        ),
        expected
    );
}

/**
 * Verifies resetting after a fault clears state and repeats the deterministic error.
 */
#[test]
fn reset_after_fault_repeats_deterministic_error() {
    let mut vm = machine(
        program(
            vec![Instruction::LoadLocal(0), Instruction::Halt],
            Vec::new(),
            1,
        ),
        config(1, 1),
    );

    let first = vm.run(10).unwrap_err();
    assert_eq!(
        first,
        boundless_vm::VmError::UninitializedLocal {
            program_counter: 0,
            local_index: 0,
        }
    );
    vm.reset();
    assert_eq!(vm.status(), VmStatus::Ready);
    assert_eq!(vm.program_counter(), 0);
    assert!(vm.stack().is_empty());

    let second = vm.run(10).unwrap_err();
    assert_eq!(second, first);
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert_eq!(vm.program_counter(), 0);
}
