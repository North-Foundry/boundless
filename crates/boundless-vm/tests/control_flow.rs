mod support;

use boundless_bytecode::{Instruction, Value};
use boundless_vm::{StepOutcome, StopReason, VmStatus};

use support::{config, machine, program};

/**
 * Verifies a forward jump skips intervening instructions and reaches `Halt`.
 */
#[test]
fn forward_jump_skips_to_target() {
    let mut vm = machine(
        program(
            vec![Instruction::Jump(2), Instruction::Nop, Instruction::Halt],
            Vec::new(),
            0,
        ),
        config(2, 0),
    );

    assert_eq!(vm.step(), Ok(StepOutcome::Advanced));
    assert_eq!(vm.program_counter(), 2);
    assert_eq!(vm.status(), VmStatus::Suspended);
    assert_eq!(vm.step(), Ok(StepOutcome::Halted));
}

/**
 * Verifies a backward jump is supported and resumable.
 */
#[test]
fn backward_jump_repeats_instructions() {
    let mut vm = machine(
        program(
            vec![Instruction::Nop, Instruction::Jump(0), Instruction::Halt],
            Vec::new(),
            0,
        ),
        config(2, 0),
    );

    let first = vm.run(3).unwrap();
    assert_eq!(first.executed_instructions, 3);
    assert_eq!(first.reason, StopReason::BudgetExhausted);
    assert_eq!(vm.program_counter(), 1);
    assert_eq!(vm.status(), VmStatus::Suspended);

    let second = vm.run(1).unwrap();
    assert_eq!(second.executed_instructions, 1);
    assert_eq!(vm.program_counter(), 0);
}

/**
 * Verifies a self-jump remains suspended and resumable.
 */
#[test]
fn self_jump_remains_suspended() {
    let mut vm = machine(
        program(vec![Instruction::Jump(0), Instruction::Halt], Vec::new(), 0),
        config(2, 0),
    );

    let outcome = vm.run(5).unwrap();

    assert_eq!(outcome.executed_instructions, 5);
    assert_eq!(outcome.reason, StopReason::BudgetExhausted);
    assert_eq!(vm.program_counter(), 0);
    assert_eq!(vm.status(), VmStatus::Suspended);
}

/**
 * Verifies `JumpIfFalse` consumes a true condition and advances.
 */
#[test]
fn jump_if_false_with_true_condition_advances() {
    let mut vm = machine(
        program(
            vec![
                Instruction::PushConstant(0),
                Instruction::JumpIfFalse(3),
                Instruction::Nop,
                Instruction::Halt,
            ],
            vec![Value::Bool(true)],
            0,
        ),
        config(2, 0),
    );

    vm.run(2).unwrap();

    assert_eq!(vm.program_counter(), 2);
    assert!(vm.stack().is_empty());
    assert_eq!(vm.status(), VmStatus::Suspended);
}

/**
 * Verifies `JumpIfFalse` consumes a false condition and branches.
 */
#[test]
fn jump_if_false_with_false_condition_branches() {
    let mut vm = machine(
        program(
            vec![
                Instruction::PushConstant(0),
                Instruction::JumpIfFalse(3),
                Instruction::Nop,
                Instruction::Halt,
            ],
            vec![Value::Bool(false)],
            0,
        ),
        config(2, 0),
    );

    vm.run(2).unwrap();

    assert_eq!(vm.program_counter(), 3);
    assert!(vm.stack().is_empty());
    assert_eq!(vm.status(), VmStatus::Suspended);
}
