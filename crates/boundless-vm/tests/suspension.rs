mod support;

use boundless_bytecode::{Instruction, Value};
use boundless_vm::{StepOutcome, StopReason, VirtualMachine, VmStatus};

use support::{config, machine, program};

/**
 * Build the deterministic program used to compare execution strategies.
 */
fn strategy_program() -> boundless_bytecode::Program {
    program(
        vec![
            Instruction::PushConstant(0),
            Instruction::StoreLocal(0),
            Instruction::PushConstant(1),
            Instruction::StoreLocal(1),
            Instruction::LoadLocal(0),
            Instruction::PushConstant(2),
            Instruction::JumpIfFalse(8),
            Instruction::Nop,
            Instruction::PushConstant(3),
            Instruction::StoreLocal(2),
            Instruction::Halt,
        ],
        vec![
            Value::Integer(10),
            Value::Integer(20),
            Value::Bool(false),
            Value::Integer(30),
        ],
        3,
    )
}

/**
 * Capture the externally observable execution context.
 */
fn snapshot(vm: &VirtualMachine) -> (usize, VmStatus, Vec<Value>, Vec<Option<Value>>) {
    (
        vm.program_counter(),
        vm.status(),
        vm.stack().to_vec(),
        vm.locals().to_vec(),
    )
}

/**
 * Verify all incremental execution strategies converge to identical final state.
 */
#[test]
fn execution_strategies_converge() {
    let config = config(4, 3);

    let mut single_budget = machine(strategy_program(), config);
    let single = single_budget.run(100).unwrap();
    assert_eq!(single.reason, StopReason::Halted);
    let expected = snapshot(&single_budget);

    let mut single_steps = machine(strategy_program(), config);
    for _ in 0..100 {
        if single_steps.step().unwrap() == StepOutcome::Halted {
            break;
        }
    }
    assert_eq!(snapshot(&single_steps), expected);

    let mut one_instruction = machine(strategy_program(), config);
    for _ in 0..100 {
        let outcome = one_instruction.run(1).unwrap();
        if outcome.reason == StopReason::Halted {
            break;
        }
    }
    assert_eq!(snapshot(&one_instruction), expected);

    let mut two_instructions = machine(strategy_program(), config);
    for _ in 0..100 {
        let outcome = two_instructions.run(2).unwrap();
        if outcome.reason == StopReason::Halted {
            break;
        }
    }
    assert_eq!(snapshot(&two_instructions), expected);

    let budgets = [1, 3, 0, 2, 5];
    let mut varying = machine(strategy_program(), config);
    for budget in budgets.into_iter().cycle().take(100) {
        let outcome = varying.run(budget).unwrap();
        if outcome.reason == StopReason::Halted {
            break;
        }
    }
    assert_eq!(snapshot(&varying), expected);

    let mut mixed = machine(strategy_program(), config);
    for _ in 0..100 {
        if mixed.step().unwrap() == StepOutcome::Halted {
            break;
        }
        if mixed.run(2).unwrap().reason == StopReason::Halted {
            break;
        }
    }
    assert_eq!(snapshot(&mixed), expected);
}

/**
 * Verifies stack values and locals survive suspension between execution calls.
 */
#[test]
fn stack_and_locals_survive_suspension() {
    let mut vm = machine(
        program(
            vec![
                Instruction::PushConstant(0),
                Instruction::StoreLocal(0),
                Instruction::PushConstant(1),
                Instruction::Halt,
            ],
            vec![Value::Integer(10), Value::Integer(20)],
            1,
        ),
        config(2, 1),
    );

    vm.run(2).unwrap();
    assert_eq!(vm.locals(), &[Some(Value::Integer(10))]);
    assert!(vm.stack().is_empty());
    assert_eq!(vm.status(), VmStatus::Suspended);

    vm.run(1).unwrap();
    assert_eq!(vm.locals(), &[Some(Value::Integer(10))]);
    assert_eq!(vm.stack(), &[Value::Integer(20)]);
    assert_eq!(vm.status(), VmStatus::Suspended);

    let halted = vm.run(1).unwrap();
    assert_eq!(halted.reason, StopReason::Halted);
    assert_eq!(vm.stack(), &[Value::Integer(20)]);
}

/**
 * Verifies an infinite loop consumes exactly each call's budget and resumes.
 */
#[test]
fn infinite_loop_executes_exact_budget_and_resumes() {
    let mut vm = machine(
        program(vec![Instruction::Jump(0), Instruction::Halt], Vec::new(), 0),
        config(1, 0),
    );

    let first = vm.run(1000).unwrap();
    assert_eq!(first.executed_instructions, 1000);
    assert_eq!(first.reason, StopReason::BudgetExhausted);
    assert_eq!(vm.program_counter(), 0);
    assert_eq!(vm.status(), VmStatus::Suspended);

    let second = vm.run(7).unwrap();
    assert_eq!(second.executed_instructions, 7);
    assert_eq!(second.reason, StopReason::BudgetExhausted);
    assert_eq!(vm.program_counter(), 0);
    assert_eq!(vm.status(), VmStatus::Suspended);

    let large = vm.run(100_000).unwrap();
    assert_eq!(large.executed_instructions, 100_000);
    assert_eq!(large.reason, StopReason::BudgetExhausted);
    assert_eq!(vm.program_counter(), 0);
    assert_eq!(vm.status(), VmStatus::Suspended);
}
