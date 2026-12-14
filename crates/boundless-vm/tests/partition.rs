mod common;

use std::sync::Arc;

use boundless_bytecode::{Instruction, Program, Value};
use boundless_vm::{
    RunOutcome, StepOutcome, StopReason, VirtualMachine, VmConfig, VmError, VmStatus,
};
use common::reference::ReferenceMachine;
use common::snapshot::{BitValue, snapshot_locals, snapshot_values};

#[derive(Clone, Copy)]
enum Action {
    Step,
    Run(usize),
}

#[derive(Debug, PartialEq, Eq)]
enum ActionOutcome {
    Step(Result<StepOutcome, VmError>),
    Run(Result<RunOutcome, VmError>),
}

impl ActionOutcome {
    /**
     * Report whether the action produced a typed execution error.
     */
    fn is_err(&self) -> bool {
        match self {
            Self::Step(result) => result.is_err(),
            Self::Run(result) => result.is_err(),
        }
    }
}

/**
 * Complete observable execution state with exact float bit patterns.
 */
#[derive(Clone, Debug, PartialEq, Eq)]
struct ExecutionSnapshot {
    program_counter: usize,
    status: VmStatus,
    stack: Vec<BitValue>,
    locals: Vec<Option<BitValue>>,
}

/**
 * Execute one action against the production VM.
 */
fn apply_production(vm: &mut VirtualMachine, action: Action) -> ActionOutcome {
    match action {
        Action::Step => ActionOutcome::Step(vm.step()),
        Action::Run(budget) => ActionOutcome::Run(vm.run(budget)),
    }
}

/**
 * Execute one action against the reference interpreter.
 */
fn apply_reference(vm: &mut ReferenceMachine<'_>, action: Action) -> ActionOutcome {
    match action {
        Action::Step => ActionOutcome::Step(vm.step()),
        Action::Run(budget) => ActionOutcome::Run(vm.run(budget)),
    }
}

/**
 * Capture production VM state.
 */
fn snapshot(vm: &VirtualMachine) -> ExecutionSnapshot {
    ExecutionSnapshot {
        program_counter: vm.program_counter(),
        status: vm.status(),
        stack: snapshot_values(vm.stack()),
        locals: snapshot_locals(vm.locals()),
    }
}

/**
 * Capture reference interpreter state.
 */
fn reference_snapshot(vm: &ReferenceMachine<'_>) -> ExecutionSnapshot {
    ExecutionSnapshot {
        program_counter: vm.program_counter(),
        status: vm.status(),
        stack: snapshot_values(vm.stack()),
        locals: snapshot_locals(vm.locals()),
    }
}

/**
 * Assert production and reference state match after an action.
 */
fn assert_same_state(
    production: &VirtualMachine,
    reference: &ReferenceMachine<'_>,
    label: &str,
    action_index: usize,
) {
    assert_eq!(
        snapshot(production),
        reference_snapshot(reference),
        "{label} action {action_index}"
    );
}

/**
 * Result of running a schedule with equivalence checking and boundary capture.
 */
struct ScheduleResult {
    executed_instructions: usize,
    final_snapshot: ExecutionSnapshot,
    boundaries: Vec<(usize, ExecutionSnapshot)>,
}

/**
 * Execute a schedule on both implementations and compare at every boundary.
 */
fn execute_schedule(
    program: &Arc<Program>,
    config: VmConfig,
    actions: &[Action],
    boundary_marks: &[usize],
    label: &str,
) -> ScheduleResult {
    let mut production = VirtualMachine::new(Arc::clone(program), config).unwrap();
    let mut reference = ReferenceMachine::new(program.as_ref(), config);
    let mut executed_instructions = 0;
    let mut boundaries = Vec::new();
    let mut next_boundary = 0;

    for (action_index, action) in actions.iter().copied().enumerate() {
        let was_active = matches!(production.status(), VmStatus::Ready | VmStatus::Suspended);
        let production_outcome = apply_production(&mut production, action);
        let reference_outcome = apply_reference(&mut reference, action);
        assert_eq!(
            production_outcome, reference_outcome,
            "{label} action {action_index}"
        );
        match &production_outcome {
            ActionOutcome::Step(Ok(_)) if was_active => executed_instructions += 1,
            ActionOutcome::Step(_) => {}
            ActionOutcome::Run(Ok(outcome)) => {
                executed_instructions += outcome.executed_instructions;
            }
            ActionOutcome::Run(Err(_)) => panic!("{label} action {action_index} faulted"),
        }
        assert_same_state(&production, &reference, label, action_index);

        while next_boundary < boundary_marks.len()
            && boundary_marks[next_boundary] < executed_instructions
        {
            next_boundary += 1;
        }
        while next_boundary < boundary_marks.len()
            && boundary_marks[next_boundary] == executed_instructions
        {
            boundaries.push((executed_instructions, snapshot(&production)));
            next_boundary += 1;
        }
    }

    let final_snapshot = snapshot(&production);
    assert_eq!(
        final_snapshot.status,
        VmStatus::Halted,
        "{label} should terminate"
    );

    let production_after_halt = production.run(5);
    let reference_after_halt = reference.run(5);
    assert_eq!(production_after_halt, reference_after_halt);
    assert_eq!(
        production_after_halt,
        Ok(RunOutcome {
            executed_instructions: 0,
            reason: StopReason::Halted,
        })
    );
    assert_eq!(
        snapshot(&production),
        final_snapshot,
        "{label} repeated call changed halted state"
    );

    ScheduleResult {
        executed_instructions,
        final_snapshot,
        boundaries,
    }
}

/**
 * Build the 1,000-instruction deterministic program used by partition tests.
 */
fn thousand_instruction_program() -> (Arc<Program>, VmConfig) {
    let mut instructions = Vec::with_capacity(1_001);
    instructions.extend([
        Instruction::PushConstant(0),
        Instruction::StoreLocal(0),
        Instruction::LoadLocal(0),
        Instruction::StoreLocal(1),
        Instruction::PushConstant(1),
        Instruction::JumpIfFalse(7),
        Instruction::Nop,
        Instruction::PushConstant(2),
        Instruction::StoreLocal(2),
        Instruction::LoadLocal(2),
    ]);
    instructions.resize(instructions.len() + 990, Instruction::Nop);
    instructions.push(Instruction::Halt);
    let program = Arc::new(
        Program::new(
            instructions,
            vec![Value::Integer(42), Value::Bool(false), Value::Float(-0.0)],
            3,
        )
        .unwrap(),
    );
    let config = VmConfig {
        max_stack_depth: 2,
        max_locals: 3,
    };
    (program, config)
}

/**
 * Extract a captured boundary snapshot by instruction count.
 */
fn boundary_snapshot(result: &ScheduleResult, executed: usize) -> Option<&ExecutionSnapshot> {
    result
        .boundaries
        .iter()
        .find(|(count, _)| *count == executed)
        .map(|(_, snapshot)| snapshot)
}

/**
 * Verify equivalent schedules produce identical state and boundaries.
 */
#[test]
fn instruction_budget_partition_invariance() {
    let (program, config) = thousand_instruction_program();
    let marks = [500, 1_000];

    let single = execute_schedule(&program, config, &[Action::Run(1_000)], &marks, "run(1000)");
    let halves = execute_schedule(
        &program,
        config,
        &[Action::Run(500), Action::Run(500)],
        &marks,
        "run(500)+run(500)",
    );
    let ones: Vec<Action> = vec![Action::Run(1); 1_000];
    let singles = execute_schedule(&program, config, &ones, &marks, "run(1) repeated");
    let varying_actions: Vec<Action> = [1, 4, 16, 64, 256, 159, 500]
        .into_iter()
        .map(Action::Run)
        .collect();
    let varying = execute_schedule(
        &program,
        config,
        &varying_actions,
        &marks,
        "varying budgets",
    );

    let mut mixed_actions = Vec::with_capacity(203);
    mixed_actions.extend(std::iter::repeat_n(Action::Step, 100));
    mixed_actions.push(Action::Run(200));
    mixed_actions.extend(std::iter::repeat_n(Action::Step, 100));
    mixed_actions.push(Action::Run(100));
    mixed_actions.push(Action::Run(500));
    let mixed = execute_schedule(&program, config, &mixed_actions, &marks, "mixed step/run");

    let schedules = [&single, &halves, &singles, &varying, &mixed];
    let expected = &single.final_snapshot;
    for schedule in schedules {
        assert_eq!(schedule.executed_instructions, 1_000);
        assert_eq!(&schedule.final_snapshot, expected);
    }
    assert_eq!(expected.program_counter, 1_000);
    assert_eq!(expected.status, VmStatus::Halted);
    assert_eq!(
        expected.locals,
        vec![
            Some(BitValue::Integer(42)),
            Some(BitValue::Integer(42)),
            Some(BitValue::Float((-0.0_f64).to_bits())),
        ]
    );
    assert_eq!(expected.stack, vec![BitValue::Float((-0.0_f64).to_bits())]);

    let expected_500 = boundary_snapshot(&halves, 500).expect("halves capture 500");
    for schedule in [&singles, &varying, &mixed] {
        assert_eq!(
            boundary_snapshot(schedule, 500),
            Some(expected_500),
            "boundary at 500 must match across partitions"
        );
    }
}

/**
 * Verify early termination is invariant to partition and is not double-counted.
 */
#[test]
fn early_termination_stops_counting_successful_instructions() {
    let program = Arc::new(
        Program::new(
            vec![
                Instruction::PushConstant(0),
                Instruction::StoreLocal(0),
                Instruction::LoadLocal(0),
                Instruction::StoreLocal(1),
                Instruction::Nop,
                Instruction::Halt,
            ],
            vec![Value::Integer(7)],
            2,
        )
        .unwrap(),
    );
    let config = VmConfig {
        max_stack_depth: 1,
        max_locals: 2,
    };

    let schedules: Vec<Vec<usize>> = vec![vec![1_000], vec![3, 3], vec![1; 12]];
    let mut expected_snapshot = None;
    for budgets in schedules {
        let expected_calls = budgets.len();
        let mut production = VirtualMachine::new(Arc::clone(&program), config).unwrap();
        let mut reference = ReferenceMachine::new(program.as_ref(), config);
        let mut executed_instructions = 0;
        let mut calls = 0;
        for (call_index, budget) in budgets.into_iter().enumerate() {
            calls += 1;
            let production_outcome = production.run(budget);
            let reference_outcome = reference.run(budget);
            assert_eq!(production_outcome, reference_outcome);
            let outcome = production_outcome.unwrap();
            executed_instructions += outcome.executed_instructions;
            assert_same_state(&production, &reference, "early halt", call_index);
        }
        assert_eq!(calls, expected_calls);
        assert_eq!(executed_instructions, 6);
        assert_eq!(production.status(), VmStatus::Halted);
        let final_snapshot = snapshot(&production);
        if let Some(expected) = &expected_snapshot {
            assert_eq!(&final_snapshot, expected);
        } else {
            expected_snapshot = Some(final_snapshot);
        }
    }
}

/**
 * Verify faults partition identically and commit only prior successful work.
 */
#[test]
fn fault_partition_invariance() {
    let program = Arc::new(
        Program::new(
            vec![
                Instruction::PushConstant(0),
                Instruction::StoreLocal(0),
                Instruction::Nop,
                Instruction::StoreLocal(1),
                Instruction::PushConstant(0),
                Instruction::Halt,
            ],
            vec![Value::Integer(5)],
            2,
        )
        .unwrap(),
    );
    let config = VmConfig {
        max_stack_depth: 1,
        max_locals: 2,
    };
    let expected_error = VmError::StackUnderflow { program_counter: 3 };
    let schedules = [
        vec![Action::Run(100)],
        vec![Action::Run(2), Action::Run(10)],
        vec![Action::Step, Action::Step, Action::Step, Action::Run(10)],
        vec![Action::Run(1); 6],
    ];

    let mut expected_snapshot = None;
    for actions in schedules {
        let mut production = VirtualMachine::new(Arc::clone(&program), config).unwrap();
        let mut reference = ReferenceMachine::new(program.as_ref(), config);
        let mut observed_error = None;
        for (action_index, action) in actions.into_iter().enumerate() {
            let production_outcome = apply_production(&mut production, action);
            let reference_outcome = apply_reference(&mut reference, action);
            assert_eq!(
                production_outcome, reference_outcome,
                "fault schedule action {action_index}"
            );
            match &production_outcome {
                ActionOutcome::Step(Err(error)) | ActionOutcome::Run(Err(error)) => {
                    observed_error = Some(error.clone());
                }
                _ => {}
            }
            assert_same_state(&production, &reference, "fault schedule", action_index);
            if production_outcome.is_err() {
                break;
            }
        }
        assert_eq!(observed_error, Some(expected_error.clone()));
        assert_eq!(production.status(), VmStatus::Faulted);
        let final_snapshot = snapshot(&production);
        assert_eq!(final_snapshot.program_counter, 3);
        assert_eq!(
            final_snapshot.locals,
            vec![Some(BitValue::Integer(5)), None]
        );
        assert!(final_snapshot.stack.is_empty());
        if let Some(expected) = &expected_snapshot {
            assert_eq!(&final_snapshot, expected);
        } else {
            expected_snapshot = Some(final_snapshot);
        }

        let production_after_fault = production.run(1);
        let reference_after_fault = reference.run(1);
        assert_eq!(production_after_fault, reference_after_fault);
        assert_eq!(
            production_after_fault,
            Err(VmError::InvalidExecutionState {
                status: VmStatus::Faulted,
            })
        );

        production.reset();
        reference.reset();
        assert_eq!(production.status(), VmStatus::Ready);
        assert_eq!(production.program_counter(), 0);
        assert_same_state(&production, &reference, "reset after fault", 0);
    }
}
