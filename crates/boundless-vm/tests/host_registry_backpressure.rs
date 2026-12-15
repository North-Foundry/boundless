use std::collections::VecDeque;
use std::sync::Arc;

use boundless_bytecode::{
    HostFunctionSignature, HostImport, Instruction, Program, Value, ValueType,
};
use boundless_vm::{
    HostError, HostOutcome, HostRegistry, StepOutcome, StopReason, VmConfig, VmStatus,
};

const QUEUE_CAPACITY: usize = 3;
const OPERATION_COUNT: usize = 100;

/**
 * Test-only application context with an independently drained bounded queue.
 */
#[derive(Debug)]
struct QueueContext {
    queue: VecDeque<i64>,
    accepted: Vec<i64>,
    would_block_attempts: usize,
    blocked_operation: Option<i64>,
}

impl QueueContext {
    /**
     * Construct an empty bounded queue with capacity three.
     */
    fn new() -> Self {
        Self {
            queue: VecDeque::with_capacity(QUEUE_CAPACITY),
            accepted: Vec::new(),
            would_block_attempts: 0,
            blocked_operation: None,
        }
    }
}

/**
 * Submit one integer operation or leave the queue unchanged on backpressure.
 */
fn submit_to_queue(
    context: &mut QueueContext,
    arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    let [Value::Integer(operation)] = arguments else {
        return HostOutcome::Failed(HostError::new(1));
    };
    if !results.is_empty() {
        return HostOutcome::Failed(HostError::new(2));
    }
    if context.queue.len() >= QUEUE_CAPACITY {
        context.would_block_attempts += 1;
        context.blocked_operation = Some(*operation);
        return HostOutcome::WouldBlock;
    }
    context.blocked_operation = None;
    context.queue.push_back(*operation);
    context.accepted.push(*operation);
    HostOutcome::Completed
}

/**
 * Build a program containing one call per integer operation followed by halt.
 */
fn operation_program() -> Arc<Program> {
    let constants: Vec<Value> = (0..OPERATION_COUNT)
        .map(|operation| Value::Integer(operation as i64))
        .collect();
    let mut instructions = Vec::with_capacity(OPERATION_COUNT * 2 + 1);
    for operation in 0..OPERATION_COUNT {
        instructions.push(Instruction::PushConstant(operation as u32));
        instructions.push(Instruction::CallHost(0));
    }
    instructions.push(Instruction::Halt);
    Arc::new(
        Program::new_with_host_imports(
            instructions,
            constants,
            0,
            vec![HostImport::new(
                "application.submit_operation",
                HostFunctionSignature::new(vec![ValueType::Integer], Vec::new()),
            )],
        )
        .unwrap(),
    )
}

/**
 * Consumer schedule controlling how many queued operations are drained and after
 * how many blocked attempts a drain occurs.
 */
#[derive(Clone, Copy, Debug)]
struct ConsumerSchedule {
    drain_per_cycle: usize,
    blocked_attempts_per_cycle: usize,
}

/**
 * Observed outcome of one complete backpressure run.
 */
#[derive(Debug, PartialEq)]
struct BackpressureReport {
    total_executed_instructions: usize,
    blocked_outcomes: usize,
    would_block_attempts: usize,
    accepted: Vec<i64>,
    consumed: Vec<i64>,
}

/**
 * Execute the submission program through the registry while an independent
 * consumer drains the bounded queue according to the supplied schedule.
 */
fn run_backpressure(budget: usize, schedule: ConsumerSchedule) -> BackpressureReport {
    let program = operation_program();
    let mut registry = HostRegistry::<QueueContext>::new();
    registry
        .register(
            "application.submit_operation",
            HostFunctionSignature::new(vec![ValueType::Integer], Vec::new()),
            submit_to_queue,
        )
        .unwrap();
    let linked = registry.link(&program).unwrap();
    let mut runtime = linked
        .virtual_machine(VmConfig {
            max_stack_depth: 1,
            max_locals: 0,
        })
        .unwrap();
    let mut context = QueueContext::new();
    let mut consumed = Vec::new();
    let mut total_executed_instructions = 0;
    let mut blocked_outcomes = 0;

    loop {
        let outcome = runtime.run(budget, &mut context).unwrap();
        assert!(outcome.executed_instructions <= budget);
        total_executed_instructions += outcome.executed_instructions;

        match outcome.reason {
            StopReason::Halted => {
                assert_eq!(runtime.status(), VmStatus::Halted);
                assert_eq!(runtime.program_counter(), OPERATION_COUNT * 2);
                break;
            }
            StopReason::HostWouldBlock => {
                blocked_outcomes += 1;
                assert_eq!(runtime.status(), VmStatus::Suspended);
                assert_eq!(context.would_block_attempts, blocked_outcomes);
                assert_eq!(
                    context.blocked_operation,
                    Some(context.accepted.len() as i64)
                );
                assert_eq!(runtime.program_counter(), 1 + context.accepted.len() * 2);
                assert_eq!(
                    runtime.stack(),
                    &[Value::Integer(context.accepted.len() as i64)]
                );
                assert_eq!(context.queue.len(), QUEUE_CAPACITY);

                if blocked_outcomes % schedule.blocked_attempts_per_cycle == 0 {
                    let drained = schedule.drain_per_cycle.min(context.queue.len());
                    for _ in 0..drained {
                        consumed.push(context.queue.pop_front().unwrap());
                    }
                }
            }
            StopReason::BudgetExhausted => {
                assert_eq!(outcome.executed_instructions, budget);
                assert_eq!(runtime.status(), VmStatus::Suspended);
            }
        }
    }

    while let Some(operation) = context.queue.pop_front() {
        consumed.push(operation);
    }

    let accepted = context.accepted;
    BackpressureReport {
        total_executed_instructions,
        blocked_outcomes,
        would_block_attempts: context.would_block_attempts,
        accepted: accepted.clone(),
        consumed: consumed.clone(),
    }
}

/**
 * Verifies one hundred operations traverse a capacity-three queue exactly once
 * in order across varied instruction budgets and consumer schedules.
 */
#[test]
fn bounded_queue_backpressure_accepts_every_operation_exactly_once() {
    let expected: Vec<i64> = (0..OPERATION_COUNT as i64).collect();
    let schedules = [
        ConsumerSchedule {
            drain_per_cycle: 1,
            blocked_attempts_per_cycle: 1,
        },
        ConsumerSchedule {
            drain_per_cycle: 2,
            blocked_attempts_per_cycle: 1,
        },
        ConsumerSchedule {
            drain_per_cycle: QUEUE_CAPACITY,
            blocked_attempts_per_cycle: 1,
        },
        ConsumerSchedule {
            drain_per_cycle: 1,
            blocked_attempts_per_cycle: 3,
        },
    ];

    for budget in [1, 7, 1024] {
        for schedule in schedules {
            let report = run_backpressure(budget, schedule);
            assert_eq!(
                report.accepted, expected,
                "accepted operations for budget {budget} and schedule {schedule:?}"
            );
            assert_eq!(
                report.consumed, expected,
                "consumed operations for budget {budget} and schedule {schedule:?}"
            );
            assert_eq!(
                report.total_executed_instructions,
                OPERATION_COUNT * 2 + 1,
                "executed instruction accounting for budget {budget} and schedule {schedule:?}"
            );
            assert_eq!(report.blocked_outcomes, report.would_block_attempts);
            assert!(report.blocked_outcomes > 0);
        }
    }
}

/**
 * Context that reports backpressure once before accepting its operation.
 */
#[derive(Default)]
struct StepBackpressureContext {
    block_next: bool,
    would_block_attempts: usize,
    accepted: Vec<i64>,
}

/**
 * Return backpressure once without accepting the operation, then accept it on
 * the next invocation.
 */
fn block_once_then_accept(
    context: &mut StepBackpressureContext,
    arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    let [Value::Integer(operation)] = arguments else {
        return HostOutcome::Failed(HostError::new(3));
    };
    if !results.is_empty() {
        return HostOutcome::Failed(HostError::new(4));
    }
    if context.block_next {
        context.block_next = false;
        context.would_block_attempts += 1;
        return HostOutcome::WouldBlock;
    }
    context.accepted.push(*operation);
    HostOutcome::Completed
}

/**
 * Verifies linked incremental stepping reports WouldBlock without committing or
 * retrying, then completes the same call on the next step.
 */
#[test]
fn linked_step_reports_would_block_and_resumes_same_call() {
    let program = Arc::new(
        Program::new_with_host_imports(
            vec![
                Instruction::PushConstant(0),
                Instruction::CallHost(0),
                Instruction::Halt,
            ],
            vec![Value::Integer(11)],
            0,
            vec![HostImport::new(
                "application.submit_once",
                HostFunctionSignature::new(vec![ValueType::Integer], Vec::new()),
            )],
        )
        .unwrap(),
    );
    let mut registry = HostRegistry::<StepBackpressureContext>::new();
    registry
        .register(
            "application.submit_once",
            HostFunctionSignature::new(vec![ValueType::Integer], Vec::new()),
            block_once_then_accept,
        )
        .unwrap();
    let linked = registry.link(&program).unwrap();
    let mut runtime = linked.virtual_machine(VmConfig::default()).unwrap();
    let mut context = StepBackpressureContext {
        block_next: true,
        would_block_attempts: 0,
        accepted: Vec::new(),
    };

    assert_eq!(runtime.step(&mut context), Ok(StepOutcome::Advanced));
    assert_eq!(runtime.program_counter(), 1);
    assert_eq!(runtime.stack(), &[Value::Integer(11)]);

    assert_eq!(runtime.step(&mut context), Ok(StepOutcome::HostWouldBlock));
    assert_eq!(runtime.status(), VmStatus::Suspended);
    assert_eq!(runtime.program_counter(), 1);
    assert_eq!(runtime.stack(), &[Value::Integer(11)]);
    assert_eq!(context.would_block_attempts, 1);
    assert!(context.accepted.is_empty());

    assert_eq!(runtime.step(&mut context), Ok(StepOutcome::Advanced));
    assert_eq!(runtime.program_counter(), 2);
    assert!(runtime.stack().is_empty());
    assert_eq!(context.would_block_attempts, 1);
    assert_eq!(context.accepted, vec![11]);
    assert_eq!(runtime.step(&mut context), Ok(StepOutcome::Halted));
}
