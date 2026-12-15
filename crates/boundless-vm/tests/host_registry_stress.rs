use std::collections::VecDeque;
use std::sync::Arc;

use boundless_bytecode::{
    HostFunctionSignature, HostImport, Instruction, Program, Value, ValueType,
};
use boundless_vm::{HostError, HostOutcome, HostRegistry, StopReason, VmConfig, VmStatus};

const OPERATION_COUNT: usize = 100_000;
const LOCAL_SENTINEL: i64 = OPERATION_COUNT as i64;

/// Context holding a bounded queue drained by an independent consumer.
struct QueueContext {
    capacity: usize,
    queue: VecDeque<i64>,
    accepted: Vec<i64>,
    would_block_attempts: usize,
}

impl QueueContext {
    /**
     * Construct a bounded queue with preallocated stress-test bookkeeping.
     */
    fn new(capacity: usize) -> Self {
        Self {
            capacity,
            queue: VecDeque::with_capacity(capacity),
            accepted: Vec::with_capacity(OPERATION_COUNT),
            would_block_attempts: 0,
        }
    }
}

/**
 * Accept one operation when capacity exists, otherwise report backpressure
 * without changing the queue.
 */
fn enqueue_operation(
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
    if context.queue.len() >= context.capacity {
        context.would_block_attempts += 1;
        return HostOutcome::WouldBlock;
    }
    context.queue.push_back(*operation);
    context.accepted.push(*operation);
    HostOutcome::Completed
}

/**
 * Build a stress program with one local sentinel and one call per operation.
 */
fn stress_program() -> Arc<Program> {
    let mut constants: Vec<Value> = (0..OPERATION_COUNT)
        .map(|operation| Value::Integer(operation as i64))
        .collect();
    constants.push(Value::Integer(LOCAL_SENTINEL));
    let sentinel_index = u32::try_from(OPERATION_COUNT).unwrap();

    let mut instructions = Vec::with_capacity(OPERATION_COUNT * 2 + 3);
    instructions.push(Instruction::PushConstant(sentinel_index));
    instructions.push(Instruction::StoreLocal(0));
    for operation in 0..OPERATION_COUNT {
        instructions.push(Instruction::PushConstant(u32::try_from(operation).unwrap()));
        instructions.push(Instruction::CallHost(0));
    }
    instructions.push(Instruction::Halt);

    Arc::new(
        Program::new_with_host_imports(
            instructions,
            constants,
            1,
            vec![HostImport::new(
                "application.enqueue",
                HostFunctionSignature::new(vec![ValueType::Integer], Vec::new()),
            )],
        )
        .unwrap(),
    )
}

/**
 * Run the deterministic stress matrix across every capacity and budget.
 */
#[test]
fn registered_host_streams_one_hundred_thousand_operations_exactly_once() {
    let program = stress_program();
    let mut registry = HostRegistry::<QueueContext>::new();
    registry
        .register(
            "application.enqueue",
            HostFunctionSignature::new(vec![ValueType::Integer], Vec::new()),
            enqueue_operation,
        )
        .unwrap();
    let linked = registry.link(&program).unwrap();
    let mut runtime = linked
        .virtual_machine(VmConfig {
            max_stack_depth: 1,
            max_locals: 1,
        })
        .unwrap();
    let expected: Vec<i64> = (0..OPERATION_COUNT as i64).collect();
    let expected_executed = OPERATION_COUNT * 2 + 3;

    for capacity in [1, 3, 16, 64, 256] {
        for budget in [1, 7, 32, 128, 1024] {
            runtime.reset();
            let mut context = QueueContext::new(capacity);
            let mut consumed = Vec::with_capacity(OPERATION_COUNT);
            let mut total_executed = 0;
            let mut blocked_outcomes = 0;

            loop {
                let outcome = runtime.run(budget, &mut context).unwrap();
                assert!(outcome.executed_instructions <= budget);
                total_executed += outcome.executed_instructions;
                assert!(runtime.stack().len() <= 1);
                assert_eq!(runtime.locals().len(), 1);

                match outcome.reason {
                    StopReason::Halted => {
                        assert_eq!(runtime.status(), VmStatus::Halted);
                        assert_eq!(runtime.program_counter(), OPERATION_COUNT * 2 + 2);
                        assert!(runtime.stack().is_empty());
                        break;
                    }
                    StopReason::HostWouldBlock => {
                        blocked_outcomes += 1;
                        assert!(outcome.executed_instructions < budget);
                        assert_eq!(runtime.status(), VmStatus::Suspended);
                        assert_eq!(context.would_block_attempts, blocked_outcomes);
                        assert_eq!(context.queue.len(), capacity);
                        assert_eq!(runtime.program_counter(), 3 + 2 * context.accepted.len());
                        assert_eq!(
                            runtime.stack(),
                            &[Value::Integer(context.accepted.len() as i64)]
                        );

                        // Deterministic consumer schedule cycles through a
                        // capacity-dependent number of drained operations.
                        let drain_targets =
                            1 + ((blocked_outcomes * 7 + capacity + budget) % capacity);
                        for _ in 0..drain_targets {
                            if let Some(operation) = context.queue.pop_front() {
                                consumed.push(operation);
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
            assert_eq!(runtime.locals(), &[Some(Value::Integer(LOCAL_SENTINEL))]);
            assert_eq!(
                context.accepted, expected,
                "capacity {capacity}, budget {budget}"
            );
            assert_eq!(consumed, expected, "capacity {capacity}, budget {budget}");
            assert_eq!(
                total_executed, expected_executed,
                "capacity {capacity}, budget {budget}"
            );
            assert_eq!(context.would_block_attempts, blocked_outcomes);
            assert!(blocked_outcomes > 0);
        }
    }
}
