use std::collections::VecDeque;

use boundless_bytecode::{
    HostFunctionSignature, HostImport, Instruction, Program, Value, ValueType,
};
use boundless_vm::{
    Host, HostFunctionId, HostOutcome, StepOutcome, StopReason, VirtualMachine, VmConfig, VmStatus,
};

#[derive(Clone)]
enum HostScriptStep {
    WouldBlock,
    Complete(Vec<Value>),
}

#[derive(Clone, Debug, PartialEq)]
struct RecordedCall {
    function: HostFunctionId,
    arguments: Vec<Value>,
    initial_results: Vec<Value>,
}

struct BackpressureHost {
    steps: Vec<HostScriptStep>,
    calls: Vec<RecordedCall>,
}

impl BackpressureHost {
    /**
     * Create a host that consumes one scripted step per invocation.
     */
    fn new(steps: Vec<HostScriptStep>) -> Self {
        Self {
            steps,
            calls: Vec::new(),
        }
    }
}

impl Host for BackpressureHost {
    /**
     * Record the invocation and return the next scripted outcome.
     */
    fn invoke(
        &mut self,
        function: HostFunctionId,
        arguments: &[Value],
        results: &mut [Value],
    ) -> HostOutcome {
        self.calls.push(RecordedCall {
            function,
            arguments: arguments.to_vec(),
            initial_results: results.to_vec(),
        });
        let step = self.steps.remove(0);
        match step {
            HostScriptStep::WouldBlock => HostOutcome::WouldBlock,
            HostScriptStep::Complete(values) => {
                for (slot, value) in results.iter_mut().zip(values) {
                    *slot = value;
                }
                HostOutcome::Completed
            }
        }
    }
}

/**
 * Build a host import with the supplied signature.
 */
fn import(name: &str, parameters: Vec<ValueType>, results: Vec<ValueType>) -> HostImport {
    HostImport::new(name, HostFunctionSignature::new(parameters, results))
}

/**
 * Build a VM configuration with explicit resource limits.
 */
fn config(max_stack_depth: usize, max_locals: usize) -> VmConfig {
    VmConfig {
        max_stack_depth,
        max_locals,
    }
}

/**
 * Verifies a blocked call resumes with the same arguments and result buffer reset.
 */
#[test]
fn would_block_once_then_succeeds() {
    let program = Program::new_with_host_imports(
        vec![
            Instruction::PushConstant(0),
            Instruction::CallHost(0),
            Instruction::Halt,
        ],
        vec![Value::Integer(5)],
        0,
        vec![import(
            "increment",
            vec![ValueType::Integer],
            vec![ValueType::Integer],
        )],
    )
    .unwrap();
    let mut host = BackpressureHost::new(vec![
        HostScriptStep::WouldBlock,
        HostScriptStep::Complete(vec![Value::Integer(7)]),
    ]);
    let mut vm = VirtualMachine::new(std::sync::Arc::new(program), config(1, 0)).unwrap();

    let blocked = vm.run_with_host(10, &mut host).unwrap();
    assert_eq!(blocked.executed_instructions, 1);
    assert_eq!(blocked.reason, StopReason::HostWouldBlock);
    assert_eq!(vm.status(), VmStatus::Suspended);
    assert_eq!(vm.program_counter(), 1);
    assert_eq!(vm.stack(), &[Value::Integer(5)]);
    assert_eq!(host.calls.len(), 1);
    assert_eq!(host.calls[0].arguments, vec![Value::Integer(5)]);
    assert_eq!(host.calls[0].initial_results, vec![Value::Bool(false)]);

    let resumed = vm.run_with_host(10, &mut host).unwrap();
    assert_eq!(resumed.executed_instructions, 2);
    assert_eq!(resumed.reason, StopReason::Halted);
    assert_eq!(vm.status(), VmStatus::Halted);
    assert_eq!(vm.program_counter(), 2);
    assert_eq!(vm.stack(), &[Value::Integer(7)]);
    assert_eq!(host.calls.len(), 2);
    assert_eq!(host.calls[1].arguments, vec![Value::Integer(5)]);
    assert_eq!(host.calls[1].initial_results, vec![Value::Bool(false)]);
}

/**
 * Verifies repeated backpressure preserves state, budget zero, and invocation counts.
 */
#[test]
fn repeated_backpressure_preserves_state_and_never_busy_loops() {
    let program = Program::new_with_host_imports(
        vec![
            Instruction::PushConstant(0),
            Instruction::StoreLocal(0),
            Instruction::CallHost(0),
            Instruction::Halt,
        ],
        vec![Value::Integer(99)],
        1,
        vec![import("next", Vec::new(), vec![ValueType::Integer])],
    )
    .unwrap();
    let mut host = BackpressureHost::new(vec![
        HostScriptStep::WouldBlock,
        HostScriptStep::WouldBlock,
        HostScriptStep::WouldBlock,
        HostScriptStep::WouldBlock,
        HostScriptStep::WouldBlock,
        HostScriptStep::Complete(vec![Value::Integer(9)]),
    ]);
    let mut vm = VirtualMachine::new(std::sync::Arc::new(program), config(1, 1)).unwrap();

    let zero_budget = vm.run_with_host(0, &mut host).unwrap();
    assert_eq!(zero_budget.executed_instructions, 0);
    assert_eq!(zero_budget.reason, StopReason::BudgetExhausted);
    assert_eq!(vm.status(), VmStatus::Ready);
    assert_eq!(vm.program_counter(), 0);
    assert!(host.calls.is_empty());

    let first = vm.run_with_host(100, &mut host).unwrap();
    assert_eq!(first.executed_instructions, 2);
    assert_eq!(first.reason, StopReason::HostWouldBlock);
    assert_eq!(vm.status(), VmStatus::Suspended);
    assert_eq!(vm.program_counter(), 2);
    assert!(vm.stack().is_empty());
    assert_eq!(vm.locals(), &[Some(Value::Integer(99))]);
    assert_eq!(host.calls.len(), 1);

    let zero_while_blocked = vm.run_with_host(0, &mut host).unwrap();
    assert_eq!(zero_while_blocked.executed_instructions, 0);
    assert_eq!(zero_while_blocked.reason, StopReason::BudgetExhausted);
    assert_eq!(vm.status(), VmStatus::Suspended);
    assert_eq!(vm.program_counter(), 2);
    assert_eq!(host.calls.len(), 1);

    for expected_calls in 2..=5 {
        let blocked = vm.run_with_host(1_000, &mut host).unwrap();
        assert_eq!(blocked.executed_instructions, 0);
        assert_eq!(blocked.reason, StopReason::HostWouldBlock);
        assert_eq!(vm.status(), VmStatus::Suspended);
        assert_eq!(vm.program_counter(), 2);
        assert!(vm.stack().is_empty());
        assert_eq!(vm.locals(), &[Some(Value::Integer(99))]);
        assert_eq!(host.calls.len(), expected_calls);
    }

    let completed = vm.run_with_host(100, &mut host).unwrap();
    assert_eq!(completed.executed_instructions, 2);
    assert_eq!(completed.reason, StopReason::Halted);
    assert_eq!(vm.status(), VmStatus::Halted);
    assert_eq!(vm.program_counter(), 3);
    assert_eq!(vm.stack(), &[Value::Integer(9)]);
    assert_eq!(vm.locals(), &[Some(Value::Integer(99))]);
    assert_eq!(host.calls.len(), 6);
    assert!(
        host.calls
            .iter()
            .all(|call| call.initial_results == vec![Value::Bool(false)])
    );
}

/**
 * Verifies step_with_host reports backpressure and later advances.
 */
#[test]
fn step_with_host_reports_backpressure() {
    let program = Program::new_with_host_imports(
        vec![Instruction::CallHost(0), Instruction::Halt],
        Vec::new(),
        0,
        vec![import("flag", Vec::new(), vec![ValueType::Bool])],
    )
    .unwrap();
    let mut host = BackpressureHost::new(vec![
        HostScriptStep::WouldBlock,
        HostScriptStep::Complete(vec![Value::Bool(true)]),
    ]);
    let mut vm = VirtualMachine::new(std::sync::Arc::new(program), config(1, 0)).unwrap();

    assert_eq!(
        vm.step_with_host(&mut host),
        Ok(StepOutcome::HostWouldBlock)
    );
    assert_eq!(vm.status(), VmStatus::Suspended);
    assert_eq!(vm.program_counter(), 0);
    assert!(vm.stack().is_empty());

    assert_eq!(vm.step_with_host(&mut host), Ok(StepOutcome::Advanced));
    assert_eq!(vm.status(), VmStatus::Suspended);
    assert_eq!(vm.program_counter(), 1);
    assert_eq!(vm.stack(), &[Value::Bool(true)]);

    assert_eq!(vm.step_with_host(&mut host), Ok(StepOutcome::Halted));
    assert_eq!(vm.status(), VmStatus::Halted);
    assert_eq!(host.calls.len(), 2);
}

/**
 * Test host representing a bounded queue of numeric operations.
 */
struct BoundedQueueHost {
    capacity: usize,
    queue: VecDeque<i64>,
    accepted: Vec<i64>,
    would_block_attempts: usize,
}

impl BoundedQueueHost {
    /**
     * Create an empty bounded queue with the supplied capacity.
     */
    fn new(capacity: usize) -> Self {
        Self {
            capacity,
            queue: VecDeque::with_capacity(capacity),
            accepted: Vec::new(),
            would_block_attempts: 0,
        }
    }
}

impl Host for BoundedQueueHost {
    /**
     * Enqueue one numeric operation or report backpressure without modifying the queue.
     */
    fn invoke(
        &mut self,
        function: HostFunctionId,
        arguments: &[Value],
        results: &mut [Value],
    ) -> HostOutcome {
        assert_eq!(function, HostFunctionId::new(0));
        assert!(results.is_empty());
        let [Value::Integer(operation)] = arguments else {
            panic!("expected one integer operation argument");
        };
        if self.queue.len() >= self.capacity {
            self.would_block_attempts += 1;
            return HostOutcome::WouldBlock;
        }
        self.queue.push_back(*operation);
        self.accepted.push(*operation);
        HostOutcome::Completed
    }
}

/**
 * Simulates streaming backpressure with an independent bounded consumer queue.
 */
#[test]
fn streaming_backpressure_queues_ten_operations_exactly_once() {
    let mut constants: Vec<Value> = (0..10).map(Value::Integer).collect();
    constants.push(Value::Integer(99));
    let mut instructions = vec![Instruction::PushConstant(10), Instruction::StoreLocal(0)];
    for operation in 0..10_u32 {
        instructions.push(Instruction::PushConstant(operation));
        instructions.push(Instruction::CallHost(0));
    }
    instructions.push(Instruction::Halt);
    let program = Program::new_with_host_imports(
        instructions,
        constants,
        1,
        vec![import("enqueue", vec![ValueType::Integer], Vec::new())],
    )
    .unwrap();
    let mut vm = VirtualMachine::new(std::sync::Arc::new(program), config(1, 1)).unwrap();
    let mut host = BoundedQueueHost::new(3);
    let mut consumed = Vec::new();
    let mut blocked_outcomes = 0;
    let mut total_executed = 0;

    let first = vm.run_with_host(1_000, &mut host).unwrap();
    assert_eq!(first.executed_instructions, 9);
    assert_eq!(first.reason, StopReason::HostWouldBlock);
    blocked_outcomes += 1;
    total_executed += first.executed_instructions;
    assert_eq!(vm.status(), VmStatus::Suspended);
    assert_eq!(vm.program_counter(), 9);
    assert_eq!(vm.stack(), &[Value::Integer(3)]);
    assert_eq!(vm.locals(), &[Some(Value::Integer(99))]);
    assert_eq!(
        host.queue.iter().copied().collect::<Vec<_>>(),
        vec![0, 1, 2]
    );
    assert_eq!(host.accepted, vec![0, 1, 2]);
    assert_eq!(host.would_block_attempts, 1);

    loop {
        consumed.push(host.queue.pop_front().expect("queue should be full"));
        let outcome = vm.run_with_host(1_000, &mut host).unwrap();
        total_executed += outcome.executed_instructions;
        match outcome.reason {
            StopReason::HostWouldBlock => {
                blocked_outcomes += 1;
                assert_eq!(host.would_block_attempts, blocked_outcomes);
                assert_eq!(outcome.executed_instructions, 2);
                assert_eq!(vm.status(), VmStatus::Suspended);
                assert_eq!(vm.program_counter(), 7 + 2 * blocked_outcomes);
                assert_eq!(
                    vm.stack(),
                    &[Value::Integer(i64::try_from(blocked_outcomes + 2).unwrap())]
                );
                assert_eq!(vm.locals(), &[Some(Value::Integer(99))]);
                assert_eq!(host.queue.len(), 3);
            }
            StopReason::Halted => {
                assert_eq!(outcome.executed_instructions, 2);
                assert_eq!(vm.status(), VmStatus::Halted);
                assert_eq!(vm.program_counter(), 22);
                assert!(vm.stack().is_empty());
                assert_eq!(vm.locals(), &[Some(Value::Integer(99))]);
                break;
            }
            StopReason::BudgetExhausted => panic!("large budget should not exhaust"),
        }
    }

    while let Some(operation) = host.queue.pop_front() {
        consumed.push(operation);
    }
    let expected: Vec<i64> = (0..10).collect();
    assert_eq!(consumed, expected);
    assert_eq!(host.accepted, expected);
    assert_eq!(host.would_block_attempts, 7);
    assert_eq!(total_executed, 23);
}
