use std::collections::VecDeque;
use std::sync::Arc;

use boundless_bytecode::{
    HostFunctionSignature, HostImport, Instruction, Program, Value, ValueType,
};
use boundless_vm::{
    Host, HostError, HostFunctionId, HostOutcome, HostRegistry, StepOutcome, StopReason,
    VirtualMachine, VmConfig, VmError, VmStatus,
};

/// Outcome and optional partial writes for one invocation.
enum OutcomeScript {
    Completed(Vec<Option<Value>>),
    WouldBlock(Vec<Option<Value>>),
    Failed {
        code: u32,
        results: Vec<Option<Value>>,
    },
}

/// Host recording result slots observed before each invocation.
struct IsolationHost {
    script: VecDeque<OutcomeScript>,
    initial_results: Vec<Vec<Option<Value>>>,
    calls: usize,
}

impl IsolationHost {
    /**
     * Create a host consuming one scripted outcome per invocation.
     */
    fn new(script: Vec<OutcomeScript>) -> Self {
        Self {
            script: script.into(),
            initial_results: Vec::new(),
            calls: 0,
        }
    }
}

impl Host for IsolationHost {
    /**
     * Record initial result slots and apply the next scripted write set.
     */
    fn invoke(
        &mut self,
        _function: HostFunctionId,
        _arguments: &[Value],
        results: &mut [Option<Value>],
    ) -> HostOutcome {
        self.calls += 1;
        self.initial_results.push(results.to_vec());
        match self.script.pop_front().expect("scripted result") {
            OutcomeScript::Completed(writes) => {
                for (slot, value) in results.iter_mut().zip(writes) {
                    *slot = value;
                }
                HostOutcome::Completed
            }
            OutcomeScript::WouldBlock(writes) => {
                for (slot, value) in results.iter_mut().zip(writes) {
                    *slot = value;
                }
                HostOutcome::WouldBlock
            }
            OutcomeScript::Failed {
                code,
                results: writes,
            } => {
                for (slot, value) in results.iter_mut().zip(writes) {
                    *slot = value;
                }
                HostOutcome::Failed(HostError::new(code))
            }
        }
    }
}

/**
 * Build an import with explicit parameter and return types.
 */
fn import(name: &str, parameters: Vec<ValueType>, returns: Vec<ValueType>) -> HostImport {
    HostImport::new(name, HostFunctionSignature::new(parameters, returns))
}

/**
 * Build a one-call program with an integer argument and two results.
 */
fn two_result_program() -> Arc<Program> {
    Arc::new(
        Program::new_with_host_imports(
            vec![
                Instruction::PushConstant(0),
                Instruction::CallHost(0),
                Instruction::Halt,
            ],
            vec![Value::Integer(5)],
            0,
            vec![import(
                "custom.next",
                vec![ValueType::Integer],
                vec![ValueType::Bool, ValueType::Integer],
            )],
        )
        .unwrap(),
    )
}

/**
 * Build a two-call program returning one boolean per call.
 */
fn repeated_bool_program() -> Arc<Program> {
    Arc::new(
        Program::new_with_host_imports(
            vec![
                Instruction::CallHost(0),
                Instruction::CallHost(0),
                Instruction::Halt,
            ],
            Vec::new(),
            0,
            vec![import("custom.bool", Vec::new(), vec![ValueType::Bool])],
        )
        .unwrap(),
    )
}

/**
 * Verifies partial writes before WouldBlock are discarded before the retry,
 * which receives uninitialized slots, the same arguments, and unchanged pc.
 */
#[test]
fn blocked_partial_results_are_discarded_before_retry() {
    let program = two_result_program();
    let mut host = IsolationHost::new(vec![
        OutcomeScript::WouldBlock(vec![Some(Value::Bool(true)), Some(Value::Integer(42))]),
        OutcomeScript::Completed(vec![Some(Value::Bool(false)), Some(Value::Integer(0))]),
    ]);
    let mut vm = VirtualMachine::new(program, VmConfig::default()).unwrap();

    let blocked = vm.run_with_host(10, &mut host).unwrap();
    assert_eq!(blocked.executed_instructions, 1);
    assert_eq!(blocked.reason, StopReason::HostWouldBlock);
    assert_eq!(vm.status(), VmStatus::Suspended);
    assert_eq!(vm.program_counter(), 1);
    assert_eq!(vm.stack(), &[Value::Integer(5)]);
    assert_eq!(host.initial_results, vec![vec![None, None]]);

    let completed = vm.run_with_host(10, &mut host).unwrap();
    assert_eq!(completed.executed_instructions, 2);
    assert_eq!(completed.reason, StopReason::Halted);
    assert_eq!(vm.status(), VmStatus::Halted);
    assert_eq!(vm.program_counter(), 2);
    assert_eq!(vm.stack(), &[Value::Bool(false), Value::Integer(0)]);
    assert_eq!(host.calls, 2);
    assert_eq!(
        host.initial_results,
        vec![vec![None, None], vec![None, None]]
    );
}

/**
 * Verifies partial values written before WouldBlock cannot satisfy a later
 * completed invocation that forgets to initialize its results.
 */
#[test]
fn blocked_partial_results_cannot_satisfy_retry_completion() {
    let program = two_result_program();
    let mut host = IsolationHost::new(vec![
        OutcomeScript::WouldBlock(vec![Some(Value::Bool(true)), Some(Value::Integer(42))]),
        OutcomeScript::Completed(Vec::new()),
    ]);
    let mut vm = VirtualMachine::new(program, VmConfig::default()).unwrap();

    let blocked = vm.run_with_host(10, &mut host).unwrap();
    assert_eq!(blocked.reason, StopReason::HostWouldBlock);
    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::UninitializedHostResult {
            program_counter: 1,
            function_index: 0,
            result_index: 0,
        })
    );
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert_eq!(vm.program_counter(), 1);
    assert_eq!(vm.stack(), &[Value::Integer(5)]);
    assert_eq!(host.calls, 2);
}

/**
 * Verifies a successful call's result cannot leak into the next invocation.
 */
#[test]
fn successful_results_do_not_leak_into_later_calls() {
    let program = repeated_bool_program();
    let mut host = IsolationHost::new(vec![
        OutcomeScript::Completed(vec![Some(Value::Bool(true))]),
        OutcomeScript::Completed(Vec::new()),
    ]);
    let mut vm = VirtualMachine::new(program, VmConfig::default()).unwrap();

    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::UninitializedHostResult {
            program_counter: 1,
            function_index: 0,
            result_index: 0,
        })
    );
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert_eq!(vm.program_counter(), 1);
    assert_eq!(vm.stack(), &[Value::Bool(true)]);
    assert_eq!(host.initial_results, vec![vec![None], vec![None]]);
}

/**
 * Verifies failed invocations do not commit or leak partial results, even
 * after the VM is reset.
 */
#[test]
fn failed_partial_results_do_not_leak_after_reset() {
    let program = repeated_bool_program();
    let mut host = IsolationHost::new(vec![
        OutcomeScript::Failed {
            code: 7,
            results: vec![Some(Value::Bool(true))],
        },
        OutcomeScript::Completed(Vec::new()),
    ]);
    let mut vm = VirtualMachine::new(program, VmConfig::default()).unwrap();

    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::HostFailed {
            program_counter: 0,
            function_index: 0,
            error: HostError::new(7),
        })
    );
    assert_eq!(vm.status(), VmStatus::Faulted);
    assert_eq!(vm.program_counter(), 0);
    assert!(vm.stack().is_empty());

    vm.reset();
    assert_eq!(vm.status(), VmStatus::Ready);
    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::UninitializedHostResult {
            program_counter: 0,
            function_index: 0,
            result_index: 0,
        })
    );
    assert_eq!(host.initial_results, vec![vec![None], vec![None]]);
}

/**
 * Verifies reset clears a missing-initialization fault and permits a clean
 * subsequent execution with uninitialized slots.
 */
#[test]
fn missing_result_fault_clears_after_reset() {
    let program = repeated_bool_program();
    let mut host = IsolationHost::new(vec![
        OutcomeScript::Completed(Vec::new()),
        OutcomeScript::Completed(vec![Some(Value::Bool(false))]),
        OutcomeScript::Completed(vec![Some(Value::Bool(false))]),
    ]);
    let mut vm = VirtualMachine::new(program, VmConfig::default()).unwrap();

    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::UninitializedHostResult {
            program_counter: 0,
            function_index: 0,
            result_index: 0,
        })
    );
    assert_eq!(vm.status(), VmStatus::Faulted);

    vm.reset();
    let outcome = vm.run_with_host(10, &mut host).unwrap();
    assert_eq!(outcome.reason, StopReason::Halted);
    assert_eq!(outcome.executed_instructions, 3);
    assert_eq!(vm.status(), VmStatus::Halted);
    assert_eq!(vm.stack(), &[Value::Bool(false), Value::Bool(false)]);
    assert_eq!(
        host.initial_results,
        vec![vec![None], vec![None], vec![None]]
    );
}

/**
 * Verifies blocked partial results do not survive a VM reset either.
 */
#[test]
fn blocked_partial_results_do_not_leak_after_reset() {
    let program = repeated_bool_program();
    let mut host = IsolationHost::new(vec![
        OutcomeScript::WouldBlock(vec![Some(Value::Bool(true))]),
        OutcomeScript::Completed(Vec::new()),
    ]);
    let mut vm = VirtualMachine::new(program, VmConfig::default()).unwrap();

    let blocked = vm.step_with_host(&mut host).unwrap();
    assert_eq!(blocked, StepOutcome::HostWouldBlock);
    assert_eq!(vm.program_counter(), 0);
    assert_eq!(vm.status(), VmStatus::Suspended);

    vm.reset();
    assert_eq!(
        vm.run_with_host(10, &mut host),
        Err(VmError::UninitializedHostResult {
            program_counter: 0,
            function_index: 0,
            result_index: 0,
        })
    );
    assert_eq!(host.initial_results, vec![vec![None], vec![None]]);
}

/// Context recording initial result slots for the registry-linked retry test.
#[derive(Default)]
struct LinkedRetryContext {
    calls: usize,
    initial_results: Vec<Vec<Option<Value>>>,
}

/**
 * Registry handler that writes partial values before blocking exactly once.
 */
fn block_once_with_partial_result(
    context: &mut LinkedRetryContext,
    arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    let [Value::Integer(argument)] = arguments else {
        return HostOutcome::Failed(HostError::new(1));
    };
    context.calls += 1;
    context.initial_results.push(results.to_vec());
    if context.calls == 1 {
        results[0] = Some(Value::Bool(true));
        results[1] = Some(Value::Integer(*argument + 1));
        return HostOutcome::WouldBlock;
    }
    results[0] = Some(Value::Bool(false));
    results[1] = Some(Value::Integer(*argument - 1));
    HostOutcome::Completed
}

/**
 * Verifies the registry-linked path resets result slots across backpressure
 * retries exactly like the direct host path.
 */
#[test]
fn linked_partial_results_are_discarded_before_retry() {
    let program = two_result_program();
    let mut registry = HostRegistry::<LinkedRetryContext>::new();
    registry
        .register(
            "custom.next",
            HostFunctionSignature::new(
                vec![ValueType::Integer],
                vec![ValueType::Bool, ValueType::Integer],
            ),
            block_once_with_partial_result,
        )
        .unwrap();
    let linked = registry.link(&program).unwrap();
    let mut runtime = linked.virtual_machine(VmConfig::default()).unwrap();
    let mut context = LinkedRetryContext::default();

    let blocked = runtime.run(10, &mut context).unwrap();
    assert_eq!(blocked.executed_instructions, 1);
    assert_eq!(blocked.reason, StopReason::HostWouldBlock);
    assert_eq!(runtime.program_counter(), 1);
    assert_eq!(runtime.stack(), &[Value::Integer(5)]);

    let completed = runtime.run(10, &mut context).unwrap();
    assert_eq!(completed.executed_instructions, 2);
    assert_eq!(completed.reason, StopReason::Halted);
    assert_eq!(runtime.stack(), &[Value::Bool(false), Value::Integer(4)]);
    assert_eq!(context.calls, 2);
    assert_eq!(
        context.initial_results,
        vec![vec![None, None], vec![None, None]]
    );
}
