use std::sync::Arc;

use boundless_bytecode::{
    HostFunctionSignature, HostImport, Instruction, Program, Value, ValueType,
};
use boundless_vm::{
    Host, HostError, HostFunctionId, HostOutcome, HostRegistry, RunOutcome, StopReason,
    VirtualMachine, VmConfig, VmError, VmStatus,
};

#[derive(Debug, Default, PartialEq)]
struct AppContext {
    accepted: Vec<i64>,
    calls: usize,
}

/**
 * Build a host import from explicit parameter and return types.
 */
fn import(name: &str, parameters: Vec<ValueType>, returns: Vec<ValueType>) -> HostImport {
    HostImport::new(name, HostFunctionSignature::new(parameters, returns))
}

/**
 * Submit one operation to the application context.
 */
fn submit_operation(
    context: &mut AppContext,
    arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    context.calls += 1;
    let [Value::Integer(operation)] = arguments else {
        return HostOutcome::Failed(HostError::new(1));
    };
    if !results.is_empty() {
        return HostOutcome::Failed(HostError::new(2));
    }
    context.accepted.push(*operation);
    HostOutcome::Completed
}

/**
 * Produce three ordered results from mixed arguments and context state.
 */
fn combine_values(
    context: &mut AppContext,
    arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    context.calls += 1;
    let [
        Value::Bool(flag),
        Value::Integer(count),
        Value::Float(scale),
    ] = arguments
    else {
        return HostOutcome::Failed(HostError::new(3));
    };
    if results.len() != 3 {
        return HostOutcome::Failed(HostError::new(4));
    }
    results[0] = Some(Value::Integer(
        i64::try_from(context.accepted.len()).unwrap(),
    ));
    results[1] = Some(Value::Float(*scale + *count as f64));
    results[2] = Some(Value::Bool(!*flag));
    HostOutcome::Completed
}

/**
 * Return the number of accepted operations.
 */
fn count_operations(
    context: &mut AppContext,
    arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    context.calls += 1;
    if !arguments.is_empty() {
        return HostOutcome::Failed(HostError::new(5));
    }
    let [result] = results else {
        return HostOutcome::Failed(HostError::new(6));
    };
    *result = Some(Value::Integer(
        i64::try_from(context.accepted.len()).unwrap(),
    ));
    HostOutcome::Completed
}

/// Direct host dispatching to the same application functions.
#[derive(Default)]
struct DirectHost {
    context: AppContext,
}

impl Host for DirectHost {
    /**
     * Dispatch by program-local index exactly as the linked registry does.
     */
    fn invoke(
        &mut self,
        function: HostFunctionId,
        arguments: &[Value],
        results: &mut [Option<Value>],
    ) -> HostOutcome {
        match function.index() {
            0 => submit_operation(&mut self.context, arguments, results),
            1 => combine_values(&mut self.context, arguments, results),
            2 => count_operations(&mut self.context, arguments, results),
            _ => HostOutcome::Failed(HostError::new(99)),
        }
    }
}

/**
 * Build the shared multi-handler comparison program.
 */
fn shared_program() -> Arc<Program> {
    Arc::new(
        Program::new_with_host_imports(
            vec![
                Instruction::PushConstant(0),
                Instruction::CallHost(0),
                Instruction::PushConstant(1),
                Instruction::CallHost(0),
                Instruction::PushConstant(2),
                Instruction::PushConstant(3),
                Instruction::PushConstant(4),
                Instruction::CallHost(1),
                Instruction::CallHost(2),
                Instruction::Halt,
            ],
            vec![
                Value::Integer(4),
                Value::Integer(7),
                Value::Bool(true),
                Value::Integer(9),
                Value::Float(2.5),
            ],
            0,
            vec![
                import("application.submit", vec![ValueType::Integer], Vec::new()),
                import(
                    "application.combine",
                    vec![ValueType::Bool, ValueType::Integer, ValueType::Float],
                    vec![ValueType::Integer, ValueType::Float, ValueType::Bool],
                ),
                import("application.count", Vec::new(), vec![ValueType::Integer]),
            ],
        )
        .unwrap(),
    )
}

/// Results and observable state captured after running a program.
#[derive(Debug, PartialEq)]
struct ExecutionRecord {
    outcome: Result<RunOutcome, VmError>,
    stack: Vec<Value>,
    program_counter: usize,
    status: VmStatus,
    context: AppContext,
}

/**
 * Execute through a direct concrete host.
 */
fn execute_concrete(program: &Arc<Program>) -> ExecutionRecord {
    let mut vm = VirtualMachine::new(Arc::clone(program), VmConfig::default()).unwrap();
    let mut host = DirectHost::default();
    let outcome = vm.run_with_host(100, &mut host);
    ExecutionRecord {
        outcome,
        stack: vm.stack().to_vec(),
        program_counter: vm.program_counter(),
        status: vm.status(),
        context: host.context,
    }
}

/**
 * Execute through a trait-object host reference (`?Sized` dispatch).
 */
fn execute_trait_object(program: &Arc<Program>) -> ExecutionRecord {
    let mut vm = VirtualMachine::new(Arc::clone(program), VmConfig::default()).unwrap();
    let mut concrete = DirectHost::default();
    let host: &mut dyn Host = &mut concrete;
    let outcome = vm.run_with_host(100, host);
    ExecutionRecord {
        outcome,
        stack: vm.stack().to_vec(),
        program_counter: vm.program_counter(),
        status: vm.status(),
        context: concrete.context,
    }
}

/**
 * Execute through the registry-linked API.
 */
fn execute_linked(program: &Arc<Program>) -> ExecutionRecord {
    let mut registry = HostRegistry::<AppContext>::new();
    registry
        .register(
            "application.submit",
            HostFunctionSignature::new(vec![ValueType::Integer], Vec::new()),
            submit_operation,
        )
        .unwrap();
    registry
        .register(
            "application.combine",
            HostFunctionSignature::new(
                vec![ValueType::Bool, ValueType::Integer, ValueType::Float],
                vec![ValueType::Integer, ValueType::Float, ValueType::Bool],
            ),
            combine_values,
        )
        .unwrap();
    registry
        .register(
            "application.count",
            HostFunctionSignature::new(Vec::new(), vec![ValueType::Integer]),
            count_operations,
        )
        .unwrap();
    let linked = registry.link(program).unwrap();
    let mut runtime = linked.virtual_machine(VmConfig::default()).unwrap();
    let mut context = AppContext::default();
    let outcome = runtime.run(100, &mut context);
    ExecutionRecord {
        outcome,
        stack: runtime.stack().to_vec(),
        program_counter: runtime.program_counter(),
        status: runtime.status(),
        context,
    }
}

/**
 * Verifies concrete, trait-object, and registry-linked execution produce
 * identical results, instruction counts, context changes, and VM state.
 */
#[test]
fn direct_concrete_trait_object_and_linked_execution_match() {
    let program = shared_program();
    let concrete = execute_concrete(&program);
    let trait_object = execute_trait_object(&program);
    let linked = execute_linked(&program);

    assert_eq!(concrete, trait_object);
    assert_eq!(concrete, linked);
    assert_eq!(
        concrete.outcome,
        Ok(RunOutcome {
            executed_instructions: 10,
            reason: StopReason::Halted,
        })
    );
    assert_eq!(
        concrete.stack,
        vec![
            Value::Integer(2),
            Value::Float(11.5),
            Value::Bool(false),
            Value::Integer(2),
        ]
    );
    assert_eq!(concrete.program_counter, 9);
    assert_eq!(concrete.status, VmStatus::Halted);
    assert_eq!(
        concrete.context,
        AppContext {
            accepted: vec![4, 7],
            calls: 4,
        }
    );
}

/**
 * Build a one-call program with one integer argument and one result.
 */
fn one_call_program(function_name: &str) -> Arc<Program> {
    Arc::new(
        Program::new_with_host_imports(
            vec![
                Instruction::PushConstant(0),
                Instruction::CallHost(0),
                Instruction::Halt,
            ],
            vec![Value::Integer(6)],
            0,
            vec![import(
                function_name,
                vec![ValueType::Integer],
                vec![ValueType::Integer],
            )],
        )
        .unwrap(),
    )
}

/**
 * Host variants that forget to initialize the declared result.
 */
struct ForgetfulDirect;

impl Host for ForgetfulDirect {
    /**
     * Return completion without touching result storage.
     */
    fn invoke(&mut self, _: HostFunctionId, _: &[Value], _: &mut [Option<Value>]) -> HostOutcome {
        HostOutcome::Completed
    }
}

fn forgetful_linked(_: &mut (), _: &[Value], _: &mut [Option<Value>]) -> HostOutcome {
    HostOutcome::Completed
}

/// Captures a one-call failure and VM state.
#[derive(Debug, PartialEq)]
struct FailureRecord {
    result: Result<RunOutcome, VmError>,
    stack: Vec<Value>,
    program_counter: usize,
    status: VmStatus,
}

/**
 * Run the forgetful direct host through concrete or trait-object dispatch.
 */
fn forgetful_direct(program: &Arc<Program>, as_trait_object: bool) -> FailureRecord {
    let mut vm = VirtualMachine::new(Arc::clone(program), VmConfig::default()).unwrap();
    let mut host = ForgetfulDirect;
    let result = if as_trait_object {
        let host_ref: &mut dyn Host = &mut host;
        vm.run_with_host(10, host_ref)
    } else {
        vm.run_with_host(10, &mut host)
    };
    FailureRecord {
        result,
        stack: vm.stack().to_vec(),
        program_counter: vm.program_counter(),
        status: vm.status(),
    }
}

/**
 * Verifies errors and partial state match across concrete, trait-object, and
 * linked hosts for an uninitialized result.
 */
#[test]
fn error_behavior_matches_across_dispatch_modes() {
    let program = one_call_program("application.forgetful");
    let concrete = forgetful_direct(&program, false);
    let trait_object = forgetful_direct(&program, true);

    let mut registry = HostRegistry::<()>::new();
    registry
        .register(
            "application.forgetful",
            HostFunctionSignature::new(vec![ValueType::Integer], vec![ValueType::Integer]),
            forgetful_linked,
        )
        .unwrap();
    let linked = registry.link(&program).unwrap();
    let mut runtime = linked.virtual_machine(VmConfig::default()).unwrap();
    let linked_result = runtime.run(10, &mut ());
    let linked = FailureRecord {
        result: linked_result,
        stack: runtime.stack().to_vec(),
        program_counter: runtime.program_counter(),
        status: runtime.status(),
    };

    let expected = FailureRecord {
        result: Err(VmError::UninitializedHostResult {
            program_counter: 1,
            function_index: 0,
            result_index: 0,
        }),
        stack: vec![Value::Integer(6)],
        program_counter: 1,
        status: VmStatus::Faulted,
    };
    assert_eq!(concrete, expected);
    assert_eq!(trait_object, expected);
    assert_eq!(linked, expected);
}

/// Direct host that blocks once with a partial result, then completes.
#[derive(Default)]
struct BlockingDirect {
    attempts: usize,
    saw_uninitialized_retry: bool,
}

impl Host for BlockingDirect {
    /**
     * Return backpressure once with a partial result, then commit a result.
     */
    fn invoke(
        &mut self,
        _: HostFunctionId,
        arguments: &[Value],
        results: &mut [Option<Value>],
    ) -> HostOutcome {
        self.attempts += 1;
        if self.attempts == 1 {
            results[0] = Some(Value::Integer(999));
            return HostOutcome::WouldBlock;
        }
        if results[0].is_none() {
            self.saw_uninitialized_retry = true;
        }
        let [Value::Integer(value)] = arguments else {
            return HostOutcome::Failed(HostError::new(1));
        };
        results[0] = Some(Value::Integer(value * 10));
        HostOutcome::Completed
    }
}

/// Context for the linked backpressure equivalence test.
#[derive(Default)]
struct BlockingContext {
    attempts: usize,
    saw_uninitialized_retry: bool,
}

fn blocking_linked(
    context: &mut BlockingContext,
    arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    context.attempts += 1;
    if context.attempts == 1 {
        results[0] = Some(Value::Integer(999));
        return HostOutcome::WouldBlock;
    }
    if results[0].is_none() {
        context.saw_uninitialized_retry = true;
    }
    let [Value::Integer(value)] = arguments else {
        return HostOutcome::Failed(HostError::new(2));
    };
    results[0] = Some(Value::Integer(value * 10));
    HostOutcome::Completed
}

/// Captures two-part backpressure execution.
#[derive(Debug, PartialEq)]
struct BackpressureRecord {
    first: RunOutcome,
    first_pc: usize,
    first_status: VmStatus,
    first_stack: Vec<Value>,
    second: RunOutcome,
    second_pc: usize,
    second_status: VmStatus,
    second_stack: Vec<Value>,
    attempts: usize,
    saw_uninitialized_retry: bool,
}

/**
 * Verify direct concrete, trait-object, and linked backpressure behavior match.
 */
#[test]
fn backpressure_behavior_matches_across_dispatch_modes() {
    let program = one_call_program("application.block_once");
    let mut concrete_vm = VirtualMachine::new(Arc::clone(&program), VmConfig::default()).unwrap();
    let mut concrete_host = BlockingDirect::default();
    let concrete_first = concrete_vm.run_with_host(10, &mut concrete_host).unwrap();
    let concrete_first_pc = concrete_vm.program_counter();
    let concrete_first_status = concrete_vm.status();
    let concrete_first_stack = concrete_vm.stack().to_vec();
    let concrete_second = concrete_vm.run_with_host(10, &mut concrete_host).unwrap();
    let concrete = BackpressureRecord {
        first: concrete_first,
        first_pc: concrete_first_pc,
        first_status: concrete_first_status,
        first_stack: concrete_first_stack,
        second: concrete_second,
        second_pc: concrete_vm.program_counter(),
        second_status: concrete_vm.status(),
        second_stack: concrete_vm.stack().to_vec(),
        attempts: concrete_host.attempts,
        saw_uninitialized_retry: concrete_host.saw_uninitialized_retry,
    };

    let mut dyn_vm = VirtualMachine::new(Arc::clone(&program), VmConfig::default()).unwrap();
    let mut dyn_host = BlockingDirect::default();
    let host_ref: &mut dyn Host = &mut dyn_host;
    let dyn_first = dyn_vm.run_with_host(10, host_ref).unwrap();
    let dyn_first_pc = dyn_vm.program_counter();
    let dyn_first_status = dyn_vm.status();
    let dyn_first_stack = dyn_vm.stack().to_vec();
    let dyn_second = dyn_vm.run_with_host(10, host_ref).unwrap();
    let trait_object = BackpressureRecord {
        first: dyn_first,
        first_pc: dyn_first_pc,
        first_status: dyn_first_status,
        first_stack: dyn_first_stack,
        second: dyn_second,
        second_pc: dyn_vm.program_counter(),
        second_status: dyn_vm.status(),
        second_stack: dyn_vm.stack().to_vec(),
        attempts: dyn_host.attempts,
        saw_uninitialized_retry: dyn_host.saw_uninitialized_retry,
    };

    let mut registry = HostRegistry::<BlockingContext>::new();
    registry
        .register(
            "application.block_once",
            HostFunctionSignature::new(vec![ValueType::Integer], vec![ValueType::Integer]),
            blocking_linked,
        )
        .unwrap();
    let linked = registry.link(&program).unwrap();
    let mut runtime = linked.virtual_machine(VmConfig::default()).unwrap();
    let mut context = BlockingContext::default();
    let linked_first = runtime.run(10, &mut context).unwrap();
    let linked_first_pc = runtime.program_counter();
    let linked_first_status = runtime.status();
    let linked_first_stack = runtime.stack().to_vec();
    let linked_second = runtime.run(10, &mut context).unwrap();
    let linked = BackpressureRecord {
        first: linked_first,
        first_pc: linked_first_pc,
        first_status: linked_first_status,
        first_stack: linked_first_stack,
        second: linked_second,
        second_pc: runtime.program_counter(),
        second_status: runtime.status(),
        second_stack: runtime.stack().to_vec(),
        attempts: context.attempts,
        saw_uninitialized_retry: context.saw_uninitialized_retry,
    };

    assert_eq!(concrete, trait_object);
    assert_eq!(concrete, linked);
    assert_eq!(concrete.first.reason, StopReason::HostWouldBlock);
    assert_eq!(concrete.first.executed_instructions, 1);
    assert_eq!(concrete.first_pc, 1);
    assert_eq!(concrete.first_status, VmStatus::Suspended);
    assert_eq!(concrete.first_stack, vec![Value::Integer(6)]);
    assert_eq!(concrete.second.reason, StopReason::Halted);
    assert_eq!(concrete.second.executed_instructions, 2);
    assert_eq!(concrete.second_stack, vec![Value::Integer(60)]);
    assert_eq!(concrete.attempts, 2);
    assert!(concrete.saw_uninitialized_retry);
}
