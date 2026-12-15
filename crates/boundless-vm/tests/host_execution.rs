use std::sync::Arc;

use boundless_bytecode::{
    HostFunctionSignature, HostImport, Instruction, Program, Value, ValueType,
};
use boundless_vm::{
    Host, HostError, HostFunctionId, HostOutcome, HostRegistry, StepOutcome, StopReason,
    VirtualMachine, VmConfig, VmError, VmStatus,
};

#[derive(Debug, PartialEq)]
struct ObservedArguments {
    flag: bool,
    count: i64,
    scale: f64,
    offset: i64,
}

#[derive(Debug, Default, PartialEq)]
struct ApplicationContext {
    accepted_operations: Vec<i64>,
    emitted_events: usize,
    invocations: usize,
    observed: Option<ObservedArguments>,
}

/**
 * Build a host import from explicit parameter and return types.
 */
fn import(name: &str, parameters: Vec<ValueType>, returns: Vec<ValueType>) -> HostImport {
    HostImport::new(name, HostFunctionSignature::new(parameters, returns))
}

/**
 * Verify and record ordered mixed-type arguments and ordered results.
 */
fn combine(
    context: &mut ApplicationContext,
    arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    context.invocations += 1;
    let (
        [
            Value::Bool(flag),
            Value::Integer(count),
            Value::Float(scale),
            Value::Integer(offset),
        ],
        [first, second, third],
    ) = (arguments, results)
    else {
        return HostOutcome::Failed(HostError::new(1));
    };
    context.observed = Some(ObservedArguments {
        flag: *flag,
        count: *count,
        scale: *scale,
        offset: *offset,
    });
    *first = Some(Value::Float(*scale + *count as f64));
    *second = Some(Value::Integer(*offset - *count));
    *third = Some(Value::Bool(!*flag));
    HostOutcome::Completed
}

/**
 * Record an application event without arguments or results.
 */
fn emit_event(
    context: &mut ApplicationContext,
    arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    if !arguments.is_empty() || !results.is_empty() {
        return HostOutcome::Failed(HostError::new(2));
    }
    context.invocations += 1;
    context.emitted_events += 1;
    HostOutcome::Completed
}

/**
 * Record one submitted integer operation.
 */
fn submit_operation(
    context: &mut ApplicationContext,
    arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    context.invocations += 1;
    let [Value::Integer(operation)] = arguments else {
        return HostOutcome::Failed(HostError::new(3));
    };
    if !results.is_empty() {
        return HostOutcome::Failed(HostError::new(4));
    }
    context.accepted_operations.push(*operation);
    HostOutcome::Completed
}

/**
 * Return the number of accepted operations as an integer result.
 */
fn accepted_count(
    context: &mut ApplicationContext,
    arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    context.invocations += 1;
    let [result] = results else {
        return HostOutcome::Failed(HostError::new(5));
    };
    if !arguments.is_empty() {
        return HostOutcome::Failed(HostError::new(6));
    }
    *result = Some(Value::Integer(
        i64::try_from(context.accepted_operations.len()).unwrap(),
    ));
    HostOutcome::Completed
}

/**
 * Report a host-defined failure code.
 */
fn reject(
    context: &mut ApplicationContext,
    _arguments: &[Value],
    _results: &mut [Option<Value>],
) -> HostOutcome {
    context.invocations += 1;
    HostOutcome::Failed(HostError::new(17))
}

/**
 * Write a result with the wrong type to verify VM validation.
 */
fn invalid_result(
    context: &mut ApplicationContext,
    _arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    context.invocations += 1;
    let [result] = results else {
        return HostOutcome::Failed(HostError::new(7));
    };
    *result = Some(Value::Float(2.5));
    HostOutcome::Completed
}

/**
 * Double an integer argument using context-backed invocation accounting.
 */
fn double_operation(
    context: &mut ApplicationContext,
    arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    context.invocations += 1;
    let ([Value::Integer(value)], [result]) = (arguments, results) else {
        return HostOutcome::Failed(HostError::new(8));
    };
    *result = Some(Value::Integer(value * 2));
    HostOutcome::Completed
}

/**
 * Verifies mixed types, argument order, context mutation, and result order.
 */
#[test]
fn handler_receives_context_arguments_and_writes_ordered_results() {
    let program = Arc::new(
        Program::new_with_host_imports(
            vec![
                Instruction::PushConstant(0),
                Instruction::PushConstant(1),
                Instruction::PushConstant(2),
                Instruction::PushConstant(3),
                Instruction::CallHost(0),
                Instruction::Halt,
            ],
            vec![
                Value::Bool(true),
                Value::Integer(7),
                Value::Float(2.5),
                Value::Integer(9),
            ],
            0,
            vec![import(
                "custom.combine",
                vec![
                    ValueType::Bool,
                    ValueType::Integer,
                    ValueType::Float,
                    ValueType::Integer,
                ],
                vec![ValueType::Float, ValueType::Integer, ValueType::Bool],
            )],
        )
        .unwrap(),
    );
    let mut registry = HostRegistry::<ApplicationContext>::new();
    registry
        .register(
            "custom.combine",
            HostFunctionSignature::new(
                vec![
                    ValueType::Bool,
                    ValueType::Integer,
                    ValueType::Float,
                    ValueType::Integer,
                ],
                vec![ValueType::Float, ValueType::Integer, ValueType::Bool],
            ),
            combine,
        )
        .unwrap();
    let linked = registry.link(&program).unwrap();
    let mut runtime = linked.virtual_machine(VmConfig::default()).unwrap();
    let mut context = ApplicationContext::default();

    let outcome = runtime.run(20, &mut context).unwrap();

    assert_eq!(outcome.reason, StopReason::Halted);
    assert_eq!(outcome.executed_instructions, 6);
    assert_eq!(
        runtime.stack(),
        &[Value::Float(9.5), Value::Integer(2), Value::Bool(false),]
    );
    assert_eq!(context.invocations, 1);
    assert_eq!(
        context.observed,
        Some(ObservedArguments {
            flag: true,
            count: 7,
            scale: 2.5,
            offset: 9,
        })
    );
}

/**
 * Verifies zero-argument, zero-result handlers work with zero stack capacity.
 */
#[test]
fn zero_argument_zero_result_handler_is_invoked() {
    let program = Arc::new(
        Program::new_with_host_imports(
            vec![
                Instruction::CallHost(0),
                Instruction::CallHost(0),
                Instruction::Halt,
            ],
            Vec::new(),
            0,
            vec![import("application.emit", Vec::new(), Vec::new())],
        )
        .unwrap(),
    );
    let mut registry = HostRegistry::<ApplicationContext>::new();
    registry
        .register(
            "application.emit",
            HostFunctionSignature::new(Vec::new(), Vec::new()),
            emit_event,
        )
        .unwrap();
    let linked = registry.link(&program).unwrap();
    let mut runtime = linked
        .virtual_machine(VmConfig {
            max_stack_depth: 0,
            max_locals: 0,
        })
        .unwrap();
    let mut context = ApplicationContext::default();

    let outcome = runtime.run(10, &mut context).unwrap();

    assert_eq!(outcome.reason, StopReason::Halted);
    assert_eq!(runtime.stack(), &[]);
    assert_eq!(runtime.program_counter(), 2);
    assert_eq!(context.emitted_events, 2);
    assert_eq!(context.invocations, 2);
}

/**
 * Verifies multiple handlers share one application context and return results.
 */
#[test]
fn multiple_registered_handlers_share_context() {
    let program = Arc::new(
        Program::new_with_host_imports(
            vec![
                Instruction::PushConstant(0),
                Instruction::CallHost(0),
                Instruction::PushConstant(1),
                Instruction::CallHost(0),
                Instruction::CallHost(1),
                Instruction::Halt,
            ],
            vec![Value::Integer(4), Value::Integer(7)],
            0,
            vec![
                import("application.submit", vec![ValueType::Integer], Vec::new()),
                import("application.count", Vec::new(), vec![ValueType::Integer]),
            ],
        )
        .unwrap(),
    );
    let mut registry = HostRegistry::<ApplicationContext>::new();
    registry
        .register(
            "application.submit",
            HostFunctionSignature::new(vec![ValueType::Integer], Vec::new()),
            submit_operation,
        )
        .unwrap();
    registry
        .register(
            "application.count",
            HostFunctionSignature::new(Vec::new(), vec![ValueType::Integer]),
            accepted_count,
        )
        .unwrap();
    let linked = registry.link(&program).unwrap();
    let mut runtime = linked.virtual_machine(VmConfig::default()).unwrap();
    let mut context = ApplicationContext::default();

    let outcome = runtime.run(20, &mut context).unwrap();

    assert_eq!(outcome.reason, StopReason::Halted);
    assert_eq!(context.accepted_operations, vec![4, 7]);
    assert_eq!(runtime.stack(), &[Value::Integer(2)]);
    assert_eq!(context.invocations, 3);
}

/**
 * Verifies linked step execution advances incrementally and reset reuses state.
 */
#[test]
fn linked_step_and_reset_forward_handler_outcomes() {
    let program = Arc::new(
        Program::new_with_host_imports(
            vec![
                Instruction::PushConstant(0),
                Instruction::CallHost(0),
                Instruction::Halt,
            ],
            vec![Value::Integer(7)],
            0,
            vec![import(
                "custom.double",
                vec![ValueType::Integer],
                vec![ValueType::Integer],
            )],
        )
        .unwrap(),
    );
    let mut registry = HostRegistry::<ApplicationContext>::new();
    registry
        .register(
            "custom.double",
            HostFunctionSignature::new(vec![ValueType::Integer], vec![ValueType::Integer]),
            double_operation,
        )
        .unwrap();
    let linked = registry.link(&program).unwrap();
    let mut runtime = linked.virtual_machine(VmConfig::default()).unwrap();
    let mut context = ApplicationContext::default();

    assert_eq!(runtime.step(&mut context), Ok(StepOutcome::Advanced));
    assert_eq!(runtime.program_counter(), 1);
    assert_eq!(runtime.stack(), &[Value::Integer(7)]);
    assert_eq!(runtime.step(&mut context), Ok(StepOutcome::Advanced));
    assert_eq!(runtime.program_counter(), 2);
    assert_eq!(runtime.stack(), &[Value::Integer(14)]);
    assert_eq!(runtime.step(&mut context), Ok(StepOutcome::Halted));
    assert_eq!(runtime.status(), VmStatus::Halted);
    assert_eq!(context.invocations, 1);

    runtime.reset();
    assert_eq!(runtime.status(), VmStatus::Ready);
    assert_eq!(runtime.program_counter(), 0);
    assert!(runtime.stack().is_empty());
    assert_eq!(
        runtime.run(10, &mut context).unwrap().reason,
        StopReason::Halted
    );
    assert_eq!(runtime.stack(), &[Value::Integer(14)]);
    assert_eq!(context.invocations, 2);
}

/**
 * Verifies host-reported failures fault the linked VM and preserve instruction
 * state without invoking the handler again.
 */
#[test]
fn host_reported_failure_preserves_instruction_state() {
    let program = Arc::new(
        Program::new_with_host_imports(
            vec![
                Instruction::PushConstant(0),
                Instruction::StoreLocal(0),
                Instruction::PushConstant(1),
                Instruction::CallHost(0),
                Instruction::Halt,
            ],
            vec![Value::Integer(50), Value::Integer(9)],
            1,
            vec![import(
                "application.reject",
                vec![ValueType::Integer],
                vec![ValueType::Integer],
            )],
        )
        .unwrap(),
    );
    let mut registry = HostRegistry::<ApplicationContext>::new();
    registry
        .register(
            "application.reject",
            HostFunctionSignature::new(vec![ValueType::Integer], vec![ValueType::Integer]),
            reject,
        )
        .unwrap();
    let linked = registry.link(&program).unwrap();
    let mut runtime = linked
        .virtual_machine(VmConfig {
            max_stack_depth: 1,
            max_locals: 1,
        })
        .unwrap();
    let mut context = ApplicationContext::default();

    assert_eq!(
        runtime.run(10, &mut context),
        Err(VmError::HostFailed {
            program_counter: 3,
            function_index: 0,
            error: HostError::new(17),
        })
    );
    assert_eq!(runtime.status(), VmStatus::Faulted);
    assert_eq!(runtime.program_counter(), 3);
    assert_eq!(runtime.stack(), &[Value::Integer(9)]);
    assert_eq!(runtime.locals(), &[Some(Value::Integer(50))]);
    assert_eq!(context.invocations, 1);
    assert!(context.accepted_operations.is_empty());

    assert_eq!(
        runtime.run(10, &mut context),
        Err(VmError::InvalidExecutionState {
            status: VmStatus::Faulted,
        })
    );
    assert_eq!(context.invocations, 1);
}

/**
 * Verifies VM result validation still rejects invalid linked handler results
 * without committing the call.
 */
#[test]
fn invalid_handler_result_faults_without_committing() {
    let program = Arc::new(
        Program::new_with_host_imports(
            vec![
                Instruction::PushConstant(0),
                Instruction::CallHost(0),
                Instruction::Halt,
            ],
            vec![Value::Integer(5)],
            0,
            vec![import(
                "application.invalid_result",
                vec![ValueType::Integer],
                vec![ValueType::Integer],
            )],
        )
        .unwrap(),
    );
    let mut registry = HostRegistry::<ApplicationContext>::new();
    registry
        .register(
            "application.invalid_result",
            HostFunctionSignature::new(vec![ValueType::Integer], vec![ValueType::Integer]),
            invalid_result,
        )
        .unwrap();
    let linked = registry.link(&program).unwrap();
    let mut runtime = linked.virtual_machine(VmConfig::default()).unwrap();
    let mut context = ApplicationContext::default();

    assert_eq!(
        runtime.run(10, &mut context),
        Err(VmError::InvalidHostResultType {
            program_counter: 1,
            function_index: 0,
            result_index: 0,
            expected: ValueType::Integer,
            actual: ValueType::Float,
        })
    );
    assert_eq!(runtime.status(), VmStatus::Faulted);
    assert_eq!(runtime.program_counter(), 1);
    assert_eq!(runtime.stack(), &[Value::Integer(5)]);
    assert_eq!(context.invocations, 1);
}

/**
 * Custom direct `Host` implementations continue to work and match linked
 * registry execution for the same program.
 */
struct DirectHost {
    accepted_operations: Vec<i64>,
}

impl Host for DirectHost {
    /**
     * Implement the same two program-local functions without a registry.
     */
    fn invoke(
        &mut self,
        function: HostFunctionId,
        arguments: &[Value],
        results: &mut [Option<Value>],
    ) -> HostOutcome {
        match function.index() {
            0 => {
                let [Value::Integer(operation)] = arguments else {
                    return HostOutcome::Failed(HostError::new(10));
                };
                self.accepted_operations.push(*operation);
                HostOutcome::Completed
            }
            1 => {
                let [result] = results else {
                    return HostOutcome::Failed(HostError::new(11));
                };
                *result = Some(Value::Integer(self.accepted_operations.len() as i64));
                HostOutcome::Completed
            }
            _ => HostOutcome::Failed(HostError::new(12)),
        }
    }
}

/**
 * Verifies the registry is optional and direct hosts remain compatible.
 */
#[test]
fn direct_custom_host_continues_to_work() {
    let program = Arc::new(
        Program::new_with_host_imports(
            vec![
                Instruction::PushConstant(0),
                Instruction::CallHost(0),
                Instruction::PushConstant(1),
                Instruction::CallHost(0),
                Instruction::CallHost(1),
                Instruction::Halt,
            ],
            vec![Value::Integer(4), Value::Integer(7)],
            0,
            vec![
                import("application.submit", vec![ValueType::Integer], Vec::new()),
                import("application.count", Vec::new(), vec![ValueType::Integer]),
            ],
        )
        .unwrap(),
    );

    let mut direct_vm = VirtualMachine::new(Arc::clone(&program), VmConfig::default()).unwrap();
    let mut direct_host = DirectHost {
        accepted_operations: Vec::new(),
    };
    let direct_outcome = direct_vm.run_with_host(20, &mut direct_host).unwrap();

    let mut registry = HostRegistry::<ApplicationContext>::new();
    registry
        .register(
            "application.submit",
            HostFunctionSignature::new(vec![ValueType::Integer], Vec::new()),
            submit_operation,
        )
        .unwrap();
    registry
        .register(
            "application.count",
            HostFunctionSignature::new(Vec::new(), vec![ValueType::Integer]),
            accepted_count,
        )
        .unwrap();
    let linked = registry.link(&program).unwrap();
    let mut linked_vm = linked.virtual_machine(VmConfig::default()).unwrap();
    let mut context = ApplicationContext::default();
    let linked_outcome = linked_vm.run(20, &mut context).unwrap();

    assert_eq!(direct_outcome.reason, StopReason::Halted);
    assert_eq!(linked_outcome, direct_outcome);
    assert_eq!(direct_host.accepted_operations, vec![4, 7]);
    assert_eq!(context.accepted_operations, direct_host.accepted_operations);
    assert_eq!(direct_vm.stack(), linked_vm.stack());
    assert_eq!(linked_vm.stack(), &[Value::Integer(2)]);
}
