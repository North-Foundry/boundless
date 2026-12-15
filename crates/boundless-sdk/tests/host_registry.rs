use std::sync::Arc;

use boundless_sdk::prelude::*;

#[derive(Debug, Default)]
struct ApplicationContext {
    accepted_operations: usize,
    latest_operation: i64,
}

/**
 * Record one application-defined operation through the SDK handler contract.
 */
fn emit(
    context: &mut ApplicationContext,
    arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    let [Value::Integer(operation)] = arguments else {
        return HostOutcome::Failed(HostError::new(1));
    };
    if !results.is_empty() {
        return HostOutcome::Failed(HostError::new(2));
    }
    context.accepted_operations += 1;
    context.latest_operation = *operation;
    HostOutcome::Completed
}

/**
 * Report how many operations the application has accepted.
 */
fn summary(
    context: &mut ApplicationContext,
    arguments: &[Value],
    results: &mut [Option<Value>],
) -> HostOutcome {
    if !arguments.is_empty() {
        return HostOutcome::Failed(HostError::new(3));
    }
    let [result] = results else {
        return HostOutcome::Failed(HostError::new(4));
    };
    *result = Some(Value::Integer(context.accepted_operations as i64));
    HostOutcome::Completed
}

/**
 * Verifies an external application defines its own context and functions,
 * registers them through the SDK, links a program, and executes it.
 */
#[test]
fn external_application_registers_links_and_executes_functions() {
    let mut builder = Program::builder();
    let first_operation = builder.add_constant(Value::Integer(3)).unwrap();
    let second_operation = builder.add_constant(Value::Integer(8)).unwrap();
    let summary_import = builder
        .add_host_import(
            "application.summary",
            HostFunctionSignature::new(Vec::new(), vec![ValueType::Integer]),
        )
        .unwrap();
    let emit_import = builder
        .add_host_import(
            "application.emit",
            HostFunctionSignature::new(vec![ValueType::Integer], Vec::new()),
        )
        .unwrap();
    assert_eq!(summary_import, 0);
    assert_eq!(emit_import, 1);
    builder
        .push(Instruction::PushConstant(first_operation))
        .unwrap();
    builder.push_host_call(emit_import).unwrap();
    builder
        .push(Instruction::PushConstant(second_operation))
        .unwrap();
    builder.push_host_call(emit_import).unwrap();
    builder.push_host_call(summary_import).unwrap();
    builder.push(Instruction::Halt).unwrap();
    let program = Arc::new(builder.build().unwrap());

    let mut registry = HostRegistry::<ApplicationContext>::new();
    registry
        .register(
            "application.emit",
            HostFunctionSignature::new(vec![ValueType::Integer], Vec::new()),
            emit,
        )
        .unwrap();
    registry
        .register(
            "application.summary",
            HostFunctionSignature::new(Vec::new(), vec![ValueType::Integer]),
            summary,
        )
        .unwrap();
    let linked = registry.link(&program).unwrap();
    let mut runtime = linked.virtual_machine(VmConfig::default()).unwrap();
    let mut context = ApplicationContext::default();

    let outcome = runtime.run(20, &mut context).unwrap();

    assert_eq!(outcome.reason, StopReason::Halted);
    assert_eq!(outcome.executed_instructions, 6);
    assert_eq!(context.accepted_operations, 2);
    assert_eq!(context.latest_operation, 8);
    assert_eq!(runtime.stack(), &[Value::Integer(2)]);
}

/**
 * A direct host implementation remains available through the public SDK.
 */
struct DirectHost {
    invocations: usize,
}

impl Host for DirectHost {
    /**
     * Count each direct zero-argument, zero-result invocation.
     */
    fn invoke(
        &mut self,
        _function: HostFunctionId,
        arguments: &[Value],
        results: &mut [Option<Value>],
    ) -> HostOutcome {
        assert!(arguments.is_empty());
        assert!(results.is_empty());
        self.invocations += 1;
        HostOutcome::Completed
    }
}

/**
 * Verifies external consumers can bypass the registry with the existing Host
 * trait while using the SDK's public bytecode and VM surfaces.
 */
#[test]
fn direct_host_implementation_works_through_sdk() {
    let program = Arc::new(
        Program::new_with_host_imports(
            vec![
                Instruction::CallHost(0),
                Instruction::CallHost(0),
                Instruction::Halt,
            ],
            Vec::new(),
            0,
            vec![HostImport::new(
                "application.emit",
                HostFunctionSignature::new(Vec::new(), Vec::new()),
            )],
        )
        .unwrap(),
    );
    let mut vm = VirtualMachine::new(program, VmConfig::default()).unwrap();
    let mut host = DirectHost { invocations: 0 };

    let outcome = vm.run_with_host(10, &mut host).unwrap();

    assert_eq!(outcome.reason, StopReason::Halted);
    assert_eq!(host.invocations, 2);
}

/**
 * Verifies `ValueKind` remains a compatible alias for canonical `ValueType`.
 */
#[test]
fn value_kind_alias_matches_canonical_value_type() {
    let alias: ValueKind = ValueType::Integer;
    let canonical: ValueType = alias;
    assert_eq!(canonical, Value::Integer(0).value_type());
    assert_eq!(ValueType::Bool.to_string(), "boolean");
    assert_eq!(ValueType::Integer.to_string(), "integer");
    assert_eq!(ValueType::Float.to_string(), "floating-point");
}

/**
 * Verifies SDK consumers receive the typed error for uninitialized results.
 */
#[test]
fn uninitialized_host_result_is_reported_through_sdk() {
    fn forgetful(_: &mut (), _: &[Value], _: &mut [Option<Value>]) -> HostOutcome {
        HostOutcome::Completed
    }

    let program = Arc::new(
        Program::new_with_host_imports(
            vec![Instruction::CallHost(0), Instruction::Halt],
            Vec::new(),
            0,
            vec![HostImport::new(
                "application.forgetful",
                HostFunctionSignature::new(Vec::new(), vec![ValueType::Bool]),
            )],
        )
        .unwrap(),
    );
    let mut registry = HostRegistry::<()>::new();
    registry
        .register(
            "application.forgetful",
            HostFunctionSignature::new(Vec::new(), vec![ValueType::Bool]),
            forgetful,
        )
        .unwrap();
    let linked = registry.link(&program).unwrap();
    let mut runtime = linked.virtual_machine(VmConfig::default()).unwrap();

    assert_eq!(
        runtime.run(10, &mut ()),
        Err(VmError::UninitializedHostResult {
            program_counter: 0,
            function_index: 0,
            result_index: 0,
        })
    );
}
