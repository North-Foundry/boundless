use std::sync::Arc;
use std::sync::atomic::{AtomicUsize, Ordering};

use boundless_bytecode::{
    HostFunctionSignature, HostImport, Instruction, Program, Value, ValueType,
};
use boundless_vm::{
    HostBindingError, HostError, HostLinkError, HostOutcome, HostRegistry, LinkedVirtualMachine,
    StopReason, VirtualMachine, VmConfig,
};

static LINK_INVOCATIONS: AtomicUsize = AtomicUsize::new(0);

/**
 * Build an empty-parameter, integer-returning signature.
 */
fn producer_signature() -> HostFunctionSignature {
    HostFunctionSignature::new(Vec::new(), vec![ValueType::Integer])
}

/**
 * Build an empty-parameter integer-returning import.
 */
fn producer_import(name: &str) -> HostImport {
    HostImport::new(name, producer_signature())
}

/**
 * Write one integer result or report a test error.
 */
fn write_integer(results: &mut [Option<Value>], value: i64) -> HostOutcome {
    let [result] = results else {
        return HostOutcome::Failed(HostError::new(99));
    };
    *result = Some(Value::Integer(value));
    HostOutcome::Completed
}

/**
 * Complete without writing any result values.
 */
fn noop(_: &mut (), _: &[Value], _: &mut [Option<Value>]) -> HostOutcome {
    HostOutcome::Completed
}

/**
 * Return ten, twenty, or thirty as an integer result.
 */
fn return_ten(_: &mut (), _: &[Value], results: &mut [Option<Value>]) -> HostOutcome {
    write_integer(results, 10)
}

/**
 * Return twenty as an integer result.
 */
fn return_twenty(_: &mut (), _: &[Value], results: &mut [Option<Value>]) -> HostOutcome {
    write_integer(results, 20)
}

/**
 * Return thirty as an integer result.
 */
fn return_thirty(_: &mut (), _: &[Value], results: &mut [Option<Value>]) -> HostOutcome {
    write_integer(results, 30)
}

/**
 * Count how many times linking executes a registered handler.
 */
fn counting_handler(_: &mut (), _: &[Value], results: &mut [Option<Value>]) -> HostOutcome {
    LINK_INVOCATIONS.fetch_add(1, Ordering::SeqCst);
    write_integer(results, 1)
}

/**
 * Build a program whose instructions call the supplied program-local indices.
 */
fn call_program(imports: Vec<HostImport>, call_indices: &[u32]) -> Arc<Program> {
    let mut instructions: Vec<Instruction> = call_indices
        .iter()
        .copied()
        .map(Instruction::CallHost)
        .collect();
    instructions.push(Instruction::Halt);
    Arc::new(Program::new_with_host_imports(instructions, Vec::new(), 0, imports).unwrap())
}

/**
 * Build a program declaring one import with the supplied signature.
 */
fn single_import_program(expected: HostFunctionSignature) -> Arc<Program> {
    Arc::new(
        Program::new_with_host_imports(
            vec![Instruction::Halt],
            Vec::new(),
            0,
            vec![HostImport::new("custom.operation", expected)],
        )
        .unwrap(),
    )
}

/**
 * Verify that a parameter signature mismatch reports both signatures.
 */
fn assert_parameter_mismatch(expected: HostFunctionSignature, registered: HostFunctionSignature) {
    let mut registry = HostRegistry::<()>::new();
    registry
        .register("custom.operation", registered.clone(), noop)
        .unwrap();
    let program = single_import_program(expected.clone());
    let expected_types = expected.parameter_types().to_vec();
    let registered_types = registered.parameter_types().to_vec();
    assert_eq!(
        registry.link(&program).err(),
        Some(HostLinkError::ParameterMismatch {
            import_index: 0,
            name: "custom.operation".to_owned(),
            expected: expected_types,
            registered: registered_types,
        })
    );
}

/**
 * Verify that a return signature mismatch reports both signatures.
 */
fn assert_return_mismatch(expected: HostFunctionSignature, registered: HostFunctionSignature) {
    let mut registry = HostRegistry::<()>::new();
    registry
        .register("custom.operation", registered.clone(), noop)
        .unwrap();
    let program = single_import_program(expected.clone());
    let expected_types = expected.return_types().to_vec();
    let registered_types = registered.return_types().to_vec();
    assert_eq!(
        registry.link(&program).err(),
        Some(HostLinkError::ReturnMismatch {
            import_index: 0,
            name: "custom.operation".to_owned(),
            expected: expected_types,
            registered: registered_types,
        })
    );
}

/**
 * Verifies empty registries and programs without imports link successfully.
 */
#[test]
fn empty_registry_links_program_without_imports() {
    let registry = HostRegistry::<()>::new();
    let program =
        Arc::new(Program::new(vec![Instruction::Nop, Instruction::Halt], Vec::new(), 0).unwrap());
    let linked = registry.link(&program).unwrap();

    assert_eq!(linked.import_count(), 0);
    assert!(std::ptr::eq(linked.program(), program.as_ref()));

    let mut runtime = linked.virtual_machine(VmConfig::default()).unwrap();
    assert!(std::ptr::eq(runtime.program(), program.as_ref()));
    let outcome = runtime.run(10, &mut ()).unwrap();
    assert_eq!(outcome.reason, StopReason::Halted);
    assert_eq!(outcome.executed_instructions, 2);
}

/**
 * Verifies linking rejects the first missing symbolic import.
 */
#[test]
fn missing_functions_are_rejected() {
    let registry = HostRegistry::<()>::new();
    let program = call_program(vec![producer_import("missing.function")], &[0]);
    assert_eq!(
        registry.link(&program).err(),
        Some(HostLinkError::MissingFunction {
            import_index: 0,
            name: "missing.function".to_owned(),
        })
    );

    let mut partial = HostRegistry::<()>::new();
    partial
        .register("present.function", producer_signature(), return_ten)
        .unwrap();
    let program = call_program(
        vec![
            producer_import("present.function"),
            producer_import("absent.function"),
        ],
        &[0, 1],
    );
    assert_eq!(
        partial.link(&program).err(),
        Some(HostLinkError::MissingFunction {
            import_index: 1,
            name: "absent.function".to_owned(),
        })
    );
}

/**
 * Verifies argument count mismatches are rejected.
 */
#[test]
fn argument_count_mismatches_are_rejected() {
    assert_parameter_mismatch(
        HostFunctionSignature::new(vec![ValueType::Integer], Vec::new()),
        HostFunctionSignature::new(Vec::new(), Vec::new()),
    );
    assert_parameter_mismatch(
        HostFunctionSignature::new(Vec::new(), Vec::new()),
        HostFunctionSignature::new(vec![ValueType::Integer], Vec::new()),
    );
}

/**
 * Verifies argument type mismatches are rejected without conversion.
 */
#[test]
fn argument_type_mismatches_are_rejected() {
    assert_parameter_mismatch(
        HostFunctionSignature::new(vec![ValueType::Integer], Vec::new()),
        HostFunctionSignature::new(vec![ValueType::Float], Vec::new()),
    );
    assert_parameter_mismatch(
        HostFunctionSignature::new(vec![ValueType::Bool], Vec::new()),
        HostFunctionSignature::new(vec![ValueType::Integer], Vec::new()),
    );
}

/**
 * Verifies argument order mismatches are rejected.
 */
#[test]
fn argument_order_mismatches_are_rejected() {
    assert_parameter_mismatch(
        HostFunctionSignature::new(vec![ValueType::Integer, ValueType::Float], Vec::new()),
        HostFunctionSignature::new(vec![ValueType::Float, ValueType::Integer], Vec::new()),
    );
}

/**
 * Verifies return count mismatches are rejected.
 */
#[test]
fn return_count_mismatches_are_rejected() {
    assert_return_mismatch(
        HostFunctionSignature::new(
            vec![ValueType::Integer],
            vec![ValueType::Integer, ValueType::Integer],
        ),
        HostFunctionSignature::new(vec![ValueType::Integer], vec![ValueType::Integer]),
    );
    assert_return_mismatch(
        HostFunctionSignature::new(vec![ValueType::Integer], Vec::new()),
        HostFunctionSignature::new(vec![ValueType::Integer], vec![ValueType::Integer]),
    );
}

/**
 * Verifies return type mismatches are rejected without conversion.
 */
#[test]
fn return_type_mismatches_are_rejected() {
    assert_return_mismatch(
        HostFunctionSignature::new(vec![ValueType::Integer], vec![ValueType::Integer]),
        HostFunctionSignature::new(vec![ValueType::Integer], vec![ValueType::Float]),
    );
    assert_return_mismatch(
        HostFunctionSignature::new(vec![ValueType::Bool], vec![ValueType::Bool]),
        HostFunctionSignature::new(vec![ValueType::Bool], vec![ValueType::Integer]),
    );
}

/**
 * Verifies return order mismatches are rejected.
 */
#[test]
fn return_order_mismatches_are_rejected() {
    assert_return_mismatch(
        HostFunctionSignature::new(
            vec![ValueType::Integer],
            vec![ValueType::Integer, ValueType::Float],
        ),
        HostFunctionSignature::new(
            vec![ValueType::Integer],
            vec![ValueType::Float, ValueType::Integer],
        ),
    );
}

/**
 * Verifies parameter mismatches are reported before return mismatches.
 */
#[test]
fn parameter_mismatch_is_reported_before_return_mismatch() {
    let expected = HostFunctionSignature::new(vec![ValueType::Integer], vec![ValueType::Integer]);
    let registered = HostFunctionSignature::new(vec![ValueType::Float], vec![ValueType::Float]);
    let mut registry = HostRegistry::<()>::new();
    registry
        .register("custom.operation", registered.clone(), noop)
        .unwrap();
    let program = single_import_program(expected.clone());
    let expected_types = expected.parameter_types().to_vec();
    let registered_types = registered.parameter_types().to_vec();
    assert_eq!(
        registry.link(&program).err(),
        Some(HostLinkError::ParameterMismatch {
            import_index: 0,
            name: "custom.operation".to_owned(),
            expected: expected_types,
            registered: registered_types,
        })
    );
}

/**
 * Verifies registration order does not affect program-local import order.
 */
#[test]
fn registration_order_does_not_affect_program_import_order() {
    let mut registry = HostRegistry::<()>::new();
    registry
        .register("custom.first", producer_signature(), return_ten)
        .unwrap();
    registry
        .register("custom.second", producer_signature(), return_twenty)
        .unwrap();
    registry
        .register("custom.third", producer_signature(), return_thirty)
        .unwrap();

    let program = call_program(
        vec![
            producer_import("custom.third"),
            producer_import("custom.first"),
        ],
        &[0, 1],
    );
    let linked = registry.link(&program).unwrap();
    let mut runtime = linked.virtual_machine(VmConfig::default()).unwrap();
    let outcome = runtime.run(10, &mut ()).unwrap();

    assert_eq!(outcome.reason, StopReason::Halted);
    assert_eq!(runtime.stack(), &[Value::Integer(30), Value::Integer(10)]);
}

/**
 * Verifies multiple programs can assign different indices to shared functions.
 */
#[test]
fn multiple_programs_share_functions_at_different_indices() {
    let mut registry = HostRegistry::<()>::new();
    registry
        .register("custom.first", producer_signature(), return_ten)
        .unwrap();
    registry
        .register("custom.second", producer_signature(), return_twenty)
        .unwrap();
    registry
        .register("custom.third", producer_signature(), return_thirty)
        .unwrap();

    let reordered = call_program(
        vec![
            producer_import("custom.third"),
            producer_import("custom.first"),
        ],
        &[0, 1],
    );
    let full = call_program(
        vec![
            producer_import("custom.first"),
            producer_import("custom.second"),
            producer_import("custom.third"),
        ],
        &[2, 0, 1],
    );

    let reordered_linked = registry.link(&reordered).unwrap();
    let full_linked = registry.link(&full).unwrap();
    let mut reordered_runtime = reordered_linked
        .virtual_machine(VmConfig::default())
        .unwrap();
    let mut full_runtime = full_linked.virtual_machine(VmConfig::default()).unwrap();

    assert_eq!(
        reordered_runtime.run(10, &mut ()).unwrap().reason,
        StopReason::Halted
    );
    assert_eq!(
        full_runtime.run(10, &mut ()).unwrap().reason,
        StopReason::Halted
    );
    assert_eq!(
        reordered_runtime.stack(),
        &[Value::Integer(30), Value::Integer(10)]
    );
    assert_eq!(
        full_runtime.stack(),
        &[Value::Integer(30), Value::Integer(10), Value::Integer(20)]
    );
}

/**
 * Verifies linking never invokes a registered handler, including on failure.
 */
#[test]
fn linking_does_not_invoke_handlers() {
    LINK_INVOCATIONS.store(0, Ordering::SeqCst);
    let mut registry = HostRegistry::<()>::new();
    registry
        .register("custom.counted", producer_signature(), counting_handler)
        .unwrap();

    let program = call_program(vec![producer_import("custom.counted")], &[0]);
    let linked = registry.link(&program).unwrap();
    assert_eq!(LINK_INVOCATIONS.load(Ordering::SeqCst), 0);

    let failing = call_program(
        vec![
            producer_import("custom.counted"),
            producer_import("custom.missing"),
        ],
        &[0, 1],
    );
    assert!(registry.link(&failing).is_err());
    assert_eq!(LINK_INVOCATIONS.load(Ordering::SeqCst), 0);

    let mut runtime = linked.virtual_machine(VmConfig::default()).unwrap();
    runtime.run(10, &mut ()).unwrap();
    assert_eq!(LINK_INVOCATIONS.load(Ordering::SeqCst), 1);
}

/**
 * Verifies a linked dispatch table is independent of later registry changes.
 */
#[test]
fn linked_host_remains_coherent_after_registry_changes() {
    let program = call_program(vec![producer_import("custom.echo")], &[0]);
    let mut registry = HostRegistry::<()>::new();
    registry
        .register("custom.echo", producer_signature(), return_ten)
        .unwrap();
    let linked = registry.link(&program).unwrap();

    registry
        .register("custom.unrelated", producer_signature(), return_twenty)
        .unwrap();
    assert!(
        registry
            .register("custom.echo", producer_signature(), return_thirty)
            .is_err()
    );
    drop(registry);

    let mut replacement = HostRegistry::<()>::new();
    replacement
        .register("custom.echo", producer_signature(), return_thirty)
        .unwrap();
    let replacement_linked = replacement.link(&program).unwrap();

    let mut original_runtime = linked.virtual_machine(VmConfig::default()).unwrap();
    let mut replacement_runtime = replacement_linked
        .virtual_machine(VmConfig::default())
        .unwrap();
    original_runtime.run(10, &mut ()).unwrap();
    replacement_runtime.run(10, &mut ()).unwrap();

    assert_eq!(original_runtime.stack(), &[Value::Integer(10)]);
    assert_eq!(replacement_runtime.stack(), &[Value::Integer(30)]);
}

/**
 * Verifies the safe linked API rejects a VM running another program allocation.
 */
#[test]
fn incompatible_program_cannot_execute_through_linked_api() {
    let mut registry = HostRegistry::<()>::new();
    registry
        .register("custom.first", producer_signature(), return_ten)
        .unwrap();
    registry
        .register("custom.second", producer_signature(), return_twenty)
        .unwrap();

    let program = call_program(vec![producer_import("custom.first")], &[0]);
    let incompatible = call_program(vec![producer_import("custom.second")], &[0]);
    let linked = registry.link(&program).unwrap();

    let incompatible_vm =
        VirtualMachine::new(Arc::clone(&incompatible), VmConfig::default()).unwrap();
    assert_eq!(
        LinkedVirtualMachine::from_virtual_machine(&linked, incompatible_vm).err(),
        Some(HostBindingError::IncompatibleProgram)
    );

    let clone_vm = VirtualMachine::new(Arc::new((*program).clone()), VmConfig::default()).unwrap();
    assert_eq!(
        LinkedVirtualMachine::from_virtual_machine(&linked, clone_vm).err(),
        Some(HostBindingError::IncompatibleProgram)
    );

    let same_imports_different_body = Arc::new(
        Program::new_with_host_imports(
            vec![
                Instruction::CallHost(0),
                Instruction::CallHost(0),
                Instruction::Halt,
            ],
            Vec::new(),
            0,
            vec![producer_import("custom.first")],
        )
        .unwrap(),
    );
    let same_imports_vm =
        VirtualMachine::new(same_imports_different_body, VmConfig::default()).unwrap();
    assert_eq!(
        LinkedVirtualMachine::from_virtual_machine(&linked, same_imports_vm).err(),
        Some(HostBindingError::IncompatibleProgram)
    );

    let compatible_vm = VirtualMachine::new(Arc::clone(&program), VmConfig::default()).unwrap();
    let mut runtime = LinkedVirtualMachine::from_virtual_machine(&linked, compatible_vm)
        .expect("the exact linked program allocation should bind");
    runtime.run(10, &mut ()).unwrap();
    assert_eq!(runtime.stack(), &[Value::Integer(10)]);
}

/**
 * Verifies the direct linked VM constructor always uses the linked program.
 */
#[test]
fn linked_virtual_machine_uses_bound_program_identity() {
    let mut registry = HostRegistry::<()>::new();
    registry
        .register("custom.first", producer_signature(), return_ten)
        .unwrap();
    let program = call_program(vec![producer_import("custom.first")], &[0]);
    let linked = registry.link(&program).unwrap();
    let mut runtime = linked.virtual_machine(VmConfig::default()).unwrap();

    assert!(std::ptr::eq(linked.program(), program.as_ref()));
    assert!(std::ptr::eq(runtime.program(), program.as_ref()));
    assert_eq!(linked.import_count(), 1);
    let outcome = runtime.run(10, &mut ()).unwrap();
    assert_eq!(outcome.reason, StopReason::Halted);
    assert_eq!(runtime.stack(), &[Value::Integer(10)]);
}
