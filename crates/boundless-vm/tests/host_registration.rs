use std::sync::Arc;

use boundless_bytecode::{
    HostFunctionSignature, HostImport, Instruction, Program, Value, ValueType,
};
use boundless_vm::{
    HostError, HostOutcome, HostRegistrationError, HostRegistry, StopReason, VmConfig,
};

/**
 * Build an integer-returning signature with one integer parameter.
 */
fn integer_unary_signature() -> HostFunctionSignature {
    HostFunctionSignature::new(vec![ValueType::Integer], vec![ValueType::Integer])
}

/**
 * Write a constant integer result.
 */
fn return_one(_: &mut (), _: &[Value], results: &mut [Option<Value>]) -> HostOutcome {
    let [result] = results else {
        return HostOutcome::Failed(HostError::new(1));
    };
    *result = Some(Value::Integer(1));
    HostOutcome::Completed
}

/**
 * Write a different constant integer result.
 */
fn return_two(_: &mut (), _: &[Value], results: &mut [Option<Value>]) -> HostOutcome {
    let [result] = results else {
        return HostOutcome::Failed(HostError::new(2));
    };
    *result = Some(Value::Integer(2));
    HostOutcome::Completed
}

/**
 * Build a program with one integer import and call through that import.
 */
fn integer_program(name: &str) -> Arc<Program> {
    Arc::new(
        Program::new_with_host_imports(
            vec![
                Instruction::PushConstant(0),
                Instruction::CallHost(0),
                Instruction::Halt,
            ],
            vec![Value::Integer(5)],
            0,
            vec![HostImport::new(name, integer_unary_signature())],
        )
        .unwrap(),
    )
}

/**
 * Verifies a new registry is empty and accepts arbitrary symbolic names.
 */
#[test]
fn empty_registry_accepts_arbitrary_names() {
    let mut registry = HostRegistry::<()>::new();
    assert!(registry.is_empty());
    assert_eq!(registry.len(), 0);

    for name in [
        "motion.linear",
        "custom.multiply",
        "vendor.special_operation",
        "application.emit",
    ] {
        assert_eq!(
            registry.register(name, integer_unary_signature(), return_one),
            Ok(())
        );
    }
    assert!(!registry.is_empty());
    assert_eq!(registry.len(), 4);

    let default_registry = HostRegistry::<()>::default();
    assert!(default_registry.is_empty());
}

/**
 * Verifies empty names are rejected and leave the registry unchanged.
 */
#[test]
fn empty_names_are_rejected_without_modification() {
    let mut registry = HostRegistry::<()>::new();
    assert_eq!(
        registry.register("", integer_unary_signature(), return_one),
        Err(HostRegistrationError::EmptyName)
    );
    assert!(registry.is_empty());

    registry
        .register("application.emit", integer_unary_signature(), return_one)
        .unwrap();
    assert_eq!(
        registry.register(String::new(), integer_unary_signature(), return_two),
        Err(HostRegistrationError::EmptyName)
    );
    assert_eq!(registry.len(), 1);

    let program = integer_program("application.emit");
    let linked = registry.link(&program).unwrap();
    let mut runtime = linked.virtual_machine(VmConfig::default()).unwrap();
    assert_eq!(runtime.run(10, &mut ()).unwrap().reason, StopReason::Halted);
    assert_eq!(runtime.stack(), &[Value::Integer(1)]);
}

/**
 * Verifies duplicate registration fails without replacing the original entry.
 */
#[test]
fn duplicate_names_are_rejected_without_overwriting() {
    let mut registry = HostRegistry::<()>::new();
    registry
        .register("custom.duplicate", integer_unary_signature(), return_one)
        .unwrap();

    let replacement_signature =
        HostFunctionSignature::new(vec![ValueType::Float], vec![ValueType::Bool]);
    assert_eq!(
        registry.register("custom.duplicate", replacement_signature, return_two),
        Err(HostRegistrationError::DuplicateName {
            name: "custom.duplicate".to_owned(),
        })
    );
    assert_eq!(registry.len(), 1);

    let program = integer_program("custom.duplicate");
    let linked = registry.link(&program).unwrap();
    let mut runtime = linked.virtual_machine(VmConfig::default()).unwrap();
    assert_eq!(runtime.run(10, &mut ()).unwrap().reason, StopReason::Halted);
    assert_eq!(runtime.stack(), &[Value::Integer(1)]);
}

/**
 * Verifies independent registries maintain separate function tables.
 */
#[test]
fn independent_registries_do_not_share_state() {
    let mut first = HostRegistry::<()>::new();
    first
        .register("shared.function", integer_unary_signature(), return_one)
        .unwrap();

    let mut second = HostRegistry::<()>::new();
    assert!(second.is_empty());
    second
        .register("shared.function", integer_unary_signature(), return_two)
        .unwrap();
    assert_eq!(first.len(), 1);
    assert_eq!(second.len(), 1);

    let first_program = integer_program("shared.function");
    let second_program = integer_program("shared.function");
    let first_linked = first.link(&first_program).unwrap();
    let second_linked = second.link(&second_program).unwrap();
    let mut first_runtime = first_linked.virtual_machine(VmConfig::default()).unwrap();
    let mut second_runtime = second_linked.virtual_machine(VmConfig::default()).unwrap();

    assert_eq!(
        first_runtime.run(10, &mut ()).unwrap().reason,
        StopReason::Halted
    );
    assert_eq!(
        second_runtime.run(10, &mut ()).unwrap().reason,
        StopReason::Halted
    );
    assert_eq!(first_runtime.stack(), &[Value::Integer(1)]);
    assert_eq!(second_runtime.stack(), &[Value::Integer(2)]);
}
