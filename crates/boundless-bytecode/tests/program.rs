use boundless_bytecode::{Instruction, Program, Value};

/**
 * Verifies a minimal program exposes no constants or local slots.
 */
#[test]
fn minimal_program_exposes_empty_state() {
    let program = Program::new(vec![Instruction::Halt], Vec::new(), 0).unwrap();

    assert_eq!(program.instructions(), &[Instruction::Halt]);
    assert!(program.constants().is_empty());
    assert_eq!(program.local_count(), 0);
}

/**
 * Verifies the complete constant pool is preserved in registration order.
 */
#[test]
fn program_preserves_constant_pool_order() {
    let constants = vec![Value::Bool(true), Value::Integer(-42), Value::Float(3.5)];
    let program = Program::new(
        vec![
            Instruction::PushConstant(0),
            Instruction::PushConstant(1),
            Instruction::PushConstant(2),
            Instruction::Halt,
        ],
        constants.clone(),
        0,
    )
    .unwrap();

    assert_eq!(program.constants(), constants.as_slice());
}

/**
 * Verifies the declared local slot count is observable without exposing storage.
 */
#[test]
fn program_preserves_local_count() {
    let program = Program::new(
        vec![Instruction::LoadLocal(0), Instruction::Halt],
        Vec::new(),
        1,
    )
    .unwrap();

    assert_eq!(program.local_count(), 1);
}

/**
 * Verifies programs support ordinary cloning and value comparison.
 */
#[test]
fn program_is_clonable_and_comparable() {
    let program = Program::new(vec![Instruction::Halt], Vec::new(), 0).unwrap();

    assert_eq!(program.clone(), program);
}

/**
 * Verifies non-finite values and signed zero are preserved without restriction.
 */
#[test]
fn floating_point_special_values_are_preserved() {
    let program = Program::new(
        vec![
            Instruction::PushConstant(0),
            Instruction::PushConstant(1),
            Instruction::PushConstant(2),
            Instruction::PushConstant(3),
            Instruction::Halt,
        ],
        vec![
            Value::Float(f64::NAN),
            Value::Float(f64::INFINITY),
            Value::Float(f64::NEG_INFINITY),
            Value::Float(-0.0),
        ],
        0,
    )
    .unwrap();

    let constants = program.constants();
    assert!(matches!(constants[0], Value::Float(value) if value.is_nan()));
    assert!(matches!(
        constants[1],
        Value::Float(value) if value == f64::INFINITY
    ));
    assert!(matches!(
        constants[2],
        Value::Float(value) if value == f64::NEG_INFINITY
    ));
    assert!(matches!(
        constants[3],
        Value::Float(value) if value.is_sign_negative() && value == 0.0
    ));
}

/**
 * Verifies floating-point values use standard Rust equality semantics.
 */
#[test]
fn floating_point_equality_uses_standard_semantics() {
    assert_ne!(Value::Float(f64::NAN), Value::Float(f64::NAN));
    assert_eq!(Value::Float(-0.0), Value::Float(0.0));
}
