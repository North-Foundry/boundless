use boundless_bytecode::{Value, ValueType};

const INTEGER_TYPE: ValueType = Value::Integer(0).value_type();

/**
 * Verifies value type classification is usable in constant contexts.
 */
#[test]
fn value_type_is_usable_in_const_contexts() {
    assert_eq!(INTEGER_TYPE, ValueType::Integer);
}

/**
 * Verifies every runtime value class reports the canonical bytecode type.
 */
#[test]
fn values_report_their_canonical_type() {
    assert_eq!(Value::Bool(false).value_type(), ValueType::Bool);
    assert_eq!(Value::Bool(true).value_type(), ValueType::Bool);
    assert_eq!(Value::Integer(0).value_type(), ValueType::Integer);
    assert_eq!(Value::Integer(i64::MIN).value_type(), ValueType::Integer);
    assert_eq!(Value::Integer(i64::MAX).value_type(), ValueType::Integer);
    assert_eq!(Value::Float(0.0).value_type(), ValueType::Float);
    assert_eq!(Value::Float(-0.0).value_type(), ValueType::Float);
    assert_eq!(Value::Float(f64::NAN).value_type(), ValueType::Float);
    assert_eq!(Value::Float(f64::INFINITY).value_type(), ValueType::Float);
}

/**
 * Verifies the canonical type descriptor formats as stable lowercase labels.
 */
#[test]
fn value_type_display_labels_are_stable() {
    assert_eq!(ValueType::Bool.to_string(), "boolean");
    assert_eq!(ValueType::Integer.to_string(), "integer");
    assert_eq!(ValueType::Float.to_string(), "floating-point");
}
