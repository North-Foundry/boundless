use boundless_bytecode::Value;

/**
 * Floating-point values are compared by bit pattern in differential tests.
 */
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BitValue {
    /// Boolean value.
    Bool(bool),
    /// Integer value.
    Integer(i64),
    /// Exact `f64` bit pattern.
    Float(u64),
}

/**
 * Convert one value into a bitwise-comparable snapshot.
 */
pub fn bit_value(value: Value) -> BitValue {
    match value {
        Value::Bool(value) => BitValue::Bool(value),
        Value::Integer(value) => BitValue::Integer(value),
        Value::Float(value) => BitValue::Float(value.to_bits()),
    }
}

/**
 * Snapshot an operand stack preserving exact float bits.
 */
pub fn snapshot_values(values: &[Value]) -> Vec<BitValue> {
    values.iter().copied().map(bit_value).collect()
}

/**
 * Snapshot local storage preserving exact float bits.
 */
pub fn snapshot_locals(locals: &[Option<Value>]) -> Vec<Option<BitValue>> {
    locals.iter().map(|value| value.map(bit_value)).collect()
}
