/// A typed value stored in a program constant pool or local slot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Value {
    /// Boolean value.
    Bool(bool),
    /// Signed 64-bit integer value.
    Integer(i64),
    /// Double-precision floating-point value.
    Float(f64),
}
