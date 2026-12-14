/// A typed value stored in a program constant pool or local slot.
///
/// `Value` supports the complete `f64` domain. Its derived equality follows
/// standard Rust `f64` semantics: NaN is unequal to every value, including
/// itself, and `-0.0` equals `0.0`. Structural program validation does not
/// impose application-specific numerical restrictions.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Value {
    /// Boolean value.
    Bool(bool),
    /// Signed 64-bit integer value.
    Integer(i64),
    /// Double-precision floating-point value, including NaN and infinities.
    Float(f64),
}

/// The type category of a [`Value`] used in host function signatures.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ValueType {
    /// Boolean value.
    Bool,
    /// Signed 64-bit integer value.
    Integer,
    /// Double-precision floating-point value.
    Float,
}
