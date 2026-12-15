use std::fmt::{Display, Formatter};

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

impl Value {
    /**
     * Return the canonical type descriptor for this value category.
     */
    pub const fn value_type(&self) -> ValueType {
        match self {
            Self::Bool(_) => ValueType::Bool,
            Self::Integer(_) => ValueType::Integer,
            Self::Float(_) => ValueType::Float,
        }
    }
}

/// The canonical type category of a [`Value`], used in host function signatures
/// and runtime validation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ValueType {
    /// Boolean value.
    Bool,
    /// Signed 64-bit integer value.
    Integer,
    /// Double-precision floating-point value.
    Float,
}

impl Display for ValueType {
    /**
     * Format the value type as a stable lowercase label.
     */
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Bool => formatter.write_str("boolean"),
            Self::Integer => formatter.write_str("integer"),
            Self::Float => formatter.write_str("floating-point"),
        }
    }
}
