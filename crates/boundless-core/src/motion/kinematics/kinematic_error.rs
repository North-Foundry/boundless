use boundless_math::Scalar;
use thiserror::Error;

/// A rejected kinematic limit configuration or normalized projection.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum KinematicError {
    /// The supplied positions or limits use different ordered axis definitions.
    #[error("axis spaces are incompatible")]
    IncompatibleAxisSpace,
    /// Kinematic limit entries did not match the axis-space dimension.
    #[error("axis kinematic limits contain {actual} entries, expected {expected}")]
    DimensionMismatch {
        /// Configured axis-space dimension.
        expected: usize,
        /// Supplied entries.
        actual: usize,
    },
    /// A named entry refers to an axis not present in the axis space.
    #[error("axis kinematic limits refer to unknown axis: {0}")]
    UnknownAxis(String),
    /// A named axis was assigned kinematic limits more than once.
    #[error("axis kinematic limits repeat axis: {0}")]
    DuplicateAxisName(String),
    /// A configured per-axis limit was non-finite or not strictly positive.
    #[error("axis kinematic limit {parameter} = {value} must be finite and strictly positive")]
    InvalidLimit {
        /// Name of the rejected limit.
        parameter: &'static str,
        /// Supplied value.
        value: Scalar,
    },
    /// Every axis is stationary, so no normalized progress exists.
    #[error("cannot project kinematic limits for a zero-length movement")]
    ZeroLength,
    /// An intermediate result was not finite.
    #[error("kinematic projection is not finite during {operation}")]
    NumericalFailure {
        /// Operation that produced the invalid result.
        operation: &'static str,
    },
    /// Dividing a configured limit by the displacement produced no usable value.
    #[error("cannot represent normalized {parameter} constraint from axis index {axis_index}")]
    UnrepresentableConstraint {
        /// Zero-based axis index that produced the invalid constraint.
        axis_index: usize,
        /// Name of the normalized constraint.
        parameter: &'static str,
    },
}
