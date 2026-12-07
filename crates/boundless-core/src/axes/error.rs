use thiserror::Error;

/// Invalid axis configuration, lookup, or position input.
#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum AxisError {
    /// An axis name is empty, padded by whitespace, or contains controls.
    #[error("axis name must be nonempty, unpadded, and contain no control characters")]
    InvalidAxisName,
    /// A custom unit symbol is empty, padded by whitespace, or contains controls.
    #[error("unit symbol must be nonempty, unpadded, and contain no control characters")]
    InvalidUnitSymbol,
    /// The builder received no axis declarations.
    #[error("axis space must contain at least one axis")]
    EmptyAxisSpace,
    /// An axis name already exists in this axis space.
    #[error("duplicate axis name: {0}")]
    DuplicateAxisName(String),
    /// No configured axis has the requested exact name.
    #[error("unknown axis: {0}")]
    UnknownAxis(String),
    /// An identifier refers beyond the configured axis list.
    #[error("axis index {0} is outside this axis space")]
    InvalidAxisId(usize),
    /// Coordinate count differs from the axis-space dimension.
    #[error("expected {expected} coordinates, received {actual}")]
    DimensionMismatch { expected: usize, actual: usize },
    /// A coordinate is NaN or infinite.
    #[error("position coordinates must be finite")]
    NonFiniteCoordinate,
    /// Underlying mathematical point construction failed.
    #[error(transparent)]
    Math(#[from] boundless_math::MathError),
}

/**
 * Enforce the axis-name rules while allowing ordinary punctuation and CSV
 * escapable characters such as commas and quotes.
 */
pub(super) fn validate_name(name: &str) -> Result<(), AxisError> {
    if name.is_empty() || name.trim() != name || name.chars().any(char::is_control) {
        return Err(AxisError::InvalidAxisName);
    }
    Ok(())
}
