use thiserror::Error;

/// An invalid input or unrepresentable result in a mathematical operation.
#[derive(Clone, Debug, Error, PartialEq, Eq)]
pub enum MathError {
    #[error("dimension must be positive")]
    InvalidDimension,
    #[error("could not allocate storage for dimension {dimension}")]
    AllocationFailed { dimension: usize },
    #[error("expected dimension {expected}, received {actual}")]
    DimensionMismatch { expected: usize, actual: usize },
    #[error("inputs must be finite")]
    NonFiniteInput,
    #[error("arithmetic produced a non-finite result")]
    NonFiniteResult,
    #[error("division by zero")]
    DivisionByZero,
    #[error("cannot normalize the zero vector")]
    ZeroNorm,
    #[error("progress must be finite and within [0, 1]")]
    InvalidProgress,
    #[error("tolerances must be finite and nonnegative")]
    InvalidTolerance,
}
