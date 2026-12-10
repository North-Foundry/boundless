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
    #[error("matrix dimensions must be positive and consistent with the stored values")]
    InvalidMatrixShape,
    #[error("matrix is singular")]
    SingularMatrix,
    #[error("matrix is not positive definite")]
    NotPositiveDefinite,
    #[error("numerical computation failed")]
    NumericalFailure,
    #[error("dimension arithmetic overflowed")]
    DimensionOverflow,
    #[error("unsupported least-squares system shape: {rows} rows by {columns} columns")]
    UnsupportedSystemShape { rows: usize, columns: usize },
    #[error(
        "insufficient workspace: requires {required_scalars} scalars and {required_indices} indices, received {available_scalars} scalars and {available_indices} indices"
    )]
    InsufficientWorkspace {
        required_scalars: usize,
        required_indices: usize,
        available_scalars: usize,
        available_indices: usize,
    },
    #[error("matrix is numerically rank deficient: rank {rank} of {columns} columns")]
    RankDeficientSystem { rank: usize, columns: usize },
    #[error("invalid solver configuration: {reason}")]
    InvalidConfiguration { reason: String },
    #[error("solver did not converge after {iterations} iterations")]
    SolverDidNotConverge { iterations: usize },
    #[error("quaternion must contain finite components with nonzero norm")]
    InvalidQuaternion,
    #[error("progress must be finite and within [0, 1]")]
    InvalidProgress,
    #[error("tolerances must be finite and nonnegative")]
    InvalidTolerance,
}
