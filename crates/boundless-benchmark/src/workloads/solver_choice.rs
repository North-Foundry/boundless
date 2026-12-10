//! Shared selection of mathematical least-squares implementations.

use boundless_math::{
    HouseholderQR, LeastSquaresSolver, NormalEquationsCholesky, Scalar, SvdLeastSquares,
};

use crate::registry::BenchmarkError;

/// Mathematical implementation available to benchmark workloads.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum SolverChoice {
    NormalEquationsCholesky,
    HouseholderQR,
    SvdLeastSquares,
}

impl SolverChoice {
    /**
     * Parse one stable solver identifier.
     */
    pub(crate) fn parse(value: &str) -> Result<Self, BenchmarkError> {
        match value {
            "normal_equations_cholesky" => Ok(Self::NormalEquationsCholesky),
            "householder_qr" => Ok(Self::HouseholderQR),
            "svd" => Ok(Self::SvdLeastSquares),
            other => Err(BenchmarkError::new(format!(
                "unsupported least-squares solver {other:?}"
            ))),
        }
    }

    /**
     * Return the stable identifier used by definitions.
     */
    pub(crate) fn identifier(self) -> &'static str {
        match self {
            Self::NormalEquationsCholesky => "normal_equations_cholesky",
            Self::HouseholderQR => "householder_qr",
            Self::SvdLeastSquares => "svd",
        }
    }

    /**
     * Construct the requested implementation with an optional rank tolerance.
     */
    pub(crate) fn build(
        self,
        tolerance: Option<Scalar>,
    ) -> Result<Box<dyn LeastSquaresSolver>, BenchmarkError> {
        Ok(match self {
            Self::NormalEquationsCholesky => Box::new(NormalEquationsCholesky::new()),
            Self::HouseholderQR => {
                let solver = match tolerance {
                    Some(tolerance) => HouseholderQR::new()
                        .with_rank_tolerance(tolerance)
                        .map_err(math_error)?,
                    None => HouseholderQR::new(),
                };
                Box::new(solver)
            }
            Self::SvdLeastSquares => {
                let solver = match tolerance {
                    Some(tolerance) => SvdLeastSquares::new()
                        .with_rank_tolerances(0.0, tolerance)
                        .map_err(math_error)?,
                    None => SvdLeastSquares::new(),
                };
                Box::new(solver)
            }
        })
    }
}

/**
 * Convert one mathematical error into the benchmark error surface.
 */
fn math_error(error: boundless_math::MathError) -> BenchmarkError {
    BenchmarkError::new(error.to_string())
}
