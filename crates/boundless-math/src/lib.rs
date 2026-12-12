//! Runtime-dimensional vectors, fixed-size three-dimensional rigid mathematics,
//! dense matrices, and extensible dense least-squares solvers.
#![forbid(unsafe_code)]

mod dense;
mod error;
mod least_squares;
mod matrix3;
mod point;
mod quaternion;
mod scalar;
mod tolerance;
mod transform3;
mod vector;
mod vector3;

pub use dense::DenseMatrix;
pub use error::MathError;
pub use least_squares::{
    HouseholderQR, LeastSquaresDiagnostics, LeastSquaresSolver, LeastSquaresWorkspace,
    NormalEquationsCholesky, SvdLeastSquares, WorkspaceRequirements,
};
pub use matrix3::Matrix3;
pub use point::Point;
pub use quaternion::UnitQuaternion;
pub use scalar::{Scalar, interpolate_component};
pub use tolerance::Tolerance;
pub use transform3::Transform3;
pub use vector::{Vector, stable_norm};
pub use vector3::Vector3;
