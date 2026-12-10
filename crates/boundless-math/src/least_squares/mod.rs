//! Extensible dense least-squares solving over [`Scalar`](crate::Scalar) storage.
//!
//! The contract is independent from mechanical kinematics. A caller supplies a
//! dense rectangular matrix and right-hand side, preallocated output and
//! workspace storage, and receives structured numerical diagnostics. Every
//! implementation validates its inputs, reports typed errors, and documents its
//! supported system shapes and numerical limitations.

mod contract;
mod householder_qr;
mod normal_equations;
mod scaling;
mod svd;
mod validation;

pub use contract::{
    LeastSquaresDiagnostics, LeastSquaresSolver, LeastSquaresWorkspace, WorkspaceRequirements,
};
pub use householder_qr::HouseholderQR;
pub use normal_equations::NormalEquationsCholesky;
pub use svd::SvdLeastSquares;
