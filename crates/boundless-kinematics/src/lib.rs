//! Generic mechanical kinematics: links, joints, frames, transmissions,
//! constraints, tasks, Jacobians, and bounded inverse solving over a
//! configurable mathematical least-squares solver.
//!
//! The crate is independent from the motion kernel. Compile a
//! [`graph::KinematicGraph`] into a shared [`compiler::CompiledKinematics`], then
//! evaluate it with independent [`runtime::KinematicRuntime`] workspaces.
#![forbid(unsafe_code)]

pub mod actuators;
pub mod compiler;
pub mod constraints;
pub mod error;
pub mod graph;
pub mod identity;
pub mod jacobian;
pub mod joints;
pub mod machine;
pub mod runtime;
pub mod solvers;
pub mod tasks;
pub mod transmissions;

pub use error::KinematicsError;
pub use machine::MachineKinematics;
pub use math::{
    DenseMatrix, MathError, Matrix3, Scalar, Tolerance, Transform3, UnitQuaternion, Vector3,
};

/// Re-export the numerical types used by the public kinematic contracts.
pub mod math {
    pub use boundless_math::{
        DenseMatrix, HouseholderQR, LeastSquaresDiagnostics, LeastSquaresSolver,
        LeastSquaresWorkspace, MathError, Matrix3, NormalEquationsCholesky, Scalar,
        SvdLeastSquares, Tolerance, Transform3, UnitQuaternion, Vector3, WorkspaceRequirements,
    };
}
