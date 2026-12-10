//! Numerical and optional analytical residual Jacobians.

mod numerical;

pub use numerical::{FiniteDifferenceSteps, JacobianWorkspace, numerical_jacobian};
