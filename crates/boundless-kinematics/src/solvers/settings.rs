use boundless_math::Scalar;

use crate::KinematicsError;
use crate::jacobian::FiniteDifferenceSteps;

/// Numerical settings consumed by the bounded damped-least-squares solver.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SolverSettings {
    /// Maximum accepted solver iterations.
    pub max_iterations: usize,
    /// Positive damping magnitude added to the normal equations.
    pub damping: Scalar,
    /// Maximum step reductions after an unsuccessful full step.
    pub max_backtracking_steps: usize,
    /// Maximum absolute change for one linear tangent coordinate.
    pub max_linear_step: Scalar,
    /// Maximum absolute change for one angular tangent coordinate.
    pub max_angular_step: Scalar,
    /// Relative regularization scale for one linear tangent coordinate.
    pub linear_tangent_scale: Scalar,
    /// Relative regularization scale for one angular tangent coordinate.
    pub angular_tangent_scale: Scalar,
    /// Finite-difference steps used by the numerical Jacobian.
    pub finite_difference: FiniteDifferenceSteps,
}

impl SolverSettings {
    /**
     * Reject zero iterations, nonpositive damping or steps, and invalid
     * differentiation settings.
     */
    pub fn validate(&self) -> Result<(), KinematicsError> {
        if self.max_iterations == 0 || self.max_backtracking_steps == 0 {
            return Err(KinematicsError::InvalidSolverConfiguration {
                reason: "iteration and backtracking limits must be positive".to_owned(),
            });
        }
        for (name, value) in [
            ("damping", self.damping),
            ("max linear step", self.max_linear_step),
            ("max angular step", self.max_angular_step),
            ("linear tangent scale", self.linear_tangent_scale),
            ("angular tangent scale", self.angular_tangent_scale),
        ] {
            if !value.is_finite() || value <= 0.0 {
                return Err(KinematicsError::InvalidSolverConfiguration {
                    reason: format!("{name} must be finite and positive"),
                });
            }
        }
        let damping_squared = self.damping * self.damping;
        if !damping_squared.is_finite() || damping_squared == 0.0 {
            return Err(KinematicsError::InvalidSolverConfiguration {
                reason: "damping square is not representable".to_owned(),
            });
        }
        self.finite_difference.validate()
    }
}

impl Default for SolverSettings {
    /**
     * Return bounded practical defaults for simple serial mechanisms.
     */
    fn default() -> Self {
        Self {
            max_iterations: 100,
            damping: 1e-4,
            max_backtracking_steps: 12,
            max_linear_step: 50.0,
            max_angular_step: 0.5,
            linear_tangent_scale: 1.0,
            angular_tangent_scale: 1.0,
            finite_difference: FiniteDifferenceSteps::defaults(),
        }
    }
}
