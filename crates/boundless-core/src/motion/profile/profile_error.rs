use std::time::Duration;

use boundless_math::Scalar;
use thiserror::Error;

/// A normalized temporal derivative reported by a motion profile.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ProfileDerivative {
    /// First temporal derivative of normalized progress, in reciprocal seconds.
    Velocity,
    /// Second temporal derivative of normalized progress, in reciprocal seconds squared.
    Acceleration,
    /// Third temporal derivative of normalized progress, in reciprocal seconds cubed.
    Jerk,
}

impl std::fmt::Display for ProfileDerivative {
    /**
     * Format the derivative as its stable lowercase name.
     */
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str(match self {
            Self::Velocity => "velocity",
            Self::Acceleration => "acceleration",
            Self::Jerk => "jerk",
        })
    }
}

/// A rejected motion profile parameter, sample, or generation request.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum ProfileError {
    /// Finite movement requires a strictly positive duration.
    #[error("motion profile duration must be positive")]
    ZeroDuration,
    /// Elapsed time exceeded the profile's finite duration.
    #[error("elapsed time {elapsed:?} exceeds motion profile duration {duration:?}")]
    ElapsedOutOfRange {
        /// Time supplied for sampling.
        elapsed: Duration,
        /// Profile duration.
        duration: Duration,
    },
    /// Normalized progress was NaN or infinite.
    #[error("normalized profile progress {0} must be finite")]
    NonFiniteProgress(Scalar),
    /// Normalized progress fell outside the closed interval [0, 1].
    #[error("normalized profile progress {0} must be within [0, 1]")]
    ProgressOutOfRange(Scalar),
    /// The profile did not report progress zero at elapsed time zero.
    #[error("motion profile must begin at normalized progress zero, found {0}")]
    InvalidInitialProgress(Scalar),
    /// The profile did not report progress one at its full duration.
    #[error("motion profile must end at normalized progress one, found {0}")]
    InvalidFinalProgress(Scalar),
    /// A provided normalized derivative was NaN or infinite.
    #[error("normalized profile {0} must be finite when provided")]
    NonFiniteDerivative(ProfileDerivative),
    /// A finite normalized velocity was negative.
    #[error("normalized profile velocity {0} must not be negative")]
    NegativeVelocity(Scalar),
    /// A configured profile parameter was non-finite or not strictly positive.
    #[error("profile parameter {parameter} = {value} must be finite and strictly positive")]
    InvalidParameter {
        /// Name of the rejected parameter.
        parameter: &'static str,
        /// Supplied value.
        value: Scalar,
    },
    /// Profile generation requires a constraint that was not supplied.
    #[error("profile generation requires the {parameter} constraint")]
    InsufficientConstraint {
        /// Name of the missing normalized constraint.
        parameter: &'static str,
    },
    /// The requested generator cannot honor a supplied constraint.
    #[error("profile generation cannot honor the {parameter} constraint")]
    UnsupportedConstraint {
        /// Name of the unsupported normalized constraint.
        parameter: &'static str,
    },
    /// The requested movement cannot be represented by a valid profile.
    #[error("profile is infeasible: {reason}")]
    InfeasibleProfile {
        /// Short explanation of the infeasible condition.
        reason: &'static str,
    },
    /// An intermediate numerical result was not finite.
    #[error("profile numerical result is not finite during {operation}")]
    NumericalFailure {
        /// Operation that produced the invalid result.
        operation: &'static str,
    },
    /// The derived duration cannot be represented as a standard duration.
    #[error("profile duration is outside the representable range")]
    UnrepresentableDuration,
}
