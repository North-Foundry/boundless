use boundless_math::MathError;
use thiserror::Error;

use crate::identity::{ConstraintId, JointId, LinkId, ModelIdentity};

/// A rejected kinematic graph, configuration, task, or numerical operation.
#[derive(Clone, Debug, Error, PartialEq)]
pub enum KinematicsError {
    #[error(transparent)]
    Math(#[from] MathError),
    #[error("invalid graph: {reason}")]
    InvalidGraph { reason: String },
    #[error("invalid root link {link:?}")]
    InvalidRoot { link: LinkId },
    #[error("identity belongs to model {actual:?}, expected {expected:?}")]
    InvalidModelIdentity {
        expected: ModelIdentity,
        actual: ModelIdentity,
    },
    #[error("unknown link reference")]
    InvalidLinkReference,
    #[error("unknown joint reference {joint:?}")]
    InvalidJointReference { joint: JointId },
    #[error("unknown frame reference")]
    InvalidFrameReference,
    #[error("unknown actuator reference")]
    InvalidActuatorReference,
    #[error("unknown constraint reference {constraint:?}")]
    InvalidConstraintReference { constraint: ConstraintId },
    #[error("invalid topology: {reason}")]
    InvalidTopology { reason: String },
    #[error("unsupported topology: {reason}")]
    UnsupportedTopology { reason: String },
    #[error("dimension mismatch: expected {expected}, received {actual}")]
    DimensionMismatch { expected: usize, actual: usize },
    #[error("invalid configuration: {reason}")]
    InvalidConfiguration { reason: String },
    #[error("invalid rotation: {reason}")]
    InvalidRotation { reason: String },
    #[error("invalid joint axis: {reason}")]
    InvalidJointAxis { reason: String },
    #[error(
        "joint {joint:?} coordinate {coordinate} value {value} violates limits [{lower:?}, {upper:?}]"
    )]
    JointLimitViolation {
        joint: JointId,
        coordinate: usize,
        value: boundless_math::Scalar,
        lower: Option<boundless_math::Scalar>,
        upper: Option<boundless_math::Scalar>,
    },
    #[error("invalid transmission: {reason}")]
    InvalidTransmission { reason: String },
    #[error("unsupported transmission inverse: {reason}")]
    UnsupportedTransmissionInverse { reason: String },
    #[error("invalid task: {reason}")]
    InvalidTask { reason: String },
    #[error("invalid constraint: {reason}")]
    InvalidConstraint { reason: String },
    #[error("unsupported constraint: {reason}")]
    UnsupportedConstraint { reason: String },
    #[error("constraint violation of {actual} exceeds tolerance {tolerance}")]
    ConstraintViolation {
        tolerance: boundless_math::Scalar,
        actual: boundless_math::Scalar,
    },
    #[error("invalid solver configuration: {reason}")]
    InvalidSolverConfiguration { reason: String },
    #[error("numerical failure: {reason}")]
    NumericalFailure { reason: String },
    #[error("solver stalled at iteration {iteration} with residual {residual}")]
    SolverStalled {
        iteration: usize,
        residual: boundless_math::Scalar,
    },
    #[error("solver reached its iteration limit of {iterations} with residual {residual}")]
    SolverIterationLimit {
        iterations: usize,
        residual: boundless_math::Scalar,
    },
    #[error("insufficient workspace: expected {expected}, received {actual}")]
    InsufficientWorkspace { expected: usize, actual: usize },
    #[error("runtime has no successful evaluation")]
    UnevaluatedRuntime,
    #[error("duplicate {kind} name: {name}")]
    DuplicateName { kind: &'static str, name: String },
    #[error("entity identity space is exhausted")]
    IdentityExhausted,
}
