//! Standard motion behaviors, validation rules, and metrics for Boundless.
#![forbid(unsafe_code)]

pub mod metrics;
pub mod primitives;
pub mod validation;

pub use metrics::EuclideanMetric;
pub use primitives::{Dwell, LinearMovement, LinearMovementBuilder, TimedMovementPrimitive};
pub use validation::PositionLimitValidator;
