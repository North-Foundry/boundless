//! Standard motion behaviors, machine models, validation rules, metrics, and
//! G-code instructions for Boundless.
#![forbid(unsafe_code)]

pub mod gcode;
pub mod kinematics;
pub mod look_ahead;
pub mod metrics;
pub mod path_strategy;
pub mod primitives;
pub mod profiles;
pub mod validation;

pub use look_ahead::{ExactStopLookAhead, ForwardBackwardLookAhead};
pub use metrics::EuclideanMetric;
pub use path_strategy::{CircularBlendingStrategy, ExactPathStrategy};
pub use primitives::{Dwell, LinearMovement, LinearMovementBuilder, TimedMovementPrimitive};
pub use profiles::{
    ConstantVelocityProfile, SCurveMotionLaw, SCurveProfile, TrapezoidalProfileGenerator,
    TrapezoidalVelocityProfile,
};
pub use validation::PositionLimitValidator;

pub mod streaming;
pub use streaming::{AdaptiveWindow, FixedWindow};

mod virtual_bus;
pub use virtual_bus::VirtualBus;
